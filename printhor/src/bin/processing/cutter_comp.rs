//! The cutter radius compensation (`G41`, `G42`): the path of the center of the tool, at its radius of the
//! contour programmed.
//!
//! Where a move ends depends on the next one, so the last move of the plane is kept until the next one
//! comes (or `G40`): then the corner between both is known. In an outer corner the tool goes around it
//! with an arc; in an inner one both moves end where their paths meet. What the program does between two
//! moves (a dwell, the coolant, a move along the axis of the tool) is kept with it, in its order.
//!
//! Everything is in the machine frame and in millimeters, as the steps of the interpreter.
use super::rs274::{Pause, Step, error};
use super::{ARC, EFSXYZ, FXYZ, GCodeValue, SP};
use crate::hwa;
use hwa::controllers::Plane;
use hwa::controllers::motion_control::ArcGeometry;
use hwa::math::{self, CoordSel, Real, TVector};

/// What a program can do between two moves of the plane
const BETWEEN: usize = 6;

/// A point (or a vector) of the plane
type Point = (Real, Real);

fn plus(a: Point, b: Point, times: Real) -> Point {
    (a.0 + b.0 * times, a.1 + b.1 * times)
}

fn minus(a: Point, b: Point) -> Point {
    (a.0 - b.0, a.1 - b.1)
}

fn dot(a: Point, b: Point) -> Real {
    a.0 * b.0 + a.1 * b.1
}

fn cross(a: Point, b: Point) -> Real {
    a.0 * b.1 - a.1 * b.0
}

fn length(a: Point) -> Real {
    dot(a, a).sqrt().unwrap_or(math::ZERO)
}

/// Two paths that meet closer than this are joined (mm): the arcs of the CAM programs are rounded
fn touch() -> Real {
    Real::from_lit(5, 3)
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum Shape {
    Line,
    Arc { center: Point, clockwise: bool, travel: Real },
}

/// A move of the plane, as it is programmed
#[derive(Clone, Copy, PartialEq, Debug)]
struct Element {
    shape: Shape,
    from: Point,
    to: Point,
    /// The targets of the other axes
    others: TVector<Real>,
    rapid: bool,
    feed: Real,
    /// `G93`: the feed rate is that of the programmed length
    timed: bool,
    /// The first one: from wherever the tool is to its side of the contour
    entry: bool,
}

/// Where the center of the tool goes along an element: a line or a circle
enum Track {
    Line { point: Point, direction: Point },
    Circle { center: Point, radius: Real },
}

impl Element {
    fn length(&self) -> Real {
        match self.shape {
            Shape::Line => length(minus(self.to, self.from)),
            Shape::Arc { center, travel, .. } => length(minus(self.from, center)) * travel,
        }
    }

    /// Positive to the left
    fn curvature(&self) -> Real {
        match self.shape {
            Shape::Line => math::ZERO,
            Shape::Arc { center, clockwise, .. } => {
                let curvature = math::ONE / length(minus(self.from, center)).max(touch());
                if clockwise { -curvature } else { curvature }
            }
        }
    }

    /// The direction of the motion at one of its ends
    fn direction(&self, at: Point) -> Point {
        let (v, turned) = match self.shape {
            Shape::Line => (minus(self.to, self.from), None),
            Shape::Arc { center, clockwise, .. } => (minus(at, center), Some(clockwise)),
        };
        let d = length(v);
        let (x, y) = match d.is_zero() {
            true => (math::ONE, math::ZERO),
            false => (v.0 / d, v.1 / d),
        };
        match turned {
            None => (x, y),
            Some(false) => (-y, x),
            Some(true) => (y, -x),
        }
    }

    /// The path of the center of the tool from `corner`, `normal` the way to its side there
    fn track(&self, corner: Point, normal: Point, radius: Real) -> Track {
        match self.shape {
            Shape::Line => Track::Line {
                point: (normal.0 * radius, normal.1 * radius),
                direction: self.direction(corner),
            },
            Shape::Arc { center, .. } => {
                let center = minus(center, corner);
                Track::Circle { center, radius: length(minus((normal.0 * radius, normal.1 * radius), center)) }
            }
        }
    }
}

/// Where two tracks meet closest to the corner they come from, of the points that are `right`. All relative
/// to it
fn meet(a: &Track, b: &Track, right: impl Fn(Point) -> bool) -> Option<Point> {
    let closest = |p: Point, q: Point| match (right(p), right(q)) {
        (true, true) if dot(q, q) < dot(p, p) => Some(q),
        (true, _) => Some(p),
        (false, true) => Some(q),
        (false, false) => None,
    };
    match (a, b) {
        (Track::Line { point: p, direction: d }, Track::Line { point: q, direction: e }) => {
            let sine = cross(*d, *e);
            if sine.abs() < Real::from_lit(1, 5) {
                return None;
            }
            Some(plus(*p, *d, cross(minus(*q, *p), *e) / sine))
        }
        (Track::Line { point, direction }, Track::Circle { center, radius })
        | (Track::Circle { center, radius }, Track::Line { point, direction }) => {
            let to_center = minus(*center, *point);
            let (along, aside) = (dot(to_center, *direction), cross(*direction, to_center).abs());
            let foot = plus(*point, *direction, along);
            let half = ((*radius - aside) * (*radius + aside)).sqrt()?;
            closest(plus(foot, *direction, half), plus(foot, *direction, -half))
        }
        (Track::Circle { center: c, radius: r }, Track::Circle { center: e, radius: s }) => {
            let between = minus(*e, *c);
            let d = length(between);
            if d.is_zero() {
                return None;
            }
            let u = (between.0 / d, between.1 / d);
            let along = (d + (*r - *s) * (*r + *s) / d) / math::TWO;
            let half = ((*r - along) * (*r + along)).sqrt()?;
            let foot = plus(*c, u, along);
            closest(plus(foot, (-u.1, u.0), half), plus(foot, (-u.1, u.0), -half))
        }
    }
}

/// The arc around an outer corner
#[derive(Clone, Copy, PartialEq, Debug)]
struct Corner {
    center: Point,
    to: Point,
    rapid: bool,
    feed: Real,
}

/// What a program does between two moves of the plane
#[derive(Clone, Copy, PartialEq, Debug)]
enum Between {
    /// A move of the other axes
    Move { others: TVector<Real>, rapid: bool, feed: Real },
    /// In milliseconds
    Dwell(Real),
    Spindle(u8, Real),
    /// `M7`, `M8` or `M9`
    Coolant(u8),
    Pause(Pause),
    Output { output: u8, percent: u8, now: bool },
}

/// What is given out of the element kept
#[derive(Clone, Copy, PartialEq, Debug)]
enum Giving {
    Nothing,
    Move,
    Between(u8),
    Corner,
    Next,
}

#[derive(Clone)]
pub struct CutterComp {
    on: bool,
    left: bool,
    radius: Real,
    plane: Plane,
    /// The position programmed so far
    programmed: TVector<Real>,
    /// Where the steps given leave the center of the tool
    tool: Point,
    kept: Option<Element>,
    between: heapless::Vec<Between, BETWEEN>,
    giving: Giving,
    /// Where the element kept ends, the corner after it and the element that follows
    end: Point,
    corner: Option<Corner>,
    next: Option<Element>,
    /// `G40`: it ends once everything is given
    ends: bool,
    /// It ended, and no move of the plane came after it
    left_contour: bool,
    /// It ended in the middle of the contour (a stop, an error): what follows would cut without it
    lost: bool,
}

const ORIGIN: Point = (math::ZERO, math::ZERO);

impl CutterComp {
    pub const fn new() -> Self {
        Self {
            on: false,
            left: true,
            radius: math::ZERO,
            plane: Plane::XY,
            programmed: TVector::new(),
            tool: ORIGIN,
            kept: None,
            between: heapless::Vec::new(),
            giving: Giving::Nothing,
            end: ORIGIN,
            corner: None,
            next: None,
            ends: false,
            left_contour: false,
            lost: false,
        }
    }

    /// It ends here, if it was on: no move until `G40`, `G41`, `G42` or another program
    pub fn lose(&mut self) {
        let lost = self.lost || self.on;
        self.clear();
        self.lost = lost;
    }

    pub fn is_lost(&self) -> bool {
        self.lost
    }

    /// A step out of the compensation. Its first move in the plane goes from the side of the contour to the
    /// point programmed, also in the axis it does not give, and is a line: an arc would begin at another
    /// point than the one it is programmed from
    pub fn leave(&mut self, step: Step) -> Result<Step, u8> {
        if !self.left_contour {
            return Ok(step);
        }
        let (target, rapid, feed) = match &step {
            Step::Run(GCodeValue::G0(t)) => (TVector::from(t), true, t.f),
            Step::Run(GCodeValue::G1(t)) => (t.as_vector(), false, t.f),
            Step::Run(GCodeValue::G2(_) | GCodeValue::G3(_)) => return Err(error::COMP_ENTRY),
            // Homed, probed...: elsewhere
            Step::Run(GCodeValue::G4(_) | GCodeValue::M7 | GCodeValue::M8 | GCodeValue::M9)
            | Step::Spindle(..)
            | Step::Tapping(_)
            | Step::Under(_)
            | Step::Output { .. }
            | Step::Wait(_)
            | Step::Pause(_) => return Ok(step),
            _ => {
                self.left_contour = false;
                return Ok(step);
            }
        };
        let (first, second, _) = self.plane.axes();
        let given = [first, second].map(|axis| target.get_coord(axis));
        if given.iter().all(Option::is_none) {
            // Up from there
            return Ok(step);
        }
        self.left_contour = false;
        let at = self.in_plane(&self.programmed);
        let target = target.with_coord(first, given[0].or(Some(at.0))).with_coord(second, given[1].or(Some(at.1)));
        Ok(straight(target, rapid, feed.unwrap_or(math::ZERO)))
    }

    pub fn is_on(&self) -> bool {
        self.on
    }

    /// The code in effect
    pub fn code(&self) -> u16 {
        match (self.on, self.left) {
            (false, _) => 400,
            (_, true) => 410,
            (_, false) => 420,
        }
    }

    /// Where the program is, when it is not where the tool is, at `position`: also from `G40` to the next
    /// move, but in the other axes
    pub fn programmed(&self, position: Option<&TVector<Real>>) -> Option<TVector<Real>> {
        if self.on {
            return Some(self.programmed);
        }
        let position = position.filter(|_| self.left_contour && self.is_followed(position))?;
        let (first, second, _) = self.plane.axes();
        let at = self.in_plane(&self.programmed);
        Some(position.with_coord(first, Some(at.0)).with_coord(second, Some(at.1)))
    }

    /// `G41` or `G42`, from the position of the machine. A negative radius is the other side
    pub fn begin(&mut self, left: bool, radius: Real, plane: Plane, position: &TVector<Real>) {
        self.clear();
        self.on = true;
        self.left = left != (radius < math::ZERO);
        self.radius = radius.abs();
        self.plane = plane;
        self.programmed = *position;
        self.tool = self.in_plane(position);
    }

    /// Off, and nothing left of it
    pub fn clear(&mut self) {
        self.on = false;
        self.ends = false;
        self.kept = None;
        self.next = None;
        self.corner = None;
        self.between.clear();
        self.giving = Giving::Nothing;
        self.left_contour = false;
        self.lost = false;
    }

    /// Whether the machine is where the last step left it. Otherwise something else moved it
    pub fn is_followed(&self, position: Option<&TVector<Real>>) -> bool {
        self.giving != Giving::Nothing
            || position.is_some_and(|p| length(minus(self.in_plane(p), self.tool)) < Real::from_lit(5, 2))
    }

    fn in_plane(&self, position: &TVector<Real>) -> Point {
        let (first, second, _) = self.plane.axes();
        let at = |axis| position.get_coord(axis).unwrap_or(math::ZERO);
        (at(first), at(second))
    }

    /// The way to the side of the tool from a point where the motion goes in `direction`
    fn normal(&self, direction: Point) -> Point {
        match self.left {
            true => (-direction.1, direction.0),
            false => (direction.1, -direction.0),
        }
    }

    /// `G40`: what is kept is given, up to the end of the contour
    pub fn finish(&mut self) -> Result<(), u8> {
        self.ends = true;
        self.giving = Giving::Next;
        if let Some(kept) = self.kept {
            let end = plus(kept.to, self.normal(kept.direction(kept.to)), self.radius);
            self.close(&kept, end)?;
        }
        Ok(())
    }

    /// A step of the program: the ones it lets go are given by [Self::give]
    pub fn take(&mut self, step: Step, timed: bool) -> Result<Option<Step>, u8> {
        let between = match step {
            Step::Run(GCodeValue::G0(t)) => {
                let feed = t.f.unwrap_or(math::ZERO);
                return self.line((&t).into(), true, feed, false).map(|_| None);
            }
            Step::Run(GCodeValue::G1(t)) => {
                return self.line(t.as_vector(), false, t.f.unwrap_or(math::ZERO), timed).map(|_| None);
            }
            Step::Run(GCodeValue::G2(arc)) => return self.arc(&arc, true, timed).map(|_| None),
            Step::Run(GCodeValue::G3(arc)) => return self.arc(&arc, false, timed).map(|_| None),
            Step::Run(GCodeValue::G4(t)) => Between::Dwell(t.p.unwrap_or(math::ZERO)),
            Step::Run(GCodeValue::M7) => Between::Coolant(7),
            Step::Run(GCodeValue::M8) => Between::Coolant(8),
            Step::Run(GCodeValue::M9) => Between::Coolant(9),
            Step::Spindle(state, power) => Between::Spindle(state, power),
            Step::Pause(pause) => Between::Pause(pause),
            Step::Output { output, percent, now } => Between::Output { output, percent, now },
            _ => return Err(error::COMP_ACTIVE),
        };
        self.after(between)
    }

    /// After the element kept, or at once without any
    fn after(&mut self, between: Between) -> Result<Option<Step>, u8> {
        if self.kept.is_none() {
            return Ok(Some(self.step(&between)));
        }
        self.between.push(between).map(|_| None).map_err(|_| error::COMP_TOO_LONG)
    }

    fn step(&self, between: &Between) -> Step {
        match *between {
            Between::Move { others, rapid, feed } => straight(others, rapid, feed),
            Between::Dwell(ms) => Step::Run(GCodeValue::G4(SP { s: None, p: Some(ms) })),
            Between::Spindle(state, power) => Step::Spindle(state, power),
            Between::Coolant(7) => Step::Run(GCodeValue::M7),
            Between::Coolant(8) => Step::Run(GCodeValue::M8),
            Between::Coolant(_) => Step::Run(GCodeValue::M9),
            Between::Pause(pause) => Step::Pause(pause),
            Between::Output { output, percent, now } => Step::Output { output, percent, now },
        }
    }

    /// The target of the plane, the one of the other axes, and the program goes there
    fn advance(&mut self, target: &TVector<Real>) -> (Point, Point, TVector<Real>) {
        let from = self.in_plane(&self.programmed);
        self.programmed.assign_if_set(CoordSel::motion_relevant_axis(), target);
        let (first, second, _) = self.plane.axes();
        let others = target.selecting(target.not_nan_coords().difference(first.union(second)));
        (from, self.in_plane(&self.programmed), others)
    }

    fn line(&mut self, target: TVector<Real>, rapid: bool, feed: Real, timed: bool) -> Result<(), u8> {
        let (from, to, others) = self.advance(&target);
        if length(minus(to, from)) > Real::from_lit(1, 4) {
            return self.element(Element { shape: Shape::Line, from, to, others, rapid, feed, timed, entry: false });
        }
        if others.not_nan_coords().is_empty() {
            return Ok(());
        }
        if self.kept.is_some() {
            return self.after(Between::Move { others, rapid, feed }).map(|_| ());
        }
        // Before the first move of the plane: given at once
        self.between.push(Between::Move { others, rapid, feed }).map_err(|_| error::COMP_TOO_LONG)?;
        self.giving = Giving::Between(0);
        Ok(())
    }

    fn arc(&mut self, arc: &ARC, clockwise: bool, timed: bool) -> Result<(), u8> {
        let target = arc.coords.as_vector();
        let (from, to, others) = self.advance(&target);
        let geometry = ArcGeometry::new(from, to, self.plane.offsets(arc.i, arc.j, arc.k), arc.r, clockwise)
            .map_err(|_| error::INVALID_TARGET)?;
        self.element(Element {
            shape: Shape::Arc { center: geometry.center, clockwise, travel: geometry.travel },
            from,
            to,
            others,
            rapid: false,
            feed: arc.coords.f.unwrap_or(math::ZERO),
            timed,
            entry: false,
        })
    }

    fn element(&mut self, mut next: Element) -> Result<(), u8> {
        if let Shape::Arc { center, clockwise, .. } = next.shape
            && clockwise != self.left
            && length(minus(next.from, center)) - self.radius <= touch()
        {
            // The tool does not fit in the arc
            return Err(error::COMP_RADIUS);
        }
        let Some(kept) = self.kept else {
            // From the tool to its side of the contour: a line longer than its radius
            if next.shape != Shape::Line || length(minus(next.to, self.tool)) <= self.radius {
                return Err(error::COMP_ENTRY);
            }
            next.entry = true;
            self.kept = Some(next);
            return Ok(());
        };
        let corner = next.from;
        let (before, after) = (kept.direction(kept.to), next.direction(next.from));
        let (out, back) = (self.normal(before), self.normal(after));
        let ahead = dot(before, after) > math::ZERO;
        let mut turn = cross(before, after);
        if !ahead && turn.abs() < Real::from_lit(2, 1) {
            // It comes back almost where it came from: the sides are those of the points at the radius of
            // the tool, as an arc leaves its tangent
            let bend = |e: &Element, along: Point, sense: Real| {
                let aside = e.curvature() * self.radius * self.radius / math::TWO;
                plus((along.0 * self.radius * sense, along.1 * self.radius * sense), (-along.1, along.0), aside)
            };
            let (from, to) = (bend(&kept, before, -math::ONE), bend(&next, after, math::ONE));
            turn = -cross(from, to);
        }
        self.corner = None;
        let end = if ahead && length(minus(out, back)) * self.radius <= touch() {
            // One goes on from the other
            plus(corner, out, self.radius)
        } else if (turn > math::ZERO) == self.left && (ahead || turn.abs() > Real::from_lit(1, 5)) {
            // An inner corner: where both paths meet
            let (a, b) = (kept.track(corner, out, self.radius), next.track(corner, back, self.radius));
            // Before the end of the first one, and after the beginning of the second one
            let right = |p: Point| {
                dot(minus(p, (out.0 * self.radius, out.1 * self.radius)), before) <= touch()
                    && dot(minus(p, (back.0 * self.radius, back.1 * self.radius)), after) >= -touch()
            };
            plus(meet(&a, &b, right).ok_or(error::COMP_RADIUS)?, corner, math::ONE)
        } else {
            self.corner = Some(Corner {
                center: corner,
                to: plus(corner, back, self.radius),
                rapid: next.rapid,
                // The one of the move, whatever its length
                feed: match next.timed {
                    true => kept.feed,
                    false => next.feed,
                },
            });
            plus(corner, out, self.radius)
        };
        self.next = Some(next);
        self.close(&kept, end)
    }

    /// The element kept ends at `end`: whether something of it is left, in its own direction
    fn close(&mut self, kept: &Element, end: Point) -> Result<(), u8> {
        let fits = kept.entry || match kept.shape {
            Shape::Line => dot(minus(end, self.tool), kept.direction(kept.to)) > -touch(),
            Shape::Arc { center, clockwise, travel } => {
                let left = sweep(center, self.tool, end, clockwise, travel);
                left <= travel + Real::from_lit(1, 2)
                    || length(minus(end, self.tool)) <= touch()
            }
        };
        if !fits {
            return Err(error::COMP_RADIUS);
        }
        self.end = end;
        self.giving = Giving::Move;
        Ok(())
    }

    /// The next step let go
    pub fn give(&mut self) -> Option<Step> {
        loop {
            match self.giving {
                Giving::Nothing => return None,
                Giving::Move => {
                    self.giving = Giving::Between(0);
                    if let Some(kept) = self.kept {
                        let from = core::mem::replace(&mut self.tool, self.end);
                        if let Some(step) = self.moved(&kept, from) {
                            return Some(step);
                        }
                    }
                }
                Giving::Between(k) => match self.between.get(usize::from(k)) {
                    Some(between) => {
                        self.giving = Giving::Between(k + 1);
                        return Some(self.step(between));
                    }
                    None => {
                        self.between.clear();
                        self.giving = Giving::Corner;
                    }
                },
                Giving::Corner => {
                    self.giving = Giving::Next;
                    if let Some(corner) = self.corner.take() {
                        let from = core::mem::replace(&mut self.tool, corner.to);
                        let arc = Element {
                            shape: Shape::Arc { center: corner.center, clockwise: self.left, travel: math::ZERO },
                            from,
                            to: corner.to,
                            others: TVector::new(),
                            rapid: corner.rapid,
                            feed: corner.feed,
                            timed: false,
                            entry: false,
                        };
                        return self.moved(&arc, from);
                    }
                }
                Giving::Next => {
                    self.giving = Giving::Nothing;
                    self.kept = self.next.take();
                    if self.ends {
                        self.clear();
                        self.left_contour = true;
                    }
                }
            }
        }
    }

    /// The move of the center of the tool, up to [Self::tool]
    fn moved(&self, element: &Element, from: Point) -> Option<Step> {
        let (first, second, _) = self.plane.axes();
        let target = element.others.with_coord(first, Some(self.tool.0)).with_coord(second, Some(self.tool.1));
        let way = length(minus(self.tool, from));
        let still = way <= Real::from_lit(1, 3);
        let (path, center) = match element.shape {
            Shape::Line => (way, None),
            Shape::Arc { center, clockwise, travel } => {
                let whole = travel > math::PI;
                (
                    length(minus(from, center)) * sweep(center, from, self.tool, clockwise, travel),
                    (!still || whole).then_some((center, clockwise)),
                )
            }
        };
        let feed = match (element.timed, element.length()) {
            (true, programmed) if programmed.is_defined_positive() => element.feed * path / programmed,
            _ => element.feed,
        };
        let Some((center, clockwise)) = center else {
            // Nowhere to go but along the other axes
            return (!still || !element.others.not_nan_coords().is_empty()).then(|| straight(target, element.rapid, feed));
        };
        let mut coords = words(&target);
        coords.f = Some(feed);
        let (i, j, k) = {
            let (a, b) = minus(center, from);
            match self.plane {
                Plane::XY => (Some(a), Some(b), None),
                Plane::ZX => (Some(b), None, Some(a)),
                Plane::YZ => (None, Some(a), Some(b)),
            }
        };
        let arc = ARC { coords, i, j, k, r: None };
        Some(Step::Run(match clockwise {
            true => GCodeValue::G2(arc),
            false => GCodeValue::G3(arc),
        }))
    }
}

/// The angle from `from` to `to` around a center. A whole turn when they are the same point of a long arc
fn sweep(center: Point, from: Point, to: Point, clockwise: bool, travel: Real) -> Real {
    let (a, b) = (minus(from, center), minus(to, center));
    let angle = cross(a, b).atan2(dot(a, b));
    let angle = if clockwise { -angle } else { angle };
    let turn = math::PI * math::TWO;
    match angle {
        a if a.abs() < Real::from_lit(1, 3) => if travel > math::PI { turn } else { math::ZERO },
        a if a < math::ZERO => a + turn,
        a => a,
    }
}

fn straight(target: TVector<Real>, rapid: bool, feed: Real) -> Step {
    match rapid {
        true => {
            let mut words = FXYZ::from(target);
            words.f = Some(feed);
            Step::Run(GCodeValue::G0(words))
        }
        false => {
            let mut words = words(&target);
            words.f = Some(feed);
            Step::Run(GCodeValue::G1(words))
        }
    }
}

fn words(target: &TVector<Real>) -> EFSXYZ {
    super::rs274::efsxyz(target)
}
