//! The extrusion per motor step of an FDM printer (the calculator of the Steps per mm panel): how
//! many extruder steps a step of a motion axis lays for a line of a layer height and a width, on
//! straight and on diagonal lines, and the micro-stepping of E that brings motion and extrusion
//! steps to a whole ratio, one to one or a multiple (`1 : n`, `n : 1`), so that the E steps fall on
//! the motion steps.
//!
//! A line of width `w` and height `h` takes `A / Af` mm of filament per mm of travel: its
//! cross-section `A` (Slic3r's, a rectangle with round sides, [line_area]) over the filament's
//! `Af = π·d²/4`. A step of an axis with `Sa` steps/mm is `1/Sa` mm of a straight line, so it lays
//! `r = A/Af · Se/Sa` steps of E (`Se` its steps per mm): one to one with `Se = Sa · Af/A`.
//!
//! A diagonal (45°) line lays `r` times the [diagonal_factor]: √2 on a Cartesian machine, where X
//! and Y step together and each step is √2 times longer along the line; 1/√2 on a Core-XY, where
//! one motor turns √2 times faster than the line. No stepping makes both one to one: balanced
//! ([Target::Both]), each is 2^¼ (±19%) away; whole pairs that match √2 (`7 : 1` straight with
//! `5 : 1` diagonal) are nearer.
//!
//! A driver takes a power of two of micro-steps, so `r` only moves in factors of two: one to one is
//! rarely exact. Hence the answers of [Line::per_step]: the micro-stepping closest to one to one,
//! the one closest to whole ratios, and the line (width or height) that makes one of them exact.

use std::f64::consts::{FRAC_1_SQRT_2, PI, SQRT_2};

/// The layer height of the calculator by default (mm)
pub const DEFAULT_LAYER: f64 = 0.2;
/// The nozzle by default (mm): the line width follows it until changed
pub const DEFAULT_NOZZLE: f64 = 0.4;
/// The filament without the one of the build (`DEFAULT_FILAMENT_DIAMETER_MM`, mm)
pub const DEFAULT_FILAMENT: f64 = 1.75;
/// The finest micro-stepping a driver takes (TMC2209: MRES up to 256), a power of two
pub const MAX_MICRO_STEPS: u16 = 256;
/// The largest multiple proposed (`1 : 8` to `8 : 1`): beyond, any ratio is close to a whole one
/// and the E steps are far from the motion steps (8 motion steps without extrusion, or 8 E steps
/// in each motion step)
pub const MAX_MULTIPLE: u32 = 8;
/// A ratio this close to its whole one is exact (0.5%)
pub const EXACT: f64 = 0.005;

/// The cross-section of a line (mm², Slic3r's: a rectangle with round sides)
pub fn line_area(width: f64, height: f64) -> f64 {
    if width > height { (width - height) * height + PI * height * height / 4.0 } else { PI * width * width / 4.0 }
}

/// What does not make sense in a line, if anything: the nozzle bounds the layer height (up to 80%)
/// and the line width (80-200%), as the slicers do
pub fn check_line(nozzle: f64, filament: f64, layer: f64, width: f64) -> Result<(), String> {
    let ok = |v: f64, lo: f64, hi: f64| v.is_finite() && v >= lo && v <= hi;
    if !ok(nozzle, 0.1, 2.0) || !ok(filament, 1.0, 3.5) {
        return Err(crate::t!("The nozzle (0.1-2 mm) or the filament (1-3.5 mm) is out of range."));
    }
    if !ok(layer, 0.04, nozzle * 0.8) || !ok(width, nozzle * 0.8, nozzle * 2.0) {
        return Err(crate::t!("The layer height (up to 80% of the nozzle) or the line width (80-200% of the nozzle) is out of range."));
    }
    Ok(())
}

/// The E steps per motion step of a diagonal (45°) line over those of a straight one, per step of
/// the motor of the axis: √2 on a Cartesian machine (X and Y step together, each step is √2 times
/// longer along the line), 1/√2 on a Core-XY (one motor turns, √2 times faster than the line)
pub fn diagonal_factor(core_xy: bool) -> f64 {
    if core_xy { FRAC_1_SQRT_2 } else { SQRT_2 }
}

/// The lines the stepping is tuned for
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Target {
    /// Straight lines along the axis
    Straight,
    /// Diagonal lines (45°)
    Diagonal,
    /// Both: the worse of the two as near as it gets
    Both,
}

impl Target {
    pub const ALL: [Target; 3] = [Target::Straight, Target::Diagonal, Target::Both];

    pub fn id(&self) -> &'static str {
        match self {
            Target::Straight => "straight",
            Target::Diagonal => "diagonal",
            Target::Both => "both",
        }
    }

    pub fn from_id(id: &str) -> Option<Target> {
        Target::ALL.into_iter().find(|t| t.id() == id)
    }

    pub fn label(&self) -> String {
        match self {
            Target::Straight => crate::t!("Straight lines"),
            Target::Diagonal => crate::t!("Diagonal lines"),
            Target::Both => crate::t!("Both"),
        }
    }

    /// The ratio it brings to one to one over the straight one: the diagonal's, or the geometric
    /// mean of both (balanced)
    fn factor(&self, diagonal: f64) -> f64 {
        match self {
            Target::Straight => 1.0,
            Target::Diagonal => diagonal,
            Target::Both => diagonal.sqrt(),
        }
    }
}

/// A whole ratio of motion to extrusion steps: `motion` steps of the axis for `e` steps of E, one
/// of them 1 (`7 : 1`, `1 : 1`, `1 : 2`)
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Whole {
    pub motion: u32,
    pub e: u32,
}

impl Whole {
    pub const ONE_TO_ONE: Whole = Whole { motion: 1, e: 1 };

    /// The E steps per motion step
    pub fn e_steps(&self) -> f64 {
        f64::from(self.e) / f64::from(self.motion)
    }

    /// The multiple: how many steps of one for a step of the other (1: one to one)
    pub fn multiple(&self) -> u32 {
        self.motion.max(self.e)
    }

    /// The whole ratio nearest to `e_steps` E steps per motion step, on a log scale (`1.4`: `1 : 1`,
    /// `1.5`: `1 : 2`, `0.3`: `3 : 1`)
    pub fn nearest(e_steps: f64) -> Whole {
        if !(e_steps.is_finite() && e_steps > 0.0) {
            return Whole::ONE_TO_ONE;
        }
        // The nearest whole number to x >= 1 on a log scale: the boundary between n and n + 1 is
        // their geometric mean
        let whole = |x: f64| -> u32 {
            let n = x.floor().max(1.0);
            let n = if x > (n * (n + 1.0)).sqrt() { n + 1.0 } else { n };
            n.min(f64::from(u32::MAX)) as u32
        };
        if e_steps >= 1.0 { Whole { motion: 1, e: whole(e_steps) } } else { Whole { motion: whole(1.0 / e_steps), e: 1 } }
    }
}

/// The ratio of a direction: the E steps per motion step, the whole ratio nearest to it and how far
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ratio {
    pub e_steps: f64,
    pub whole: Whole,
    /// How far from that whole ratio: `e_steps / whole - 1` (`0.19`: 19% more E steps)
    pub error: f64,
}

impl Ratio {
    pub fn new(e_steps: f64) -> Ratio {
        let whole = Whole::nearest(e_steps);
        Ratio { e_steps, whole, error: e_steps / whole.e_steps() - 1.0 }
    }

    /// How far from its whole ratio on a log scale (`1.19` and `1 / 1.19` are as far from one)
    pub fn distance(&self) -> f64 {
        (1.0 + self.error).ln().abs()
    }

    pub fn is_exact(&self) -> bool {
        self.error.abs() < EXACT
    }
}

/// A micro-stepping of E and the ratios it gives
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Choice {
    pub micro_steps: u16,
    /// On straight lines along the axis
    pub straight: Ratio,
    /// On diagonal lines (X and Y only)
    pub diagonal: Option<Ratio>,
}

impl Choice {
    fn new(micro_steps: u16, straight: f64, diagonal: Option<f64>) -> Choice {
        Choice { micro_steps, straight: Ratio::new(straight), diagonal: diagonal.map(|f| Ratio::new(straight * f)) }
    }

    /// The ratios a target looks at
    fn ratios(&self, target: Target) -> Vec<Ratio> {
        match (target, self.diagonal) {
            (Target::Straight, _) | (_, None) => vec![self.straight],
            (Target::Diagonal, Some(d)) => vec![d],
            (Target::Both, Some(d)) => vec![self.straight, d],
        }
    }

    /// How far from their whole ratios: the farthest of the target's (log scale)
    pub fn distance(&self, target: Target) -> f64 {
        self.ratios(target).iter().map(Ratio::distance).fold(0.0, f64::max)
    }

    /// The largest multiple of the target's whole ratios
    fn multiple(&self, target: Target) -> u32 {
        self.ratios(target).iter().map(|r| r.whole.multiple()).max().unwrap_or(1)
    }

    /// The cross-section that brings the target's ratios to their whole ones (exact, or balanced
    /// for both: the geometric mean of their errors at zero), over the current one
    fn exact_scale(&self, target: Target) -> f64 {
        let ratios = self.ratios(target);
        let product: f64 = ratios.iter().map(|r| 1.0 + r.error).product();
        1.0 / product.powf(1.0 / ratios.len() as f64)
    }

    /// The ratios with a cross-section `scale` times the current one
    fn scaled(&self, scale: f64) -> Choice {
        Choice {
            micro_steps: self.micro_steps,
            straight: Ratio::new(self.straight.e_steps * scale),
            diagonal: self.diagonal.map(|d| Ratio::new(d.e_steps * scale)),
        }
    }
}

/// A line that brings a micro-stepping to its whole ratios: exact for one direction, balanced for
/// both
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Alternative {
    /// The micro-stepping, and the ratios with that line
    pub choice: Choice,
    /// The line width at the layer height, within the range of the nozzle
    pub width: Option<f64>,
    /// The layer height at the line width, within the range of the nozzle
    pub layer: Option<f64>,
}

/// The line the calculator lays (mm)
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Line {
    pub layer: f64,
    pub width: f64,
    pub nozzle: f64,
    pub filament: f64,
}

impl Default for Line {
    /// A 0.2 mm layer and a 0.4 mm line on a 0.4 mm nozzle, 1.75 mm filament
    fn default() -> Self {
        Line { layer: DEFAULT_LAYER, width: DEFAULT_NOZZLE, nozzle: DEFAULT_NOZZLE, filament: DEFAULT_FILAMENT }
    }
}

/// The extrusion of a step of a motion axis, and what brings it to whole ratios
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PerStep {
    /// The target the figures are for (straight lines only on an axis without diagonals)
    pub target: Target,
    /// With the micro-stepping of E of the build (rounded)
    pub now: Choice,
    /// The E steps per mm that make the target one to one: exactly, or balanced for both
    pub ideal_steps_per_mm: f64,
    /// The micro-stepping of E of it (rarely one a driver takes)
    pub ideal_micro_steps: f64,
    /// The E steps per mm of exactly one to one on straight lines, and on diagonal ones
    pub straight_steps_per_mm: f64,
    pub diagonal_steps_per_mm: Option<f64>,
    /// The micro-stepping a driver takes closest to the target's one to one (see
    /// [nearest_micro_steps])
    pub proposal: Choice,
    /// The micro-stepping whose target's ratios are the closest to whole ratios up to
    /// [MAX_MULTIPLE], when closer than the proposal's
    pub multiple: Option<Choice>,
    /// The line that makes the proposal exact (one direction), or balances the most exact
    /// multiple (both; the proposal without one), when it brings them much closer
    pub alternative: Option<Alternative>,
}

impl Line {
    pub fn check(&self) -> Result<(), String> {
        check_line(self.nozzle, self.filament, self.layer, self.width)
    }

    /// The cross-section of the line (mm²)
    pub fn area(&self) -> f64 {
        line_area(self.width, self.layer)
    }

    /// The filament the line takes per mm of travel (mm)
    pub fn filament_per_mm(&self) -> f64 {
        self.area() / (PI * self.filament * self.filament / 4.0)
    }

    /// The extrusion of a step of an axis with `axis_steps_per_mm`, the extruder having
    /// `e_full_steps_per_mm` and `e_micro_steps`; `diagonal`: the [diagonal_factor] of an axis with
    /// diagonal lines (X, Y), `None` for straight lines only (Z). `None` for a line that does not
    /// make sense or a figure that is not positive
    pub fn per_step(
        &self,
        axis_steps_per_mm: f64,
        e_full_steps_per_mm: f64,
        e_micro_steps: f64,
        diagonal: Option<f64>,
        target: Target,
    ) -> Option<PerStep> {
        let positive = |v: f64| v.is_finite() && v > 0.0;
        if self.check().is_err()
            || ![axis_steps_per_mm, e_full_steps_per_mm, e_micro_steps].into_iter().all(positive)
            || diagonal.is_some_and(|f| !positive(f))
        {
            return None;
        }
        let target = if diagonal.is_some() { target } else { Target::Straight };
        let k = self.filament_per_mm();
        let straight_with = |micro_steps: f64| k * e_full_steps_per_mm * micro_steps / axis_steps_per_mm;
        let choice = |micro_steps: u16| Choice::new(micro_steps, straight_with(f64::from(micro_steps)), diagonal);
        let straight_steps_per_mm = axis_steps_per_mm / k;
        let ideal_steps_per_mm = straight_steps_per_mm / target.factor(diagonal.unwrap_or(1.0));
        let ideal_micro_steps = ideal_steps_per_mm / e_full_steps_per_mm;
        let proposal = choice(nearest_micro_steps(ideal_micro_steps));
        // The most exact multiple: the nearer to one to one when as exact
        let multiple = micro_step_choices()
            .map(choice)
            .filter(|c| c.multiple(target) <= MAX_MULTIPLE)
            .min_by(|a, b| {
                let (da, db) = (a.distance(target), b.distance(target));
                let order = |c: &Choice| f64::from(c.multiple(target));
                if (da - db).abs() < 1e-9 { order(a).total_cmp(&order(b)) } else { da.total_cmp(&db) }
            })
            .filter(|c| c.micro_steps != proposal.micro_steps && c.distance(target) < proposal.distance(target));
        // The line: one to one exact for one direction; for both, no line makes 1 : 1 and √2 whole
        // together, so the most exact pair balanced
        let base = match target {
            Target::Both => multiple.unwrap_or(proposal),
            Target::Straight | Target::Diagonal => proposal,
        };
        let alternative = (base.distance(target) >= EXACT)
            .then(|| {
                let scale = base.exact_scale(target);
                let area = self.area() * scale;
                let width = self.width_for(area).filter(|w| Line { width: *w, ..*self }.check().is_ok());
                let layer = self.layer_for(area).filter(|h| Line { layer: *h, ..*self }.check().is_ok());
                (width.is_some() || layer.is_some()).then(|| Alternative { choice: base.scaled(scale), width, layer })
            })
            .flatten()
            .filter(|a| a.choice.distance(target) < base.distance(target) / 2.0);
        Some(PerStep {
            target,
            now: Choice::new(e_micro_steps.round().clamp(0.0, f64::from(u16::MAX)) as u16, straight_with(e_micro_steps), diagonal),
            ideal_steps_per_mm,
            ideal_micro_steps,
            straight_steps_per_mm,
            diagonal_steps_per_mm: diagonal.map(|f| straight_steps_per_mm / f),
            proposal,
            multiple,
            alternative,
        })
    }

    /// The width of a line of this height with the cross-section `area` (wider than high)
    fn width_for(&self, area: f64) -> Option<f64> {
        let h = self.layer;
        let w = (area - PI * h * h / 4.0) / h + h;
        (w.is_finite() && w > h).then_some(w)
    }

    /// The height of a line of this width with the cross-section `area` (lower than wide): the
    /// lower root of `(1 - π/4)·h² - w·h + area = 0`
    fn layer_for(&self, area: f64) -> Option<f64> {
        let (w, a) = (self.width, 1.0 - PI / 4.0);
        let discriminant = w * w - 4.0 * a * area;
        let h = (w - discriminant.sqrt()) / (2.0 * a);
        (discriminant >= 0.0 && h.is_finite() && h > 0.0 && h < w).then_some(h)
    }
}

/// The micro-steppings a driver takes: the powers of two from 1 to [MAX_MICRO_STEPS]
pub fn micro_step_choices() -> impl Iterator<Item = u16> {
    (0..=MAX_MICRO_STEPS.trailing_zeros()).map(|bit| 1u16 << bit)
}

/// The micro-stepping a driver takes (a power of two, 1 to [MAX_MICRO_STEPS]) nearest to `ideal`
/// on a log scale: the one whose ratio is the closest to one to one
pub fn nearest_micro_steps(ideal: f64) -> u16 {
    let top = f64::from(MAX_MICRO_STEPS).log2();
    let exponent = if ideal.is_finite() && ideal > 0.0 { ideal.log2().round().clamp(0.0, top) } else { 0.0 };
    1 << (exponent as u32)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f64, b: f64, tolerance: f64) -> bool {
        (a - b).abs() <= tolerance * b.abs()
    }

    /// The SKR Mini E3 V3 defaults: X 10 × 8 = 80 steps/mm, E 50 × 2 = 100 steps/mm
    fn skr(line: Line, target: Target) -> PerStep {
        line.per_step(80.0, 50.0, 2.0, Some(diagonal_factor(false)), target).expect("a valid line")
    }

    #[test]
    fn the_cross_section_is_slic3rs() {
        // 0.4 × 0.2: (0.4 - 0.2) × 0.2 + π·0.2²/4
        assert!(close(line_area(0.4, 0.2), 0.04 + PI * 0.01, 1e-12));
        // Taller than wide: the circle of the width
        assert!(close(line_area(0.2, 0.4), PI * 0.01, 1e-12));
        let line = Line::default();
        assert!(close(line.filament_per_mm(), (0.04 + PI * 0.01) / (PI * 1.75 * 1.75 / 4.0), 1e-12));
    }

    #[test]
    fn a_step_of_the_axis_lays_its_share_of_filament() {
        let line = Line::default();
        let k = line.filament_per_mm();
        let x = skr(line, Target::Straight);
        assert!(close(x.now.straight.e_steps, k * 100.0 / 80.0, 1e-12));
        assert_eq!(x.now.micro_steps, 2);
        assert!(close(x.ideal_steps_per_mm, 80.0 / k, 1e-12));
        assert!(close(x.ideal_micro_steps, 80.0 / k / 50.0, 1e-12));
        // ~2694 steps/mm, 53.9 micro-steps: 64 is the nearest, 1.19 E steps per X step
        assert!((2690.0..2700.0).contains(&x.ideal_steps_per_mm), "{}", x.ideal_steps_per_mm);
        assert_eq!(x.proposal.micro_steps, 64);
        assert_eq!(x.proposal.straight.whole, Whole::ONE_TO_ONE);
        assert!(close(x.proposal.straight.e_steps, k * 50.0 * 64.0 / 80.0, 1e-12));
        assert!((0.18..0.20).contains(&x.proposal.straight.error), "{}", x.proposal.straight.error);
        // With the ideal micro-stepping (not a driver's), exactly one to one
        let exact = line.per_step(80.0, 50.0, x.ideal_micro_steps, None, Target::Straight).expect("a valid line");
        assert!(close(exact.now.straight.e_steps, 1.0, 1e-12));
    }

    #[test]
    fn a_more_exact_multiple_is_offered() {
        // 53.9 micro-steps for one to one: 8 lays 0.148 E steps per X step, 7 : 1 within 4% (64: 19%)
        let x = skr(Line::default(), Target::Straight);
        let multiple = x.multiple.expect("a closer multiple");
        assert_eq!(multiple.micro_steps, 8);
        assert_eq!(multiple.straight.whole, Whole { motion: 7, e: 1 });
        assert!((0.035..0.045).contains(&multiple.straight.error), "{}", multiple.straight.error);
        // Exactly one to one with 64: nothing closer
        let exact = Line::default().per_step(80.0, 50.0 * 53.9 / 64.0, 2.0, None, Target::Straight).expect("a valid line");
        assert_eq!(exact.proposal.micro_steps, 64);
        assert!(exact.proposal.straight.is_exact());
        assert_eq!(exact.multiple, None);
        assert_eq!(exact.alternative, None);
    }

    #[test]
    fn the_line_that_makes_it_exact() {
        let line = Line::default();
        let x = skr(line, Target::Straight);
        // 19% too much E steps with 64: a 19% thinner line, narrower or lower
        let alternative = x.alternative.expect("a line within the nozzle's range");
        assert_eq!(alternative.choice.micro_steps, 64);
        assert!(alternative.choice.straight.is_exact());
        let (width, layer) = (alternative.width.expect("a width"), alternative.layer.expect("a layer"));
        assert!(width < line.width && layer < line.layer, "{width} {layer}");
        for exact in [Line { width, ..line }, Line { layer, ..line }] {
            let e = exact.per_step(80.0, 50.0, 64.0, None, Target::Straight).expect("a valid line");
            assert!(close(e.now.straight.e_steps, 1.0, 1e-9), "{exact:?}: {}", e.now.straight.e_steps);
        }
        // 40% too much E steps with 64: a 0.298 mm line is below 80% of the nozzle, a 0.138 mm
        // layer is fine
        let e_full = 1.4 * 80.0 / (64.0 * line.filament_per_mm());
        let x = line.per_step(80.0, e_full, 2.0, None, Target::Straight).expect("a valid line");
        assert_eq!((x.proposal.micro_steps, x.proposal.straight.whole), (64, Whole::ONE_TO_ONE));
        let alternative = x.alternative.expect("a layer");
        assert_eq!(alternative.width, None);
        assert!(alternative.layer.is_some_and(|h| (0.13..0.14).contains(&h)), "{:?}", alternative.layer);
    }

    #[test]
    fn diagonals_lay_more_on_a_cartesian_machine_and_less_on_a_core_xy() {
        let line = Line::default();
        let cartesian = skr(line, Target::Straight);
        let d = cartesian.now.diagonal.expect("X has diagonals");
        assert!(close(d.e_steps, cartesian.now.straight.e_steps * SQRT_2, 1e-12));
        assert!(close(cartesian.diagonal_steps_per_mm.expect("X"), cartesian.straight_steps_per_mm / SQRT_2, 1e-12));
        let core_xy = line.per_step(80.0, 50.0, 2.0, Some(diagonal_factor(true)), Target::Straight).expect("a valid line");
        assert!(close(core_xy.now.diagonal.expect("X").e_steps, core_xy.now.straight.e_steps / SQRT_2, 1e-12));
        // Z: straight lines only, whatever the target
        let z = line.per_step(400.0, 50.0, 2.0, None, Target::Both).expect("a valid line");
        assert_eq!((z.target, z.now.diagonal), (Target::Straight, None));
    }

    #[test]
    fn diagonal_lines_one_to_one() {
        // √2 more E steps on a diagonal: 38.1 micro-steps for its one to one, 32 the nearest
        let x = skr(Line::default(), Target::Diagonal);
        assert!(close(x.ideal_micro_steps, x.straight_steps_per_mm / SQRT_2 / 50.0, 1e-12));
        assert_eq!(x.proposal.micro_steps, 32);
        let d = x.proposal.diagonal.expect("X");
        assert_eq!(d.whole, Whole::ONE_TO_ONE);
        // The line that makes the diagonal exact
        let alternative = x.alternative.expect("a line");
        assert!(alternative.choice.diagonal.is_some_and(|d| d.is_exact()));
    }

    #[test]
    fn both_directions_balanced_and_the_pair_that_matches_root_two() {
        let x = skr(Line::default(), Target::Both);
        // Balanced: straight 2^-¼ and diagonal 2^¼ of one to one, 45.3 micro-steps; 64 nearest
        assert!(close(x.ideal_micro_steps, x.straight_steps_per_mm / 2f64.powf(0.25) / 50.0, 1e-12));
        assert_eq!(x.proposal.micro_steps, 64);
        // 8 micro-steps: 7 : 1 straight (+3.9%) and 5 : 1 diagonal (+5%), the closest pair
        let multiple = x.multiple.expect("a pair");
        assert_eq!(multiple.micro_steps, 8);
        assert_eq!(multiple.straight.whole, Whole { motion: 7, e: 1 });
        assert_eq!(multiple.diagonal.expect("X").whole, Whole { motion: 5, e: 1 });
        assert!(multiple.distance(Target::Both) < 0.05);
        // A line balances them within 0.6% each: 7 × √2 = 9.9, 5 × 2 = 10
        let alternative = x.alternative.expect("a line");
        assert_eq!(alternative.choice.micro_steps, 8);
        assert!(alternative.choice.distance(Target::Both) < 0.006, "{:?}", alternative.choice);
        let width = alternative.width.expect("a width");
        let e = Line { width, ..Line::default() }
            .per_step(80.0, 50.0, 8.0, Some(diagonal_factor(false)), Target::Both)
            .expect("a valid line");
        assert!(e.now.distance(Target::Both) < 0.006, "{:?}", e.now);
    }

    #[test]
    fn whole_ratios_are_nearest_on_a_log_scale() {
        assert_eq!(Whole::nearest(1.0), Whole::ONE_TO_ONE);
        assert_eq!(Whole::nearest(1.4), Whole::ONE_TO_ONE);
        assert_eq!(Whole::nearest(1.42), Whole { motion: 1, e: 2 });
        assert_eq!(Whole::nearest(0.71), Whole::ONE_TO_ONE);
        assert_eq!(Whole::nearest(0.70), Whole { motion: 2, e: 1 });
        assert_eq!(Whole::nearest(4.75), Whole { motion: 1, e: 5 });
        assert_eq!(Whole::nearest(1.0 / 26.95), Whole { motion: 27, e: 1 });
        assert_eq!(Whole::nearest(f64::NAN), Whole::ONE_TO_ONE);
        assert_eq!(Whole { motion: 7, e: 1 }.multiple(), 7);
        for target in Target::ALL {
            assert_eq!(Target::from_id(target.id()), Some(target));
        }
    }

    #[test]
    fn the_proposal_is_a_power_of_two_a_driver_takes() {
        assert_eq!(micro_step_choices().collect::<Vec<_>>(), [1, 2, 4, 8, 16, 32, 64, 128, 256]);
        assert_eq!(nearest_micro_steps(53.9), 64);
        assert_eq!(nearest_micro_steps(40.0), 32);
        assert_eq!(nearest_micro_steps(46.0), 64);
        assert_eq!(nearest_micro_steps(1.0), 1);
        assert_eq!(nearest_micro_steps(0.2), 1);
        assert_eq!(nearest_micro_steps(256.0), 256);
        assert_eq!(nearest_micro_steps(5000.0), MAX_MICRO_STEPS);
        assert_eq!(nearest_micro_steps(f64::NAN), 1);
        assert_eq!(nearest_micro_steps(0.0), 1);
    }

    #[test]
    fn a_thicker_line_needs_fewer_e_steps() {
        let thin = skr(Line::default(), Target::Straight);
        let thick = skr(Line { layer: 0.3, width: 0.6, nozzle: 0.6, ..Line::default() }, Target::Straight);
        assert!(thick.now.straight.e_steps > thin.now.straight.e_steps);
        assert!(thick.ideal_steps_per_mm < thin.ideal_steps_per_mm);
        // 2.85 mm filament: 2.65 times less filament per mm of line
        let wide = skr(Line { filament: 2.85, ..Line::default() }, Target::Straight);
        assert!(close(thin.now.straight.e_steps / wide.now.straight.e_steps, (2.85f64 / 1.75).powi(2), 1e-12));
    }

    #[test]
    fn nonsense_has_no_figures() {
        let per_step = |line: Line, axis: f64, micro: f64| line.per_step(axis, 50.0, micro, None, Target::Straight);
        // A layer above 80% of the nozzle, a line narrower than 80% of it
        assert!(per_step(Line { layer: 0.35, ..Line::default() }, 80.0, 2.0).is_none());
        assert!(per_step(Line { width: 0.3, ..Line::default() }, 80.0, 2.0).is_none());
        assert!(per_step(Line { filament: 0.5, ..Line::default() }, 80.0, 2.0).is_none());
        assert!(per_step(Line::default(), 0.0, 2.0).is_none());
        assert!(per_step(Line::default(), 80.0, f64::NAN).is_none());
        assert!(Line::default().per_step(80.0, 50.0, 2.0, Some(0.0), Target::Both).is_none());
        assert!(Line::default().check().is_ok());
    }
}
