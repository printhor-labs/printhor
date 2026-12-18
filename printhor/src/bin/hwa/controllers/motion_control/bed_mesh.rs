//! Bilinear mesh bed leveling (`with-mesh-leveling`), as Marlin's `AUTO_BED_LEVELING_BILINEAR`
//! and Klipper's `bed_mesh`: `G29` probes a grid of points of the bed, and the height of the bed
//! under the nozzle, interpolated between them, is added to the Z of the motors. See
//! `doc/MESH_LEVELING.md`.
//!
//! - It is the first stage of the projection of a position to the motors, and the last one of its
//!   inverse (see [level], [unlevel] and `motion_control::world_to_space`): the logical position
//!   (the G-code coordinates, `M114`) is the leveled one, so `G1 Z0.2` is 0.2 mm above the bed
//!   wherever it is, and the relative moves, the soft end-stops and the reports see a flat bed.
//! - The probe point (where the probe touched the bed to home Z, which defines Z0) is always a
//!   point of the grid (see [grid]), and the correction is relative to the height measured there:
//!   exactly zero at the probe point, whatever the probe read there in `G29`. The heights are kept
//!   as measured (`real`, above the bed plane of the homing), the correction is their difference
//!   to the probe point.
//! - Between the points of the grid, bilinear; outside the probed area, extrapolated: the cell at
//!   the edge goes on as it is, linear along X and along Y (Marlin's `EXTRAPOLATE_BEYOND_GRID`), so
//!   a tilted bed is followed up to its edges, beyond what the probe can reach.
//! - It fades out with the height (`M420 Z`, Marlin's `ENABLE_LEVELING_FADE_HEIGHT`): the whole
//!   correction at Z0, none at the fade height and above, so that the part ends flat. `0`: no fade.
//! - A move along XY is a straight line in the motors: its Z correction goes linearly from one end
//!   to the other. Where the bed is not a plane (a warped bed) that line would leave the mesh, so
//!   the moves are split at the lines of the grid they cross, and within a cell where the mesh bends
//!   along them (a diagonal across a twisted cell, see [BedMesh::splits]), only as much as needed to
//!   keep the nozzle within [SPLIT_TOLERANCE_MM] of the mesh, as faded at their height. A flat or
//!   tilted bed (a plane) needs no split, nor any bed at the fade height and above.
//!
//! The mesh is a global state (the projections are free functions of the positions), behind a
//! critical section: only scalars are copied out of it.

#[cfg(any(feature = "with-motion-anthropomorphic-kinematics", feature = "with-motion-delta-kinematics"))]
compile_error!("with-mesh-leveling needs a Cartesian or Core-XY machine (its Z is the height of the tool)");
// The grid is over the bed: X and Y
#[cfg(not(all(feature = "with-x-axis", feature = "with-y-axis")))]
compile_error!("feature `with-mesh-leveling` requires `with-x-axis` and `with-y-axis`");

use crate::hwa;
use core::cell::RefCell;
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use hwa::math::{self, CoordSel, Real, TVector};

/// The points of the grid along X (Marlin's `GRID_MAX_POINTS_X`, Klipper's `probe_count`): 2 to
/// 15. Each one takes a number of RAM (and of EEPROM with `M500`) per point of the other axis
#[const_env::env_item("MESH_LEVELING_POINTS_X")]
const MESH_LEVELING_POINTS_X: u8 = 3;

/// The points of the grid along Y: 2 to 15
#[const_env::env_item("MESH_LEVELING_POINTS_Y")]
const MESH_LEVELING_POINTS_Y: u8 = 3;

/// The margin (mm) of the probed area to the edges of the world size box around the world center
/// (the bed), as Marlin's `PROBING_MARGIN`: the probe also stays within what the nozzle can reach
/// (its offset, `M851`), and the area stays centered on the bed (see [grid])
#[const_env::env_item("MESH_LEVELING_INSET_MM")]
const MESH_LEVELING_INSET_MM: f32 = 10.0;

/// The default fade height (mm, `M420 Z`), as Marlin's `DEFAULT_LEVELING_FADE_HEIGHT`: the
/// correction fades out linearly up to it. `0`: it never fades
#[const_env::env_item("MESH_LEVELING_FADE_HEIGHT_MM")]
const MESH_LEVELING_FADE_HEIGHT_MM: f32 = 10.0;

/// The largest deviation (mm) between a split move and the mesh (see [BedMesh::splits]): 1/20 of a
/// 0.2 mm layer
pub const SPLIT_TOLERANCE_MM: f32 = 0.01;

const fn points(n: u8) -> usize {
    if n < 2 {
        2
    } else if n > 15 {
        15
    } else {
        n as usize
    }
}

/// The points of the grid along X
pub const POINTS_X: usize = points(MESH_LEVELING_POINTS_X);
/// The points of the grid along Y
pub const POINTS_Y: usize = points(MESH_LEVELING_POINTS_Y);

/// The mesh of the build: [POINTS_X] × [POINTS_Y]
pub type Mesh = BedMesh<POINTS_X, POINTS_Y>;

/// The pieces a move takes within a cell at most (see [BedMesh::splits]). Along a move a cell
/// bends as a parabola: its chord bulges at most a quarter of the cell twist (`h00 + h11 - h10 -
/// h01`, across its diagonal), and that bulge shrinks with the square of the length of the
/// piece. So 4 pieces keep the nozzle within a bulge of up to 16 times [SPLIT_TOLERANCE_MM] (a
/// twist of 0.64 mm per cell, faded); beyond, within a sixteenth of it
const CELL_PIECES: usize = 4;

/// Where a move is split (fractions of its length, increasing): at the lines of the grid it
/// crosses, and within the cells where it bends (see [BedMesh::splits])
pub type Splits = heapless::Vec<Real, { (POINTS_X + POINTS_Y + 1) * CELL_PIECES }>;

/// The lines of the grid a move crosses, and its ends
type Crossings = heapless::Vec<Real, { POINTS_X + POINTS_Y + 2 }>;

/// The candidate breakpoints of a move: its ends, the lines of the grid it crosses and the even
/// pieces of the cells that bend along it
type Breakpoints = heapless::Vec<Real, { (POINTS_X + POINTS_Y + 1) * CELL_PIECES + 1 }>;

/// The largest deviation on a piece of a move within a cell, from the deviations `d0` at its start,
/// `dm` at its middle and `d1` at its end: between the mesh, a parabola there, and a line (the
/// chord of the move). As `d(s) = d0·(1 − s) + d1·s − a·s·(1 − s)`, `s` from 0 to 1, with `a = 2·(d0
/// + d1) − 4·dm`: its vertex when within the piece
fn peak(d0: Real, dm: Real, d1: Real) -> Real {
    let mut peak = d0.abs().max(dm.abs()).max(d1.abs());
    let a = (d0 + d1) * math::TWO - dm * math::FOUR;
    // The vertex `s = ½ + (d0 − d1) / 2a` is within the piece when |d0 − d1| < |a| (also the bound
    // of the division)
    if (d0 - d1).abs() < a.abs() {
        let s = math::HALF + (d0 - d1) / (a * math::TWO);
        peak = peak.max((d0 * (math::ONE - s) + d1 * s - a * s * (math::ONE - s)).abs());
    }
    peak
}

/// The grid `G29` probes (see [grid]): the X of its columns and the Y of its rows (logical X, Y of
/// the probe, not of the nozzle; increasing), and which of its points is the probe point
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Grid<const NX: usize, const NY: usize> {
    pub lines_x: [Real; NX],
    pub lines_y: [Real; NY],
    /// The column and the row of the probe point: where the probe touched the bed to home Z
    pub reference: [usize; 2],
}

/// The grid of `G29`, of the probe (logical X, Y of the probe, not of the nozzle):
///
/// * Its area: centered on the bed, within the margin ([MESH_LEVELING_INSET_MM], Marlin's
///   `PROBING_MARGIN`) and where the probe can go: each side as far from the center as the nearer
///   one can go (the side the probe can not get to limits the other one too). The bed is the world
///   size box (`size`) around the world center (`center`: `DEFAULT_WORLD_CENTER_FU`, frame
///   coordinates; `S/2` on an FDM whose bed has its corner at X0 Y0, 110 × 110 for a 220 mm bed; `0`
///   on a CNC whose origin is the middle of the table). The nozzle stays within the travel
///   (`travel_lo .. travel_hi`, which may extend off the bed, up to the end-stops), so the probe
///   within it shifted by its offset (`probe_offset`, `M851`). Beyond the area the mesh is
///   extrapolated (see [BedMesh::height]).
/// * Its points: evenly spaced over the area, but the one nearest to the probe point
///   (`probe_point`: where the probe touched the bed when the homing found Z0, see
///   `MotionConfig::get_logical_z_probe_point`), which is moved onto it. The probe point is always a
///   point of the grid, measured as any other: the correction is relative to its height (see
///   [BedMesh::correction]). The cells next to it are up to half a spacing longer or shorter (a
///   probe point at the center of an odd grid moves nothing). A probe point within the margin
///   extends the area up to it.
///
/// `None` when the probe can not reach the center of the bed within the margin, or the probe point
/// is out of its reach
pub fn grid<const NX: usize, const NY: usize>(
    travel: ([Real; 2], [Real; 2]),
    center: [Real; 2],
    size: [Real; 2],
    probe_offset: [Real; 2],
    probe_point: [Real; 2],
) -> Option<Grid<NX, NY>> {
    grid_within(travel, center, size, probe_offset, probe_point, Real::from_f32(MESH_LEVELING_INSET_MM))
}

fn grid_within<const NX: usize, const NY: usize>(
    (travel_lo, travel_hi): ([Real; 2], [Real; 2]),
    center: [Real; 2],
    size: [Real; 2],
    probe_offset: [Real; 2],
    probe_point: [Real; 2],
    inset: Real,
) -> Option<Grid<NX, NY>> {
    let mut range = [(math::ZERO, math::ZERO); 2];
    for (k, r) in range.iter_mut().enumerate() {
        let (low, high) = (travel_lo[k] + probe_offset[k], travel_hi[k] + probe_offset[k]);
        // The probe point: where the probe went to home Z, so within its reach
        let point = probe_point[k];
        if !hwa::drivers::motion_driver::probe_reaches(point - probe_offset[k], Some(travel_lo[k]), Some(travel_hi[k])) {
            return None;
        }
        // Centered on the bed: as far from its center on both sides as the margin and the reach of
        // the probe let the nearer side go
        let half = (size[k] / math::TWO - inset).min(center[k] - low).min(high - center[k]);
        if !half.is_defined_positive() {
            return None;
        }
        let (low, high) = (center[k] - half, center[k] + half);
        // Up to the probe point, if it is within the margin
        *r = (low.min(point), high.max(point));
    }
    let (lines_x, rx) = lines::<NX>(range[0], probe_point[0])?;
    let (lines_y, ry) = lines::<NY>(range[1], probe_point[1])?;
    Some(Grid {
        lines_x,
        lines_y,
        reference: [rx, ry],
    })
}

/// `N` lines evenly spaced from `low` to `high`, the nearest one to `point` (within them) moved
/// onto it, and its index
fn lines<const N: usize>((low, high): (Real, Real), point: Real) -> Option<([Real; N], usize)> {
    if N < 2 || !(high - low).is_defined_positive() {
        return None;
    }
    let spacing = (high - low) / Real::from_lit(N as i64 - 1, 0);
    let mut lines = [low; N];
    for (k, line) in lines.iter_mut().enumerate() {
        *line = low + spacing * Real::from_lit(k as i64, 0);
    }
    // The last one exactly at the end of the area (no rounding)
    if let Some(last) = lines.last_mut() {
        *last = high;
    }
    let k = ((point - low) / spacing).round().int().clamp(0, N as i64 - 1) as usize;
    *lines.get_mut(k)? = point;
    Some((lines, k))
}

/// The fade height of the build (world units)
pub fn default_fade_height() -> Real {
    Real::from_f32(MESH_LEVELING_FADE_HEIGHT_MM)
}

/// The probed heights of the bed and how they apply: a grid of `NX` columns (along X) and `NY` rows
/// (along Y). The firmware has one, of [POINTS_X] × [POINTS_Y] ([Mesh]); the tests take any size
#[derive(Clone, Copy)]
pub struct BedMesh<const NX: usize, const NY: usize> {
    /// The heights of the points as measured (`real`, world units above the bed plane of the
    /// homing): `[row][column]`, rows along Y (from the front), columns along X (from the left)
    heights: [[Real; NX]; NY],
    /// The X of the columns (increasing)
    lines_x: [Real; NX],
    /// The Y of the rows (increasing)
    lines_y: [Real; NY],
    /// The column and the row of the probe point (see [Grid::reference])
    reference: [u8; 2],
    /// Every point probed
    valid: bool,
    /// Applied (`M420 S1`, a `G29` that ends well)
    enabled: bool,
    /// `M420 Z`; `None`: the build default
    fade_height: Option<Real>,
}

impl<const NX: usize, const NY: usize> BedMesh<NX, NY> {
    pub const fn new() -> Self {
        Self {
            heights: [[math::ZERO; NX]; NY],
            lines_x: [math::ZERO; NX],
            lines_y: [math::ZERO; NY],
            reference: [0; 2],
            valid: false,
            enabled: false,
            fade_height: None,
        }
    }

    /// Starts a new mesh over `grid`: not valid (nor applied) until every point is set and
    /// [Self::finish]
    pub fn begin(&mut self, grid: &Grid<NX, NY>) {
        *self = Self {
            lines_x: grid.lines_x,
            lines_y: grid.lines_y,
            reference: [grid.reference[0] as u8, grid.reference[1] as u8],
            fade_height: self.fade_height,
            ..Self::new()
        };
    }

    /// The grid of the mesh
    pub fn grid(&self) -> Grid<NX, NY> {
        Grid {
            lines_x: self.lines_x,
            lines_y: self.lines_y,
            reference: self.reference(),
        }
    }

    /// The column and the row of the probe point
    pub fn reference(&self) -> [usize; 2] {
        [self.reference[0] as usize, self.reference[1] as usize]
    }

    /// The X, Y of the point at column `i`, row `j`
    pub fn point(&self, i: usize, j: usize) -> [Real; 2] {
        [
            self.lines_x.get(i).copied().unwrap_or(math::ZERO),
            self.lines_y.get(j).copied().unwrap_or(math::ZERO),
        ]
    }

    /// The height measured at column `i`, row `j` (`real`: above the bed plane of the homing)
    pub fn height_at(&self, i: usize, j: usize) -> Real {
        self.heights.get(j).and_then(|r| r.get(i)).copied().unwrap_or(math::ZERO)
    }

    /// The height measured at the probe point (`real`): what the probe read in `G29` where it read
    /// Z0 in the homing
    pub fn reference_height(&self) -> Real {
        let [i, j] = self.reference();
        self.height_at(i, j)
    }

    /// The correction of the mesh at column `i`, row `j` (at Z0): its height relative to the probe
    /// point. What `M420 V` reports
    pub fn correction_at(&self, i: usize, j: usize) -> Real {
        self.height_at(i, j) - self.reference_height()
    }

    pub fn set_height(&mut self, i: usize, j: usize, z: Real) {
        if let Some(h) = self.heights.get_mut(j).and_then(|r| r.get_mut(i)) {
            *h = z;
        }
    }

    /// Every point is set: valid (not applied yet) when the lines of the grid increase and the
    /// probe point is a point of it
    pub fn finish(&mut self) {
        let increasing = |lines: &[Real]| lines.windows(2).all(|w| (w[1] - w[0]).is_defined_positive());
        self.valid = increasing(&self.lines_x)
            && increasing(&self.lines_y)
            && (self.reference[0] as usize) < NX
            && (self.reference[1] as usize) < NY;
    }

    /// Forgets the mesh (`M502`): not valid, not applied, the build fade height
    pub fn reset(&mut self) {
        *self = Self::new();
    }

    pub fn is_valid(&self) -> bool {
        self.valid
    }

    pub fn is_enabled(&self) -> bool {
        self.enabled
    }

    /// Valid and applied
    pub fn is_active(&self) -> bool {
        self.valid && self.enabled
    }

    /// Applies the mesh (or not). Only a valid one: `false` when asked to apply an invalid one
    pub fn set_enabled(&mut self, enabled: bool) -> bool {
        self.enabled = enabled && self.valid;
        self.enabled == enabled
    }

    pub fn fade_height(&self) -> Real {
        self.fade_height.unwrap_or_else(default_fade_height)
    }

    /// `None`: the build default
    pub fn set_fade_height(&mut self, height: Option<Real>) {
        self.fade_height = height.map(|h| h.max(math::ZERO));
    }

    /// The probed area: its first and last points (X, Y)
    pub fn area(&self) -> ([Real; 2], [Real; 2]) {
        (self.point(0, 0), self.point(NX - 1, NY - 1))
    }

    /// The values `M500` stores (see [Self::store])
    pub const WORDS: usize = 5 + NX + NY + NX * NY;

    /// Its [Self::WORDS] values, as `M500` stores them: applied (1/0), the fade height (`None`: the
    /// build default), valid (1/0), the probe point (its column and row), the X of the columns, the
    /// Y of the rows, the heights as measured (by rows from the front)
    pub fn store(&self, mut put: impl FnMut(Option<Real>)) {
        let flag = |b: bool| Some(if b { math::ONE } else { math::ZERO });
        put(flag(self.enabled));
        put(self.fade_height);
        put(flag(self.valid));
        for k in self.reference {
            put(Some(Real::from_lit(k as i64, 0)));
        }
        for v in self.lines_x.iter().chain(self.lines_y.iter()) {
            put(Some(*v));
        }
        for row in self.heights.iter() {
            for z in row.iter() {
                put(Some(*z));
            }
        }
    }

    /// The mesh of the values of [Self::store]. Not valid (nor applied) when one is missing or
    /// out of range (see [Self::finish])
    pub fn restore(mut get: impl FnMut() -> Option<Real>) -> Self {
        let mut m = Self::new();
        let enabled = get();
        m.fade_height = get().filter(|h| *h >= math::ZERO);
        let valid = get();
        let mut missing = enabled.is_none() || valid.is_none();
        for k in m.reference.iter_mut() {
            let w = get().map(|v| v.round().int()).filter(|v| (0..=u8::MAX as i64).contains(v));
            missing |= w.is_none();
            *k = w.unwrap_or(0) as u8;
        }
        for v in m.lines_x.iter_mut().chain(m.lines_y.iter_mut()) {
            let w = get();
            missing |= w.is_none();
            *v = w.unwrap_or(math::ZERO);
        }
        for row in m.heights.iter_mut() {
            for z in row.iter_mut() {
                let w = get();
                missing |= w.is_none();
                *z = w.unwrap_or(math::ZERO);
            }
        }
        if !missing && valid.is_some_and(|v| !v.is_zero()) {
            m.finish();
            m.set_enabled(enabled.is_some_and(|e| !e.is_zero()));
        }
        m
    }

    /// The cell `v` is in (the index of its first line) and where in it (0 to 1). Outside the
    /// grid, the cell at the edge, beyond it: below 0 before the first line, above 1 after the last
    /// one (extrapolated)
    fn cell(v: Real, lines: &[Real]) -> (usize, Real) {
        let last = lines.len().saturating_sub(2);
        let i = lines.iter().skip(1).take(last).take_while(|line| **line <= v).count();
        match (lines.get(i), lines.get(i + 1)) {
            (Some(a), Some(b)) if (*b - *a).is_defined_positive() => (i, (v - *a) / (*b - *a)),
            _ => (i, math::ZERO),
        }
    }

    /// The height of the bed at `x`, `y` as measured (`real`): bilinear between the four points
    /// around it. Outside the grid, extrapolated: the cell at the edge goes on as it is (linear
    /// along X and along Y, as Marlin's `EXTRAPOLATE_BEYOND_GRID`), so a plane is followed exactly
    /// up to the edges of the bed, where the probe can not go
    pub fn height(&self, x: Real, y: Real) -> Real {
        let (i, tx) = Self::cell(x, &self.lines_x);
        let (j, ty) = Self::cell(y, &self.lines_y);
        let along = |j: usize| self.height_at(i, j) + (self.height_at(i + 1, j) - self.height_at(i, j)) * tx;
        let (front, back) = (along(j), along(j + 1));
        front + (back - front) * ty
    }

    /// The share of the correction at the height `z`: 1 at Z0 (and below), none at the fade
    /// height and above
    fn fade(&self, z: Real) -> Real {
        let h = self.fade_height();
        if !h.is_defined_positive() || z <= math::ZERO {
            math::ONE
        } else if z >= h {
            math::ZERO
        } else {
            math::ONE - z / h
        }
    }

    /// What the motors add to the logical `z` at `x`, `y`: the height of the bed relative to the
    /// probe point (zero there), faded with `z`. Zero when not active
    pub fn correction(&self, x: Real, y: Real, z: Real) -> Real {
        match self.is_active() {
            true => (self.height(x, y) - self.reference_height()) * self.fade(z),
            false => math::ZERO,
        }
    }

    /// The Z of the motors (in the frame) of the logical `z` at `x`, `y`: `z` plus the
    /// [Self::correction]. The leveling stage of the projection to the motors (see [level])
    pub fn level(&self, x: Real, y: Real, z: Real) -> Real {
        z + self.correction(x, y, z)
    }

    /// The logical Z of the motors at `z_motors` (the inverse of [Self::level]): with the fade,
    /// `z_motors = z + m·(1 − z/H)` between Z0 and the fade height `H` (`m`: the correction at Z0)
    pub fn unlevel(&self, x: Real, y: Real, z_motors: Real) -> Real {
        if !self.is_active() {
            return z_motors;
        }
        let m = self.height(x, y) - self.reference_height();
        let h = self.fade_height();
        // The slope of z_motors against z: positive unless the bed is off by more than the fade
        // height (then the fade is ignored below it)
        let slope = match h.is_defined_positive() {
            true => math::ONE - m / h,
            false => math::ZERO,
        };
        if z_motors <= m || !slope.is_defined_positive() {
            // Below Z0 (or no fade): the whole correction
            z_motors - m
        } else if z_motors >= h {
            z_motors
        } else {
            (z_motors - m) / slope
        }
    }
}

impl<const NX: usize, const NY: usize> Default for BedMesh<NX, NY> {
    fn default() -> Self {
        Self::new()
    }
}

impl Mesh {
    /// Where the move from `from` to `to` (X, Y), from the logical height `z[0]` to `z[1]`, is split
    /// so that the nozzle stays within [SPLIT_TOLERANCE_MM] of the mesh, as faded at that height (the
    /// share of the lower end: the larger). None when the correction is linear along it (a plane, or
    /// within one cell along a line of the grid), nor at the fade height and above (no correction).
    /// Else at some of the candidates: the lines of the grid it crosses (the bilinear mesh bends
    /// there), and within the cells between them where the mesh bends along it (a parabola: a
    /// diagonal across a twisted cell), the even pieces that keep its bulge within the tolerance (up
    /// to [CELL_PIECES]). They are kept greedily: each piece is as long as its chord stays within
    /// the tolerance all along it (the peak of its deviation from the parabola of each cell it
    /// spans, see [peak])
    pub fn splits(&self, from: [Real; 2], to: [Real; 2], z: [Real; 2]) -> Splits {
        let mut out = Splits::new();
        let share = self.fade(z[0].min(z[1]));
        if !self.is_active() || !share.is_defined_positive() {
            return out;
        }
        // The deviation of the motors is the deviation of the mesh times its share
        let tolerance = Real::from_f32(SPLIT_TOLERANCE_MM) / share;
        let d = [to[0] - from[0], to[1] - from[1]];
        let mut crossings = Crossings::new();
        let _ = crossings.push(math::ZERO);
        for (axis, lines) in [(0usize, &self.lines_x[..]), (1usize, &self.lines_y[..])] {
            if d[axis].is_negligible() {
                continue;
            }
            for line in lines {
                let tk = (*line - from[axis]) / d[axis];
                if tk > math::ZERO && tk < math::ONE {
                    let _ = crossings.push(tk);
                }
            }
        }
        let _ = crossings.push(math::ONE);
        crossings.sort_unstable();
        let at = |tk: Real| self.height(from[0] + d[0] * tk, from[1] + d[1] * tk);
        // Within a cell, the even pieces that keep its bulge (at the middle) within the tolerance:
        // it shrinks with the square of their length
        let mut t = Breakpoints::new();
        for w in crossings.windows(2) {
            let (ts, te) = (w[0], w[1]);
            // A line of X and one of Y crossed at once (a grid point): one candidate
            if !(te - ts).is_defined_positive() {
                continue;
            }
            let _ = t.push(ts);
            let bulge = (at((ts + te) * math::HALF) - (at(ts) + at(te)) * math::HALF).abs();
            let mut n = 1usize;
            while n < CELL_PIECES && bulge > tolerance * Real::from_lit((n * n) as i64, 0) {
                n += 1;
            }
            for k in 1..n {
                let _ = t.push(ts + (te - ts) * Real::from_lit(k as i64, 0) / Real::from_lit(n as i64, 0));
            }
        }
        let _ = t.push(math::ONE);
        if t.len() < 3 {
            return out;
        }
        let t_at = |k: usize| t.get(k).copied().unwrap_or(math::ONE);
        // The mesh at each candidate and at the middle of each piece between them, once
        let (mut h, mut h_mid) = (Breakpoints::new(), Breakpoints::new());
        for k in 0..t.len() {
            let _ = h.push(at(t_at(k)));
            if k + 1 < t.len() {
                let _ = h_mid.push(at((t_at(k) + t_at(k + 1)) * math::HALF));
            }
        }
        let h_at = |v: &Breakpoints, k: usize| v.get(k).copied().unwrap_or(math::ZERO);
        // The chord from t[s] to t[e] is within the tolerance all along: on each piece between
        // candidates (within a cell: a parabola), the peak of its deviation
        let fits = |s: usize, e: usize| -> bool {
            let (ts, te) = (t_at(s), t_at(e));
            let span = te - ts;
            if !span.is_defined_positive() {
                return true;
            }
            let (hs, he) = (h_at(&h, s), h_at(&h, e));
            let off = |tk: Real, height: Real| height - (hs + (he - hs) * (tk - ts) / span);
            (s..e).all(|k| {
                let (a, b) = (t_at(k), t_at(k + 1));
                peak(off(a, h_at(&h, k)), off((a + b) * math::HALF, h_at(&h_mid, k)), off(b, h_at(&h, k + 1))) <= tolerance
            })
        };
        let last = t.len() - 1;
        let mut s = 0;
        while s < last {
            let mut e = s + 1;
            while e < last && fits(s, e + 1) {
                e += 1;
            }
            if e < last {
                let _ = out.push(t_at(e));
            }
            s = e;
        }
        out
    }
}

static MESH: Mutex<CriticalSectionRawMutex, RefCell<Mesh>> = Mutex::new(RefCell::new(Mesh::new()));

/// Reads the mesh
pub fn with<R>(f: impl FnOnce(&Mesh) -> R) -> R {
    MESH.lock(|m| f(&m.borrow()))
}

/// Changes the mesh. The positions must be rebased after a change that moves the correction (see
/// `GCodeProcessor::change_mesh`): the motors stay where they are, their logical Z changes
pub fn update<R>(f: impl FnOnce(&mut Mesh) -> R) -> R {
    MESH.lock(|m| f(&mut m.borrow_mut()))
}

/// The mesh is valid and applied
pub fn is_active() -> bool {
    with(|m| m.is_active())
}

/// The leveling stage of the projection of a world position to the motors (see
/// `motion_control::world_to_space`): the logical position (the G-code coordinates) to the
/// physical one (where the tool is in the frame), the correction of the mesh added to its Z (see
/// [BedMesh::level]). The same position when the mesh is not applied, or without X, Y or Z
pub fn level(world: &TVector<Real>) -> TVector<Real> {
    let mut out = *world;
    if let (Some(x), Some(y), Some(z)) = (world.x, world.y, world.z) {
        out.set_coord(CoordSel::Z, Some(with(|m| m.level(x, y, z))));
    }
    out
}

/// The inverse of [level], the last stage of the projection of the motors to the world (see
/// `motion_control::space_to_world`): the physical position to the logical one (see
/// [BedMesh::unlevel])
pub fn unlevel(world: &TVector<Real>) -> TVector<Real> {
    let mut out = *world;
    if let (Some(x), Some(y), Some(z)) = (world.x, world.y, world.z) {
        out.set_coord(CoordSel::Z, Some(with(|m| m.unlevel(x, y, z))));
    }
    out
}

/// See [BedMesh::splits]
pub fn splits(from: [Real; 2], to: [Real; 2], z: [Real; 2]) -> Splits {
    with(|m| m.splits(from, to, z))
}

#[cfg(test)]
mod tests {
    use super::*;
    use hwa::drivers::motion_driver::probe_reaches;

    fn r(v: f64) -> Real {
        Real::from_f32(v as f32)
    }

    fn close(a: Real, b: f64, tol: f64) -> bool {
        (a.to_f64() - b).abs() <= tol
    }

    /// The tolerance of the comparisons (mm): the precision of the build (f32 at 200 mm: ~1e-5)
    const TOL: f64 = 1e-4;

    /// A grid of `NX` × `NY` points evenly spaced over `x`, `y` (the probe point at its point
    /// `reference`)
    fn even_grid<const NX: usize, const NY: usize>(x: [f64; 2], y: [f64; 2], reference: [usize; 2]) -> Grid<NX, NY> {
        let line = |(a, b): (f64, f64), k: usize, n: usize| r(a + (b - a) * k as f64 / (n - 1) as f64);
        Grid {
            lines_x: core::array::from_fn(|k| line((x[0], x[1]), k, NX)),
            lines_y: core::array::from_fn(|k| line((y[0], y[1]), k, NY)),
            reference,
        }
    }

    /// The mesh of `grid` whose heights are measured as `f` (the `real` heights), applied
    fn measure<const NX: usize, const NY: usize>(grid: &Grid<NX, NY>, f: impl Fn(f64, f64) -> f64) -> BedMesh<NX, NY> {
        let mut m = BedMesh::new();
        m.begin(grid);
        for j in 0..NY {
            for i in 0..NX {
                let [x, y] = m.point(i, j);
                m.set_height(i, j, r(f(x.to_f64(), y.to_f64())));
            }
        }
        m.finish();
        assert!(m.set_enabled(true), "a valid mesh");
        m
    }

    /// A mesh of the build size over 0..200 (X) and 0..100 (Y), the probe point at its first point
    fn mesh(f: impl Fn(f64, f64) -> f64) -> Mesh {
        measure(&even_grid([0.0, 200.0], [0.0, 100.0], [0, 0]), f)
    }

    //#region The grid

    /// Every point of the grid reachable by the nozzle (the point minus the offset, within the
    /// travel), as G29 checks it (G30): the edges of the area are the edges of the reach, where a
    /// rounding error may land a point past them. And the lines increase
    fn check_reachable<const NX: usize, const NY: usize>(travel: ([Real; 2], [Real; 2]), g: &Grid<NX, NY>, offset: [Real; 2]) {
        for (k, lines) in [(0usize, &g.lines_x[..]), (1usize, &g.lines_y[..])] {
            assert!(lines.windows(2).all(|w| w[1] > w[0]), "increasing: {:?}", lines.iter().map(|v| v.to_f64()).collect::<Vec<_>>());
            for v in lines {
                let nozzle = *v - offset[k];
                assert!(
                    probe_reaches(nozzle, Some(travel.0[k]), Some(travel.1[k])),
                    "nozzle {} out of {}..{}",
                    nozzle.to_f64(),
                    travel.0[k].to_f64(),
                    travel.1[k].to_f64()
                );
            }
        }
    }

    fn values<const N: usize>(lines: &[Real; N]) -> [f64; N] {
        lines.map(|v| (v.to_f64() * 1e4).round() / 1e4)
    }

    /// The grid of `G29`: centered on the bed, within the margin and the reach of the probe (each
    /// side as far from the center as the nearer one can go), and the point nearest to the probe
    /// point moved onto it.
    ///
    /// A P3Steel: 220 × 220, the world center at 110, 110, the end-stops 18.2 mm left of and 21 mm
    /// in front of X0 Y0 (`DEFAULT_WORLD_ORIGIN_WU`), the probe 33 mm right of and 4 mm in front of
    /// the nozzle, the probe point at 110, 110: X 14.8, 110, 205.2 (the probe reaches 14.8 on the
    /// left, 95.2 from the center: as far on the right) and Y 25, 110, 195 (it reaches 195 at the
    /// back). The one of the user's report (2026-12-19), the nozzle within X -1..219 Y -18..202: X
    /// 32, 110, 188 and Y 22, 110, 198. A Sapphire Pro: 235 × 235, the probe 30 mm left of and 10 mm
    /// in front of the nozzle, the probe point at 82, 112: X 30, 82, 205 (30..205 around 117.5, its
    /// middle line moved onto the probe point) and Y 10, 112, 225
    #[test]
    fn the_grid_is_centered_on_the_bed_within_reach_with_the_probe_point_on_it() {
        let p3steel = ([r(-18.2), r(-21.0)], [r(201.8), r(199.0)]);
        let (offset, point) = ([r(33.0), r(-4.0)], [r(110.0), r(110.0)]);
        let g: Grid<3, 3> = grid_within(p3steel, [r(110.0); 2], [r(220.0); 2], offset, point, r(10.0)).unwrap();
        assert_eq!(values(&g.lines_x), [14.8, 110.0, 205.2]);
        assert_eq!(values(&g.lines_y), [25.0, 110.0, 195.0]);
        assert_eq!(g.reference, [1, 1]);
        check_reachable(p3steel, &g, offset);
        // Its probe point exactly a point of the grid: the same value
        assert!(g.lines_x[1] == point[0] && g.lines_y[1] == point[1]);
        let reported = ([r(-1.0), r(-18.0)], [r(219.0), r(202.0)]);
        let g: Grid<3, 3> = grid_within(reported, [r(110.0); 2], [r(220.0); 2], offset, point, r(10.0)).unwrap();
        assert_eq!(values(&g.lines_x), [32.0, 110.0, 188.0]);
        assert_eq!(values(&g.lines_y), [22.0, 110.0, 198.0]);
        check_reachable(reported, &g, offset);
        let sapphire = ([r(0.0), r(0.0)], [r(235.0), r(235.0)]);
        let (offset, point) = ([r(-30.0), r(-10.0)], [r(82.0), r(112.0)]);
        let g: Grid<3, 3> = grid_within(sapphire, [r(117.5); 2], [r(235.0); 2], offset, point, r(10.0)).unwrap();
        assert_eq!(values(&g.lines_x), [30.0, 82.0, 205.0]);
        assert_eq!(values(&g.lines_y), [10.0, 112.0, 225.0]);
        assert_eq!(g.reference, [1, 1]);
        // 5 × 4: the nearest point moved (X 30, 73.75, 117.5, 161.25, 205: the second one; Y 10,
        // 81.7, 153.3, 225: the second one)
        let g: Grid<5, 4> = grid_within(sapphire, [r(117.5); 2], [r(235.0); 2], offset, point, r(10.0)).unwrap();
        assert_eq!(values(&g.lines_x), [30.0, 82.0, 117.5, 161.25, 205.0]);
        assert_eq!(g.reference, [1, 1]);
        assert!(g.lines_y[1] == point[1] && close(g.lines_y[0], 10.0, TOL) && close(g.lines_y[3], 225.0, TOL));
        // Other end-stop positions, probe offsets and probe points: the probe point always a point
        // of the grid, every point reachable, the area centered on the bed within its margin where
        // the probe reaches (and the probe point)
        let (center, size) = ([r(110.0); 2], [r(220.0); 2]);
        for h in [-18.2, -17.3, -21.0, -5.5, -33.3, -0.1] {
            for p in [33.0, -4.0, 27.3, -41.7, 0.3] {
                for at in [110.0, 82.0, 140.5, 30.0, 12.0, 195.0] {
                    let travel = ([r(h), r(h)], [r(h + 220.0), r(h + 220.0)]);
                    let offset = [r(p), r(-p)];
                    // Where the nozzle can take the probe: as the homing does, within the travel
                    let point = [0, 1].map(|k| (r(at) - offset[k]).max(travel.0[k]).min(travel.1[k]) + offset[k]);
                    let g: Grid<3, 4> = grid_within(travel, center, size, offset, point, r(10.0)).unwrap();
                    check_reachable(travel, &g, offset);
                    let [i, j] = g.reference;
                    assert!(g.lines_x[i] == point[0] && g.lines_y[j] == point[1], "{h} {p} {at}");
                    for (k, lines) in [(0usize, &g.lines_x[..]), (1usize, &g.lines_y[..])] {
                        let half = r(100.0).min(r(110.0) - (travel.0[k] + offset[k])).min(travel.1[k] + offset[k] - r(110.0));
                        let (low, high) = (r(110.0) - half, r(110.0) + half);
                        let (first, last) = (lines[0], lines[lines.len() - 1]);
                        assert!(close(first, low.min(point[k]).to_f64(), TOL) || first == point[k], "{h} {p} {at}");
                        assert!(close(last, high.max(point[k]).to_f64(), TOL) || last == point[k], "{h} {p} {at}");
                    }
                }
            }
        }
        // A CNC whose origin is the middle of a 300 × 300 table, the probe point at X0 Y0
        let table = ([r(-150.0), r(-150.0)], [r(150.0), r(150.0)]);
        let g: Grid<3, 3> = grid_within(table, [r(0.0); 2], [r(300.0); 2], [r(0.0); 2], [r(0.0); 2], r(10.0)).unwrap();
        assert_eq!(values(&g.lines_x), [-140.0, 0.0, 140.0]);
        // A probe point within the margin: the area up to it
        let bed = ([r(0.0), r(0.0)], [r(220.0), r(220.0)]);
        let g: Grid<3, 3> = grid_within(bed, [r(110.0); 2], [r(220.0); 2], [r(0.0); 2], [r(4.0), r(110.0)], r(10.0)).unwrap();
        assert_eq!(values(&g.lines_x), [4.0, 107.0, 210.0]);
        assert_eq!(g.reference, [0, 1]);
        // A probe that cannot reach the bed: no grid; nor a probe point out of its reach
        assert!(grid_within::<3, 3>(p3steel, center, size, [r(250.0), r(0.0)], [r(240.0), r(110.0)], r(10.0)).is_none());
        assert!(grid_within::<3, 3>(p3steel, center, size, [r(0.0), r(-230.0)], [r(110.0), r(-120.0)], r(10.0)).is_none());
        assert!(grid_within::<3, 3>(p3steel, center, size, [r(33.0), r(-4.0)], [r(0.0), r(110.0)], r(10.0)).is_none());
        // Nor one that reaches a strip of the bed away from its center: no centered area
        assert!(grid_within::<3, 3>(p3steel, center, size, [r(150.0), r(0.0)], [r(140.0), r(110.0)], r(10.0)).is_none());
    }

    //#endregion

    //#region The correction

    #[test]
    fn a_plane_is_interpolated_exactly_and_extrapolated_outside() {
        let plane = |x: f64, y: f64| 0.002 * x - 0.003 * y + 0.1;
        let m = mesh(plane);
        for (x, y) in [(0.0, 0.0), (37.0, 81.0), (200.0, 100.0), (123.4, 5.6)] {
            assert!(close(m.height(r(x), r(y)), plane(x, y), TOL), "{x} {y}");
        }
        // Outside: the plane goes on, along X, along Y and past a corner
        for (x, y) in [(-20.0, 50.0), (250.0, 50.0), (100.0, -30.0), (100.0, 130.0), (-20.0, -10.0), (250.0, 150.0)] {
            assert!(close(m.height(r(x), r(y)), plane(x, y), TOL), "{x} {y}");
        }
        // A twisted bed (bilinear: a plane and an X·Y term) is followed exactly too, inside and out
        let twisted = |x: f64, y: f64| 0.002 * x - 0.003 * y + 1.5e-5 * x * y + 0.1;
        let m3 = mesh(twisted);
        for (x, y) in [(37.0, 81.0), (-20.0, 50.0), (230.0, -10.0), (-15.0, 120.0), (215.0, 112.0)] {
            assert!(close(m3.height(r(x), r(y)), twisted(x, y), TOL), "{x} {y}");
        }
        // A plane is linear along any move: never split
        assert!(m.splits([r(-10.0), r(-5.0)], [r(210.0), r(105.0)], [r(0.0), r(0.0)]).is_empty());
        // Also over a grid whose cells differ (a probe point off the even spacing)
        let g = Grid::<3, 3> {
            lines_x: [r(10.0), r(82.0), r(205.0)],
            lines_y: [r(10.0), r(112.0), r(215.0)],
            reference: [1, 1],
        };
        let m = measure(&g, plane);
        for (x, y) in [(10.0, 10.0), (50.0, 200.0), (82.0, 112.0), (150.0, 60.0), (204.0, 214.0)] {
            assert!(close(m.height(r(x), r(y)), plane(x, y), TOL), "{x} {y}");
        }
    }

    /// The correction is relative to the probe point: exactly zero there (whatever the probe read
    /// there in `G29`), the measured height minus the one of the probe point at every other point
    #[test]
    fn the_correction_is_zero_at_the_probe_point() {
        let g = Grid::<3, 3> {
            lines_x: [r(14.8), r(110.0), r(210.0)],
            lines_y: [r(10.0), r(110.0), r(195.0)],
            reference: [1, 1],
        };
        // The probe point read 0.012 in G29 (it read 0 in the homing)
        let m = measure(&g, |x, y| 0.003 * (x - 110.0) - 0.001 * (y - 110.0) + 0.012);
        assert!(close(m.reference_height(), 0.012, TOL));
        for z in [-0.3, 0.0, 0.2, 5.0, 20.0] {
            assert!(m.correction(r(110.0), r(110.0), r(z)).is_zero(), "z {z}");
            assert!(m.level(r(110.0), r(110.0), r(z)) == r(z), "z {z}");
        }
        for j in 0..3 {
            for i in 0..3 {
                let [x, y] = m.point(i, j);
                let expected = m.height_at(i, j).to_f64() - 0.012;
                assert!(close(m.correction_at(i, j), expected, TOL), "{i} {j}");
                assert!(close(m.correction(x, y, r(0.0)), expected, TOL), "{i} {j}");
            }
        }
    }

    #[test]
    fn the_correction_fades_with_the_height_and_unlevel_inverts_it() {
        let mut m = mesh(|x, _| 0.001 * x);
        m.set_fade_height(Some(r(10.0)));
        let (x, y) = (r(150.0), r(40.0));
        assert!(close(m.correction(x, y, r(0.0)), 0.15, TOL));
        assert!(close(m.correction(x, y, r(5.0)), 0.075, TOL));
        assert!(close(m.correction(x, y, r(10.0)), 0.0, 1e-6));
        assert!(close(m.correction(x, y, r(-0.2)), 0.15, TOL));
        for z in [-0.5, 0.0, 0.2, 3.0, 9.99, 10.0, 25.0] {
            let motors = m.level(x, y, r(z));
            assert!(close(m.unlevel(x, y, motors), z, TOL), "z {z}");
        }
        // No fade: the whole correction at every height
        m.set_fade_height(Some(r(0.0)));
        assert!(close(m.correction(x, y, r(100.0)), 0.15, TOL));
        assert!(close(m.unlevel(x, y, r(100.15)), 100.0, 1e-3));
        // Not applied: nothing
        m.set_enabled(false);
        assert!(close(m.correction(x, y, r(0.0)), 0.0, 1e-9));
        assert!(close(m.unlevel(x, y, r(1.0)), 1.0, 1e-9));
    }

    #[test]
    fn an_invalid_mesh_is_never_applied() {
        let mut m = Mesh::new();
        assert!(!m.set_enabled(true));
        assert!(!m.is_active());
        assert!(m.set_enabled(false));
        let g = even_grid([0.0, 100.0], [0.0, 100.0], [0, 0]);
        m.begin(&g);
        assert!(!m.set_enabled(true));
        m.finish();
        assert!(m.set_enabled(true) && m.is_active());
        // A new probing invalidates it, keeping the fade height
        m.set_fade_height(Some(r(4.0)));
        m.begin(&g);
        assert!(!m.is_active() && close(m.fade_height(), 4.0, 1e-6));
        // Lines that do not increase: never valid
        let mut flat = g;
        flat.lines_x[1] = flat.lines_x[0];
        m.begin(&flat);
        m.finish();
        assert!(!m.is_valid() && !m.set_enabled(true));
    }

    #[test]
    fn the_stored_mesh_is_restored_as_it_was() {
        let g = Grid::<3, 3> {
            lines_x: [r(10.0), r(82.0), r(205.0)],
            lines_y: [r(10.0), r(112.0), r(215.0)],
            reference: [1, 2],
        };
        let mut m = measure(&g, |x, y| 0.001 * x - 0.002 * y + 0.03);
        m.set_fade_height(Some(r(6.0)));
        let mut words: heapless::Vec<Option<Real>, { BedMesh::<3, 3>::WORDS }> = heapless::Vec::new();
        m.store(|v| {
            let _ = words.push(v);
        });
        assert_eq!(words.len(), BedMesh::<3, 3>::WORDS);
        let mut it = words.iter().copied();
        let back = BedMesh::<3, 3>::restore(|| it.next().flatten());
        assert!(back.is_active() && close(back.fade_height(), 6.0, 1e-6));
        assert!(back.grid() == m.grid());
        assert!(close(back.correction(r(150.0), r(30.0), r(0.0)), m.correction(r(150.0), r(30.0), r(0.0)).to_f64(), 1e-6));
        // A missing value (an image of a build without the feature): no mesh
        for missing in [0, 2, 4, 9, 15] {
            let mut it = words.iter().copied().enumerate().map(|(k, v)| if k == missing { None } else { v });
            let broken = BedMesh::<3, 3>::restore(|| it.next().flatten());
            assert!(!broken.is_valid() && !broken.is_active(), "{missing}");
        }
        // A probe point off the grid: no mesh
        let mut it = words.iter().copied().enumerate().map(|(k, v)| if k == 3 { Some(r(3.0)) } else { v });
        assert!(!BedMesh::<3, 3>::restore(|| it.next().flatten()).is_valid());
        // The build default fade height when not set
        let fresh = Mesh::new();
        fresh.store(|_| {});
        assert!(close(fresh.fade_height(), MESH_LEVELING_FADE_HEIGHT_MM as f64, 1e-6));
    }

    #[test]
    fn a_warped_bed_splits_the_moves_where_they_leave_the_mesh() {
        // A bowl: high at the edges, low in the middle (a bilinear mesh bends at its lines)
        let bowl = |x: f64, y: f64| 0.0004 * ((x - 100.0).powi(2) / 100.0 + (y - 50.0).powi(2) / 25.0);
        let m = mesh(bowl);
        let (from, to) = ([r(-5.0), r(10.0)], [r(205.0), r(90.0)]);
        let splits = m.splits(from, to, [r(0.0), r(0.0)]);
        if POINTS_X * POINTS_Y > 4 {
            assert!(!splits.is_empty(), "a long move over a bowl is split");
        }
        // The pieces follow the mesh within the tolerance, at the ends of every piece and between
        let mut ends: heapless::Vec<f64, 64> = heapless::Vec::new();
        let _ = ends.push(0.0);
        for s in splits.iter() {
            let _ = ends.push(s.to_f64());
        }
        let _ = ends.push(1.0);
        let at = |t: f64| {
            let (x, y) = (
                from[0].to_f64() + (to[0].to_f64() - from[0].to_f64()) * t,
                from[1].to_f64() + (to[1].to_f64() - from[1].to_f64()) * t,
            );
            m.height(r(x), r(y)).to_f64()
        };
        for w in ends.windows(2) {
            let (a, b) = (w[0], w[1]);
            assert!(b > a);
            for k in 0..=50 {
                let t = a + (b - a) * k as f64 / 50.0;
                let chord = at(a) + (at(b) - at(a)) * (t - a) / (b - a);
                assert!((at(t) - chord).abs() <= SPLIT_TOLERANCE_MM as f64 + 1e-5, "t {t} in [{a}, {b}]");
            }
        }
        // A short move inside a cell (it bends along it less than the tolerance) is not split
        assert!(m.splits([r(10.0), r(10.0)], [r(20.0), r(12.0)], [r(0.0), r(0.0)]).is_empty());
    }

    //#endregion

    //#region Tilted beds: study them with your own measurements
    //
    // Each test is a table: the heights `G29` measured (`real`: above the bed plane the homing
    // found, as `G30` reports them) and what the motors must do. Change the numbers for the ones of
    // your bed (the `debug-mesh-leveling` report has them, see `doc/MESH_LEVELING.md`) and run
    //
    //     cargo test --bin printhor --no-default-features --features native,cartessian-fdm,with-mesh-leveling bed_mesh -- --nocapture

    /// A bed measured by `G29`: the X of the columns, the Y of the rows, the probe point (column,
    /// row) and the heights as measured (`real`), the rows from the front
    struct Measured<const NX: usize, const NY: usize> {
        x: [f64; NX],
        y: [f64; NY],
        probe_point: [usize; 2],
        real: [[f64; NX]; NY],
    }

    impl<const NX: usize, const NY: usize> Measured<NX, NY> {
        /// The mesh `G29` leaves, applied, with the fade height `fade` (mm, 0: no fade)
        fn mesh(&self, fade: f64) -> BedMesh<NX, NY> {
            let grid = Grid {
                lines_x: self.x.map(r),
                lines_y: self.y.map(r),
                reference: self.probe_point,
            };
            let mut m = BedMesh::new();
            m.begin(&grid);
            for (j, row) in self.real.iter().enumerate() {
                for (i, z) in row.iter().enumerate() {
                    m.set_height(i, j, r(*z));
                }
            }
            m.finish();
            assert!(m.set_enabled(true), "a valid mesh (the lines must increase)");
            m.set_fade_height(Some(r(fade)));
            m
        }
    }

    /// Checks the motors of a table of `(x, y, z, z_motors)`: the nozzle at the logical `z` over
    /// `x`, `y` puts the Z of the motors at `z_motors` (mm), and from there the inverse projection
    /// gives `z` back
    fn check_motors<const NX: usize, const NY: usize>(m: &BedMesh<NX, NY>, table: &[(f64, f64, f64, f64)]) {
        std::println!("      X        Y        Z   motors Z (expected)");
        for &(x, y, z, z_motors) in table {
            let motors = m.level(r(x), r(y), r(z));
            std::println!("{x:>7.2}  {y:>7.2}  {z:>7.3}  {:>8.4} ({z_motors:.4})", motors.to_f64());
            assert!(close(motors, z_motors, TOL), "X{x} Y{y} Z{z}: the motors at {} instead of {z_motors}", motors.to_f64());
            assert!(close(m.unlevel(r(x), r(y), motors), z, TOL), "X{x} Y{y} Z{z}: the inverse projection");
        }
    }

    /// A bed tilted along X: 0.4 mm higher at the right end of the grid than at the probe point
    /// (in the middle) and 0.4 mm lower at the left end, the same along Y. In `G29` the probe point
    /// read 0.010 (it read 0 in the homing: the repeatability of the probe, or the bed heated
    /// since): the mesh is relative to it, so that 0.010 does not move Z0 anywhere
    #[test]
    fn a_bed_tilted_along_x() {
        let bed = Measured {
            x: [20.0, 110.0, 200.0],
            y: [20.0, 110.0, 200.0],
            probe_point: [1, 1],
            real: [
                // Y 20: X 20, 110, 200
                [-0.390, 0.010, 0.410],
                // Y 110
                [-0.390, 0.010, 0.410],
                // Y 200
                [-0.390, 0.010, 0.410],
            ],
        };
        let m = bed.mesh(10.0);
        // The correction: 0.4/90 mm per mm along X from the probe point, faded up to 10 mm
        check_motors(
            &m,
            &[
                // The probe point: never corrected
                (110.0, 110.0, 0.0, 0.0),
                (110.0, 50.0, 0.2, 0.2),
                // The ends of the grid at Z0: the whole correction
                (20.0, 110.0, 0.0, -0.4),
                (200.0, 20.0, 0.0, 0.4),
                // The first layer: 98% of it (0.2 of a fade of 10)
                (200.0, 200.0, 0.2, 0.2 + 0.4 * 0.98),
                (155.0, 75.0, 0.2, 0.2 + 0.2 * 0.98),
                // Half the correction at half the fade height, none above it
                (200.0, 110.0, 5.0, 5.0 + 0.2),
                (200.0, 110.0, 10.0, 10.0),
                (200.0, 110.0, 25.0, 25.0),
                // Outside the grid: extrapolated, the tilt goes on (20 mm beyond each end: 0.4/90
                // mm per mm more)
                (0.0, 110.0, 0.0, -0.4 - 20.0 * 0.4 / 90.0),
                (220.0, 240.0, 0.0, 0.4 + 20.0 * 0.4 / 90.0),
            ],
        );
    }

    /// A bed tilted along both axes (a plane: 0.004 mm/mm along X, 0.002 along Y), probed on a 3 × 3
    /// grid whose middle line along X is not in the middle (the probe point at X 82: a Sapphire Pro).
    /// A plane is interpolated exactly however the points are spaced, and extrapolated exactly
    #[test]
    fn a_bed_tilted_along_x_and_y() {
        let plane = |x: f64, y: f64| 0.004 * (x - 82.0) + 0.002 * (y - 112.0);
        let bed = Measured {
            x: [10.0, 82.0, 205.0],
            y: [10.0, 112.0, 215.0],
            probe_point: [1, 1],
            real: [
                // Y 10: X 10, 82, 205 (the plane at each point)
                [-0.492, -0.204, 0.288],
                // Y 112
                [-0.288, 0.000, 0.492],
                // Y 215
                [-0.082, 0.206, 0.698],
            ],
        };
        for (j, row) in bed.real.iter().enumerate() {
            for (i, z) in row.iter().enumerate() {
                assert!((z - plane(bed.x[i], bed.y[j])).abs() < 1e-9, "the table is the plane at {i} {j}");
            }
        }
        // No fade: the whole correction at every height
        let m = bed.mesh(0.0);
        let mut table = std::vec::Vec::new();
        // Also outside the grid, up to the edges of a 235 mm bed
        for (x, y) in [(82.0, 112.0), (10.0, 10.0), (205.0, 215.0), (40.0, 170.0), (150.0, 60.0), (199.9, 11.1), (0.0, 0.0), (235.0, 235.0), (0.0, 235.0)] {
            for z in [0.0, 0.2, 30.0] {
                table.push((x, y, z, z + plane(x, y)));
            }
        }
        check_motors(&m, &table);
    }

    /// The `debug-mesh-leveling` report of a `G29` and the `G30`s after it, as the host captures it:
    /// replace it by yours (the other lines are ignored, the whole log can be pasted). This one is a
    /// P3Steel (3 × 3, the probe 33 mm right of and 4 mm in front of the nozzle), its bed tilted
    /// (0.0035 mm/mm along X, -0.002 along Y), a bit bowed (0.03 mm at the corners) and the probe
    /// point 0.0075 higher in `G29` than in the homing
    const CAPTURE: &str = "\
echo:MESH G29 grid:3x3 probe-point:i1 j1 X:110.0000 Y:110.0000 probe-offset:X33.0000 Y-4.0000
echo:MESH probe i:0 j:0 X:14.8000 Y:10.0000 real:-0.0959
echo:MESH probe i:1 j:0 X:110.0000 Y:10.0000 real:+0.2217
echo:MESH probe i:2 j:0 X:210.0000 Y:10.0000 real:+0.5880
echo:MESH probe i:2 j:1 X:210.0000 Y:110.0000 real:+0.3740
echo:MESH probe i:1 j:1 X:110.0000 Y:110.0000 real:+0.0075
echo:MESH probe i:0 j:1 X:14.8000 Y:110.0000 real:-0.3131
echo:MESH probe i:0 j:2 X:14.8000 Y:195.0000 real:-0.4706
echo:MESH probe i:1 j:2 X:110.0000 Y:195.0000 real:-0.1530
echo:MESH probe i:2 j:2 X:210.0000 Y:195.0000 real:+0.2129
echo:MESH point i:0 j:0 X:14.8000 Y:10.0000 real:-0.0959 correction:-0.1034 corrected:+0.0075
echo:MESH point i:1 j:0 X:110.0000 Y:10.0000 real:+0.2217 correction:+0.2142 corrected:+0.0075
echo:MESH point i:2 j:0 X:210.0000 Y:10.0000 real:+0.5880 correction:+0.5805 corrected:+0.0075
echo:MESH point i:0 j:1 X:14.8000 Y:110.0000 real:-0.3131 correction:-0.3206 corrected:+0.0075
echo:MESH point i:1 j:1 X:110.0000 Y:110.0000 real:+0.0075 correction:+0.0000 corrected:+0.0075
echo:MESH point i:2 j:1 X:210.0000 Y:110.0000 real:+0.3740 correction:+0.3665 corrected:+0.0075
echo:MESH point i:0 j:2 X:14.8000 Y:195.0000 real:-0.4706 correction:-0.4781 corrected:+0.0075
echo:MESH point i:1 j:2 X:110.0000 Y:195.0000 real:-0.1530 correction:-0.1605 corrected:+0.0075
echo:MESH point i:2 j:2 X:210.0000 Y:195.0000 real:+0.2129 correction:+0.2054 corrected:+0.0075
ok
echo:MESH G30 X:60.0000 Y:60.0000 real:-0.0591 correction:-0.0605 corrected:+0.0014
echo:MESH G30 X:160.0000 Y:150.0000 real:+0.1076 correction:+0.1076 corrected:+0.0000
echo:MESH G30 X:110.0000 Y:30.0000 real:+0.1775 correction:+0.1714 corrected:+0.0061
echo:MESH G30 X:190.0000 Y:180.0000 real:+0.1658 correction:+0.1606 corrected:+0.0052
echo:MESH G30 X:40.0000 Y:170.0000 real:-0.3453 correction:-0.3475 corrected:+0.0022
";

    /// How far (mm) the mesh may miss a `G30` of the capture: what the bilinear interpolation can
    /// not follow (a bowed bed between the points) and the repeatability of the probe. A quarter of
    /// a 0.2 mm layer
    const CAPTURE_TOLERANCE_MM: f64 = 0.05;

    /// A `G30` of the capture: where, what it measured and, with the mesh applied, its correction
    /// there and what it leaves
    struct Check {
        x: f64,
        y: f64,
        real: f64,
        correction: Option<f64>,
        corrected: Option<f64>,
    }

    /// The value of `key:` in a line of the report
    fn word(line: &str, key: &str) -> Option<f64> {
        line.split_whitespace().find_map(|w| w.strip_prefix(key)).and_then(|v| v.parse::<f64>().ok())
    }

    /// The mesh of a capture (its `point` lines: the heights as measured, `real`) and its `G30`s
    fn parse<const NX: usize, const NY: usize>(capture: &str) -> (Measured<NX, NY>, std::vec::Vec<(usize, usize, f64)>, std::vec::Vec<Check>) {
        let lines = capture.lines().filter_map(|l| l.trim().strip_prefix("echo:MESH "));
        let mut bed = Measured {
            x: [f64::NAN; NX],
            y: [f64::NAN; NY],
            probe_point: [0, 0],
            real: [[f64::NAN; NX]; NY],
        };
        let (mut corrections, mut checks) = (std::vec::Vec::new(), std::vec::Vec::new());
        for line in lines {
            // The header of `G29` or of `M420 V` (a stored mesh): the grid and its probe point
            if let Some(rest) = line.strip_prefix("G29 ").or_else(|| line.strip_prefix("M420 ")) {
                let size = rest.split_whitespace().find_map(|w| w.strip_prefix("grid:")).unwrap_or("");
                assert_eq!(size, std::format!("{NX}x{NY}"), "the grid of the capture: test it as `parse::<columns, rows>`");
                let at = |key: &str| word(rest, key).unwrap_or(-1.0) as usize;
                bed.probe_point = [at("probe-point:i"), at("j")];
            } else if line.starts_with("point ") {
                let (i, j) = (word(line, "i:").unwrap_or(-1.0) as usize, word(line, "j:").unwrap_or(-1.0) as usize);
                assert!(i < NX && j < NY, "a point off the grid: {line}");
                bed.x[i] = word(line, "X:").unwrap_or(f64::NAN);
                bed.y[j] = word(line, "Y:").unwrap_or(f64::NAN);
                bed.real[j][i] = word(line, "real:").unwrap_or(f64::NAN);
                if let Some(c) = word(line, "correction:") {
                    corrections.push((i, j, c));
                }
            } else if line.starts_with("G30 ") {
                checks.push(Check {
                    x: word(line, "X:").unwrap_or(f64::NAN),
                    y: word(line, "Y:").unwrap_or(f64::NAN),
                    real: word(line, "real:").unwrap_or(f64::NAN),
                    correction: word(line, "correction:"),
                    corrected: word(line, "corrected:"),
                });
            }
        }
        assert!(bed.x.iter().chain(bed.y.iter()).chain(bed.real.iter().flatten()).all(|v| v.is_finite()), "every point of the grid in the capture");
        (bed, corrections, checks)
    }

    /// The capture of a real bed: the mesh rebuilt from its heights is the one the firmware
    /// reported (the corrections of the points and of the `G30`s, to the 4 decimals of the report),
    /// the probe point is not corrected, and every `G30` is where the mesh says the bed is, within
    /// [CAPTURE_TOLERANCE_MM] (`--nocapture` prints how far)
    #[test]
    fn a_measured_bed_from_the_debug_report() {
        let (bed, corrections, checks) = parse::<3, 3>(CAPTURE);
        let m = bed.mesh(0.0);
        let [pi, pj] = bed.probe_point;
        assert!(m.correction_at(pi, pj).is_zero(), "the probe point is never corrected");
        let report = 2e-4;
        for (i, j, c) in corrections {
            assert!(close(m.correction_at(i, j), c, report), "the correction at the point {i} {j}: {c} reported, {} here", m.correction_at(i, j).to_f64());
        }
        std::println!("      X        Y     real     mesh   missed");
        for c in checks.iter() {
            // What the mesh says the probe would measure there (`real`), and what it applies
            let (predicted, correction) = (m.height(r(c.x), r(c.y)).to_f64(), m.correction(r(c.x), r(c.y), r(0.0)).to_f64());
            std::println!("{:>7.2}  {:>7.2}  {:>+7.4}  {:>+7.4}  {:>+7.4}", c.x, c.y, c.real, predicted, c.real - predicted);
            if let Some(reported) = c.correction {
                assert!((reported - correction).abs() <= report, "G30 X{} Y{}: correction {reported} reported, {correction} here", c.x, c.y);
            }
            if let Some(corrected) = c.corrected {
                assert!((corrected - (c.real - correction)).abs() <= 2.0 * report, "G30 X{} Y{}: corrected = real - correction", c.x, c.y);
            }
            assert!(
                (c.real - predicted).abs() <= CAPTURE_TOLERANCE_MM,
                "G30 X{} Y{}: the bed at {} but the mesh says {predicted}",
                c.x,
                c.y,
                c.real
            );
        }
    }

    //#endregion

    //#region The precision of the backend

    /// The bed leveling in f64, the reference of [the_mesh_is_as_exact_as_f64_on_every_backend]:
    /// the arithmetic of [BedMesh] over the same grid and heights (as stored: the input rounded
    /// alike), in f64
    struct Reference {
        x: std::vec::Vec<f64>,
        y: std::vec::Vec<f64>,
        /// Rows (Y) of heights (X)
        h: std::vec::Vec<std::vec::Vec<f64>>,
        reference: f64,
        fade: f64,
    }

    impl Reference {
        fn of<const NX: usize, const NY: usize>(m: &BedMesh<NX, NY>) -> Self {
            let [ri, rj] = m.reference();
            Self {
                x: m.lines_x.iter().map(|v| v.to_f64()).collect(),
                y: m.lines_y.iter().map(|v| v.to_f64()).collect(),
                h: (0..NY).map(|j| (0..NX).map(|i| m.height_at(i, j).to_f64()).collect()).collect(),
                reference: m.height_at(ri, rj).to_f64(),
                fade: m.fade_height().to_f64(),
            }
        }

        fn cell(v: f64, lines: &[f64]) -> (usize, f64) {
            let i = lines.iter().skip(1).take(lines.len() - 2).take_while(|l| **l <= v).count();
            (i, (v - lines[i]) / (lines[i + 1] - lines[i]))
        }

        fn height(&self, x: f64, y: f64) -> f64 {
            let ((i, tx), (j, ty)) = (Self::cell(x, &self.x), Self::cell(y, &self.y));
            let along = |j: usize| self.h[j][i] + (self.h[j][i + 1] - self.h[j][i]) * tx;
            along(j) + (along(j + 1) - along(j)) * ty
        }

        /// [Mesh::splits] in f64
        fn splits(&self, from: [f64; 2], to: [f64; 2], z: [f64; 2]) -> std::vec::Vec<f64> {
            let share = self.fade(z[0].min(z[1]));
            if share <= 0.0 {
                return std::vec::Vec::new();
            }
            let tolerance = SPLIT_TOLERANCE_MM as f64 / share;
            let d = [to[0] - from[0], to[1] - from[1]];
            let mut crossings = std::vec![0.0];
            for (axis, lines) in [(0usize, &self.x), (1usize, &self.y)] {
                if d[axis].abs() > 1e-7 {
                    crossings.extend(lines.iter().map(|l| (l - from[axis]) / d[axis]).filter(|tk| *tk > 0.0 && *tk < 1.0));
                }
            }
            crossings.push(1.0);
            crossings.sort_by(|a, b| a.total_cmp(b));
            let at = |tk: f64| self.height(from[0] + d[0] * tk, from[1] + d[1] * tk);
            let mut t = std::vec::Vec::new();
            for w in crossings.windows(2) {
                let (ts, te) = (w[0], w[1]);
                t.push(ts);
                let bulge = (at((ts + te) * 0.5) - (at(ts) + at(te)) * 0.5).abs();
                let n = (1..=CELL_PIECES).find(|n| bulge <= tolerance * (n * n) as f64).unwrap_or(CELL_PIECES);
                t.extend((1..n).map(|k| ts + (te - ts) * k as f64 / n as f64));
            }
            t.push(1.0);
            if t.len() < 3 {
                return std::vec::Vec::new();
            }
            // The exact peak of the deviation of the chord: sampled densely (64 points a piece)
            let fits = |s: usize, e: usize| -> bool {
                let (ts, te) = (t[s], t[e]);
                let span = te - ts;
                if span <= 0.0 {
                    return true;
                }
                let (hs, he) = (at(ts), at(te));
                (s..e).all(|k| {
                    (0..=64).all(|q| {
                        let tk = t[k] + (t[k + 1] - t[k]) * q as f64 / 64.0;
                        (at(tk) - (hs + (he - hs) * (tk - ts) / span)).abs() <= tolerance * (1.0 + 1e-9)
                    })
                })
            };
            let (last, mut s, mut out) = (t.len() - 1, 0, std::vec::Vec::new());
            while s < last {
                let mut e = s + 1;
                while e < last && fits(s, e + 1) {
                    e += 1;
                }
                if e < last {
                    out.push(t[e]);
                }
                s = e;
            }
            out
        }

        /// The share of the correction at the logical `z`
        fn fade(&self, z: f64) -> f64 {
            match (self.fade > 0.0, z) {
                (false, _) => 1.0,
                (true, z) if z <= 0.0 => 1.0,
                (true, z) if z >= self.fade => 0.0,
                (true, z) => 1.0 - z / self.fade,
            }
        }

        /// The Z of the motors of the logical `z` at `x`, `y`
        fn level(&self, x: f64, y: f64, z: f64) -> f64 {
            z + (self.height(x, y) - self.reference) * self.fade(z)
        }
    }

    /// The bed of the user's P3Steel (`M420 V`, 2026-12-19, the third G29): the corrections at the
    /// points of the grid X 32/110/188, Y 22/110/198, bilinear (extrapolated) between them, above
    /// the plane of the homing by what its G29 read at the probe point (110, 110)
    fn p3steel_bed(x: f64, y: f64) -> f64 {
        let reference = Reference {
            x: std::vec![32.0, 110.0, 188.0],
            y: std::vec![22.0, 110.0, 198.0],
            h: std::vec![std::vec![0.1025, 0.1325, 0.19], std::vec![-0.1025, 0.0, 0.11], std::vec![0.02, 0.1025, 0.23]],
            reference: 0.0,
            fade: 0.0,
        };
        reference.height(x, y) + 0.0375
    }

    /// The bed leveling is as exact on the backend of the build (f32 on the boards without an
    /// FPU and the SKR's Qfplib, i64, f64) as in f64, over the user's measured bed (any grid size:
    /// the bed is sampled at its points): over the whole travel of the P3Steel, the probed area and
    /// beyond (extrapolated), with the fade:
    /// * the Z of the motors (`level`) within [PRECISION_MM] of f64, and the logical Z back from it
    ///   (`unlevel`, the reports and every move after a stop) within it too;
    /// * the motors in steps (400 steps/mm, as the `Count` of `M114`): the same step;
    /// * the moves split (`splits`) as in f64: the same pieces.
    ///
    /// A step is 2.5 µm: [PRECISION_MM] is 1/250 of it
    #[test]
    fn the_mesh_is_as_exact_as_f64_on_every_backend() {
        const PRECISION_MM: f64 = 1e-5;
        const STEPS_PER_MM: f64 = 400.0;
        let grid = even_grid::<POINTS_X, POINTS_Y>([32.0, 188.0], [22.0, 198.0], [POINTS_X / 2, POINTS_Y / 2]);
        let mut m: Mesh = measure(&grid, p3steel_bed);
        m.set_fade_height(Some(r(10.0)));
        let f = Reference::of(&m);
        let (mut worst_level, mut worst_back) = (0.0f64, 0.0f64);
        // The travel of the P3Steel (the nozzle within X -18..220, Y -21..220), Z from below the
        // bed up to past the fade height
        let (xs, ys) = ((0..=184).map(|k| -18.0 + 1.3 * k as f64), (0..=142).map(|k| -21.0 + 1.7 * k as f64));
        let ys: std::vec::Vec<f64> = ys.collect();
        for x in xs {
            for &y in ys.iter() {
                for z in [-0.3, 0.0, 0.2, 3.3, 9.99, 10.0, 15.0] {
                    let (level, expected) = (m.level(r(x), r(y), r(z)), f.level(x, y, z));
                    worst_level = worst_level.max((level.to_f64() - expected).abs());
                    let back = m.unlevel(r(x), r(y), level).to_f64();
                    worst_back = worst_back.max((back - z).abs());
                    // The Count of M114: the step nearest to the Z of the motors (but at a tie)
                    let ideal = expected * STEPS_PER_MM;
                    if (ideal - ideal.floor() - 0.5).abs() > 1e-2 {
                        let count = (level * r(STEPS_PER_MM)).round().to_i32();
                        assert_eq!(count, Some(ideal.round() as i32), "the step of Z{z} at X{x} Y{y}: {ideal} steps");
                    }
                }
            }
        }
        std::println!("level: {worst_level:e} mm off f64, unlevel(level): {worst_back:e} mm");
        assert!(worst_level <= PRECISION_MM, "level: {worst_level} mm off f64");
        assert!(worst_back <= PRECISION_MM, "unlevel(level(z)) is {worst_back} mm off z");
        // The paper test of the user (Printhor Studio, the step 7 of the Verify leveling): the
        // motors at Z0 at the four corners, in steps. The board reported 33, 73, 78, -7 (2026-12-19):
        // the motors are within a step of the ideal position (the step engine), -6.48 at the last one
        if POINTS_X == 3 && POINTS_Y == 3 {
            let counts = [[30.0, 30.0], [189.0, 30.0], [189.0, 172.0], [32.0, 172.0]]
                .map(|[x, y]| (m.level(r(x), r(y), r(0.0)) * r(STEPS_PER_MM)).round().to_i32());
            assert_eq!(counts, [Some(33), Some(73), Some(78), Some(-6)]);
        }
        // The moves split where f64 splits them (the same decisions, at the same places), at the
        // first layer, up the fade and past it: corner to corner, along the edges and the lines of
        // the grid, the diagonals and moves across the cells. The motors follow the mesh (faded, in
        // f64) within the tolerance all along each piece
        let ends = [[-18.0, -21.0], [220.0, -21.0], [220.0, 220.0], [-18.0, 220.0], [30.0, 30.0], [189.0, 172.0], [110.0, 110.0], [32.0, 198.0], [71.3, 150.9], [160.2, 41.7]];
        let mut pieces = 0;
        for z in [[0.0, 0.0], [0.2, 0.2], [4.0, 4.2], [10.0, 10.0]] {
            for from in ends {
                for to in ends {
                    let splits: std::vec::Vec<f64> = m.splits([r(from[0]), r(from[1])], [r(to[0]), r(to[1])], [r(z[0]), r(z[1])]).iter().map(|v| v.to_f64()).collect();
                    let expected = f.splits(from, to, z);
                    assert!(
                        splits.len() == expected.len() && splits.iter().zip(expected.iter()).all(|(a, b)| (a - b).abs() <= 1e-6),
                        "{from:?} → {to:?} at Z{z:?}: split at {splits:?}, at {expected:?} in f64"
                    );
                    pieces += splits.len() + 1;
                    let at = |tk: f64| [from[0] + (to[0] - from[0]) * tk, from[1] + (to[1] - from[1]) * tk, z[0] + (z[1] - z[0]) * tk];
                    let motors = |tk: f64| m.level(r(at(tk)[0]), r(at(tk)[1]), r(at(tk)[2])).to_f64();
                    let mut t = std::vec![0.0];
                    t.extend(splits.iter().copied());
                    t.push(1.0);
                    for w in t.windows(2) {
                        let (ts, te, zs, ze) = (w[0], w[1], motors(w[0]), motors(w[1]));
                        for q in 1..32 {
                            let tk = ts + (te - ts) * q as f64 / 32.0;
                            let off = (zs + (ze - zs) * (tk - ts) / (te - ts) - f.level(at(tk)[0], at(tk)[1], at(tk)[2])).abs();
                            assert!(
                                off <= SPLIT_TOLERANCE_MM as f64 + PRECISION_MM,
                                "{from:?} → {to:?} at Z{z:?}: the piece {ts}..{te} is {off} mm off the mesh at {tk}"
                            );
                        }
                    }
                    if z[0] >= 10.0 {
                        assert!(splits.is_empty(), "{from:?} → {to:?}: no correction at the fade height, no split");
                    }
                }
            }
        }
        assert!(pieces > 4 * ends.len() * ends.len(), "some moves were split: {pieces} pieces");
    }

    /// A move across a cell, corner to corner, follows the mesh within [SPLIT_TOLERANCE_MM]: the
    /// bilinear cell is not a plane along its diagonal (it bulges by a quarter of its twist, `h00 +
    /// h11 - h10 - h01`, at its middle), as along a line of the grid. On the cell X32..110 Y22..110
    /// of the user's P3Steel (twist 0.0725 mm) the diagonal left the mesh by 0.018 mm (a move was
    /// split only at the lines of the grid, as Marlin's bilinear leveling does). The fade lowers the
    /// bend: half the correction at half the fade height, none above it
    #[test]
    fn a_move_across_a_twisted_cell_follows_the_mesh() {
        if POINTS_X != 3 || POINTS_Y != 3 {
            return;
        }
        let grid = even_grid::<POINTS_X, POINTS_Y>([32.0, 188.0], [22.0, 198.0], [1, 1]);
        let mut m: Mesh = measure(&grid, p3steel_bed);
        m.set_fade_height(Some(r(10.0)));
        for (z, splits) in [(0.0, 1), (5.0, 0), (10.0, 0)] {
            for (from, to) in [([32.0, 22.0], [110.0, 110.0]), ([110.0, 22.0], [32.0, 110.0]), ([40.0, 30.0], [100.0, 100.0])] {
                let mut t: std::vec::Vec<f64> = std::vec![0.0];
                t.extend(m.splits([r(from[0]), r(from[1])], [r(to[0]), r(to[1])], [r(z), r(z)]).iter().map(|v| v.to_f64()));
                t.push(1.0);
                assert_eq!(t.len(), splits + 2, "{from:?} → {to:?} at Z{z}: split at {t:?}");
                let at = |tk: f64| [from[0] + (to[0] - from[0]) * tk, from[1] + (to[1] - from[1]) * tk];
                let motors = |tk: f64| m.level(r(at(tk)[0]), r(at(tk)[1]), r(z)).to_f64();
                for w in t.windows(2) {
                    let (ts, te) = (w[0], w[1]);
                    for k in 1..64 {
                        let tk = ts + (te - ts) * k as f64 / 64.0;
                        let chord = motors(ts) + (motors(te) - motors(ts)) * (tk - ts) / (te - ts);
                        let off = (chord - motors(tk)).abs();
                        assert!(off <= SPLIT_TOLERANCE_MM as f64 + 1e-5, "{from:?} → {to:?} at Z{z}: {off} mm off the mesh at {tk}");
                    }
                }
            }
        }
    }

    //#endregion
}
