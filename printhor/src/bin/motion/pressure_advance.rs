//! Pressure advance (Marlin's linear advance, Klipper's pressure advance). Feature
//! `with-pressure-advance`, set with `M900 K<seconds>` or `M572 S<seconds>` (0.5 s by default,
//! `DEFAULT_PRESSURE_ADVANCE_K`; `0` disables it).
//!
//! The melt pressure in the nozzle lags the extruder motor: the flow follows the filament feed
//! with a delay, so the extrusion falls short when the head accelerates and is in excess when it
//! brakes (bulging corners, blobs and gaps at the ends of the lines). Pressure advance feeds the
//! filament ahead of its nominal position by `K` times its nominal speed:
//!
//! `e_motor(t) = e(t) + K · ė(t)`
//!
//! `e` is the filament (mm) the motor feeds: the `E` words after the flow (`M221`) and, when they
//! are volumes (`M200`), after their conversion to filament. So `K` is a time (s): the lead is `K`
//! seconds of the filament feed, `K · ė` mm of filament (0.0825 mm with `K` 0.05 s at 1.65 mm/s of
//! filament, a 0.45 × 0.2 mm line at 50 mm/s; `motion/extrusion_tests.rs`). The same unit as
//! Klipper's `pressure_advance`, RepRapFirmware's `M572 S` and Marlin's linear advance 1.5 with `E`
//! in filament lengths (Marlin applies it to the `E` words, before `M221` and `M200`). The `K` of
//! the linear advance 1.0 (tens, Prusa's `M900 K30`) is not a time: out of range, refused.
//!
//! As Marlin and Klipper, only the extrusions are advanced: the extruder moving forward along the
//! bed (with X or Y). Neither the retractions nor the recovers are, nor the wipes (retracting while
//! moving), the extruder-only moves or the firmware retraction (`G10`/`G11`, with its Z lift or
//! without): their extruder moves as without pressure advance. Advanced, their lead would be `K`
//! times the whole speed of the filament (`u_e = 1`, tens of times that of an extrusion): the motor
//! went past the end of the move and came back, 0.4 mm on a 0.8 mm recover at 35 mm/s with a
//! direct drive `K` of 0.05 s (~1 mm³ pushed out of the nozzle it refills, a blob at every seam;
//! `motion/extrusion_tests.rs`).
//!
//! # The extruder motor limits
//!
//! The motor of an advanced move runs at `u_e·(v + K·a)` and accelerates at `u_e·(a + K·ȧ)`. The
//! planner plans it within the limits of the motor (see [motor_constraints]): its speed (`M203 E`,
//! the max feed rate and the step rate of the board) and its acceleration (`M201 E`). The
//! extrusions (`u_e` of a few hundredths) are seldom limited by them.
//!
//! # Within a segment
//!
//! A segment of path length `D` moves the extruder `u_e·D` (`u_e` is the E component of its unit
//! vector, mm of filament per mm of path: the flow and the volumetric conversion included) along
//! its motion profile `s(t)` (`v = ṡ`, `a = v̇`). In
//! extruder steps (`spm` steps per space unit) the lead is `κ·v(t)`, `κ = K·u_e·spm`, and its rate
//! `κ·a(t)`: continuous, as the acceleration of the S-curve profiles is (no motor velocity jumps,
//! unlike with trapezoidal profiles).
//!
//! # Junctions
//!
//! The lead is continuous across a junction when both segments extrude at the same ratio (same
//! `u_e`: the path speed is continuous). When they do not (an extrusion that starts after a travel
//! or a retraction, an extrusion followed by a travel, a change of line width...), the mismatch `Δ`
//! (the lead carried from the previous segment minus the lead `κ·v₀` at the start of this one) is
//! built (or released) from the start of the segment, in time, as fast as the extruder motor
//! allows: within its `M203 E` speed and its `M201 E` acceleration (see `LeadBuild`). What is left
//! of it, `m(t)`, goes from `Δ` to zero, and the target of the motor, relative to where it is when
//! the segment starts, is
//!
//! `p(t) = u_e·spm·s + κ·(v − v₀) − (Δ − m)`
//!
//! continuous, and its speed too. A segment that ends before leaves the rest to the next one, and
//! the speed of the build goes on there. That matters for the slivers of some slicers, lines of a
//! few µm whose `E` is mostly rounding: their ratio has little to do with the one of their
//! neighbours. Built within the segment (as it was), a line of 1 µm moved the motor 64 steps in
//! 0.08 ms and back again in the next one: the motor skipped, and the extruder rattled.
//!
//! The moves that are not advanced (`κ = 0`) release the lead of the extrusion before them. A
//! travel in time, from its start, as fast as the extruder motor allows (its `M203 E` speed and
//! `M201 E` acceleration, not faster than in `T_b`), with a continuous speed and acceleration (see
//! `LeadRelease`): released in `T_b`, the motor reached ~430 mm/s and ~170000 mm/s² after an
//! extrusion at 100 mm/s with K 0.5, and ~23000 mm/s² with a direct drive's K 0.05. A travel too
//! short for it releases what the motor can within it, and carries the rest to the next segment.
//! The other moves of the extruder (a retraction, a wipe, an extruder-only move) along their whole
//! path (`d_b = D`): they deposit nothing, and at their lower speeds the release in `T_b` jerked the
//! motor (~27000 mm/s² where a wipe at its rest speed followed an extrusion at K 0.5, against an
//! extruder of 3000 mm/s²; spread, it stays within it to a step of quantization:
//! `motion/extrusion_tests.rs`).
//!
//! # Exactness
//!
//! At the end of every window the motor is at the step closest to its target (the half-step rule
//! of [super::MicroSegmentInterpolator]). What the motor is ahead of the nominal extruder position
//! (the lead plus the rounding residue, within ±½ step) is carried from segment to segment, so no
//! step is ever lost nor added. The steps of a window are exact (the step executor never drops
//! them); the direction of the extruder is decided per window: it retracts while braking when
//! `κ·|a| > u_e·spm·v`, the pressure relief.
//!
//! When the motion stops (the queue runs empty, a dwell, a homing) the lead is released by an
//! extruder-only window ([PressureAdvance::release]): the motor is then at the nominal position, to
//! the closest step.
//!
//! The extruder is moved by the [super::MicroSegmentInterpolator], as before, in the segments that
//! do not carry a lead: neither advanced nor following an advanced one. Then the motion is exactly
//! the one without pressure advance (also with `K = 0`): the stepper task carries the rounding
//! residue of those segments in [PressureAdvance] too (see [PressureAdvance::set_lead_steps]).
//!
//! The positions are not affected: the extruder position is tracked as a displacement from zero
//! per segment (see `MotionPlanner::schedule_displacement`), and the lead lives only here.
use crate::hwa;
use hwa::CoordSel;
use hwa::controllers::MultiTimer;
use hwa::math;
use math::{Real, TVector};

use super::Constraints;
use super::micro_segment_interpolation::{RampWindowCache, SignedChannel};

/// The pressure advance state of the extruder, carried across the segments by the stepper task
pub struct PressureAdvance {
    /// Motor position minus nominal position of the extruder (steps) where the last segment
    /// ended: the lead plus the rounding residue (within ±½ step)
    lead_steps: Real,
    /// The speed (space units of filament/s) of the lead mismatch being built where the last segment
    /// ended (see [LeadBuild])
    build_speed: Real,
}

impl PressureAdvance {
    pub const fn new() -> Self {
        Self {
            lead_steps: math::ZERO,
            build_speed: math::ZERO,
        }
    }

    /// Motor position minus nominal position of the extruder (steps)
    #[inline]
    pub fn lead_steps(&self) -> Real {
        self.lead_steps
    }

    /// Sets what the motor is ahead of its nominal position (steps) after a segment whose extruder
    /// the [super::MicroSegmentInterpolator] moved: its rounding residue, within ±½ step
    #[inline]
    pub fn set_lead_steps(&mut self, steps: Real) {
        self.lead_steps = steps;
        self.build_speed = math::ZERO;
    }

    /// Whether the motor is ahead of (or behind) its nominal position by a step or more: more
    /// than the rounding residue of its position
    #[inline]
    pub fn is_leading(&self) -> bool {
        self.lead_steps.abs() > math::HALF
    }

    /// Whether a segment is advanced with `k`: positive, and the segment extrudes, the extruder
    /// moving forward along the bed (some axis but Z moves too: as Klipper). Not the retractions,
    /// the recovers, the wipes, the extruder-only moves, nor the extruder along with Z alone (the
    /// firmware retraction with its lift): see the module documentation
    pub fn is_advanced(k: Real, unit_vector_dir: &TVector<Real>) -> bool {
        k.is_defined_positive()
            && unit_vector_dir
                .get_coord(CoordSel::E)
                .is_some_and(|u| u.is_defined_positive())
            && unit_vector_dir
                .not_negligible_coords()
                .intersects(CoordSel::motion_relevant_axis().difference(CoordSel::Z))
    }

    /// The extruder generator of a segment about to be executed, when it is advanced (see
    /// [Self::is_advanced]) or the motor carries a lead from the previous one. `None` otherwise:
    /// the extruder is moved by the [super::MicroSegmentInterpolator], as without pressure
    /// advance, starting from the rounding residue kept (see [Self::set_lead_steps]).
    ///
    /// * `unit_vector_dir`, `displacement_su`: the segment (as executed: after the deviation fix).
    /// * `steps_per_su`: extruder steps per space unit.
    /// * `v0`, `a0`: speed and acceleration of the motion profile at its start.
    /// * `duration_s`: the duration of its motion profile.
    /// * `tick_us`: the period of the step executor tick.
    /// * `timing`: how the lead mismatch is built or released (see [LeadTiming] and the module
    ///   documentation).
    #[allow(clippy::too_many_arguments)]
    #[cfg_attr(feature = "motion-in-ram", inline(never))]
    pub fn begin(
        &mut self,
        k: Real,
        unit_vector_dir: &TVector<Real>,
        displacement_su: Real,
        steps_per_su: Real,
        v0: Real,
        a0: Real,
        duration_s: Real,
        tick_us: u32,
        timing: &LeadTiming,
    ) -> Option<ExtruderAdvance> {
        let advanced = Self::is_advanced(k, unit_vector_dir);
        if !(advanced || self.is_leading())
            || !displacement_su.is_defined_positive()
            || !steps_per_su.is_defined_positive()
        {
            return None;
        }
        let nominal = unit_vector_dir.get_coord(CoordSel::E).unwrap_or(math::ZERO) * steps_per_su;
        let kappa = match advanced {
            true => k * nominal,
            false => math::ZERO,
        };
        // The lead mismatch: built in time within the motor (see [LeadBuild]), or released along
        // the whole segment by the moves of the extruder that are not advanced (see the module
        // documentation), unless the segment is so short that the motor would exceed its speed
        let mismatch = self.lead_steps - kappa * v0;
        // A travel (no extruder move of its own) releases the lead in time, within the motor
        let travel = !advanced && nominal.is_negligible();
        let spread = !advanced
            && !travel
            && timing
                .e_speed
                .is_none_or(|v| mismatch.abs() <= v * steps_per_su * duration_s);
        let ratio = match spread {
            true => nominal - mismatch / displacement_su,
            false => nominal,
        };
        let build = match travel || spread {
            true => LeadBuild::NONE,
            false => LeadBuild::new(mismatch / steps_per_su, self.build_speed, steps_per_su, timing),
        };
        let release = match travel && !mismatch.is_negligible() {
            true => LeadRelease::new(mismatch, mismatch.abs() / steps_per_su, duration_s, tick_us, timing),
            false => None,
        };
        let tick_s = Real::from_lit(tick_us.max(1) as i64, 0) * Real::from_f32(1.0e-6);
        let mut channel = SignedChannel::new(0, nominal.is_positive());
        channel.rate = (ratio * v0 + kappa * a0 + build.speed * steps_per_su) * tick_s;
        Some(ExtruderAdvance {
            release,
            ratio,
            kappa,
            offset: match travel || spread {
                true => -kappa * v0,
                false => -self.lead_steps,
            },
            build,
            steps_per_su,
            nominal,
            lead_start: self.lead_steps,
            tick_s,
            s: math::ZERO,
            channel,
            ramps: RampWindowCache::new(tick_us),
            #[cfg(any(test, feature = "assert-motion"))]
            count: 0,
        })
    }

    /// Updates the lead with what the extruder did in the segment (all its windows, or those
    /// executed before an abort)
    pub fn end(&mut self, advance: &ExtruderAdvance) {
        // Motor minus nominal position, both relative to where the motor was at the start
        self.lead_steps = Real::from_lit(advance.channel.motor as i64, 0) + advance.lead_start
            - advance.nominal * advance.s;
        self.build_speed = advance.build.speed;
    }

    /// Releases the lead (the motion stops): an extruder-only window of `width_us` that moves the
    /// motor to the step closest to its nominal position. Returns the window and its direction
    /// (`true`: forward), or `None` when there is no lead (only a rounding residue).
    pub fn release(&mut self, width_us: u32, tick_us: u32) -> Option<(MultiTimer, bool)> {
        if !self.is_leading() {
            return None;
        }
        let steps = (self.lead_steps + math::HALF).floor();
        let n = steps.to_i32()?;
        self.lead_steps -= steps;
        self.build_speed = math::ZERO;
        let count = n.unsigned_abs();
        let width_us = width_us.max(1);
        let mut multi_timer = MultiTimer::new();
        multi_timer.set_displace_width(width_us);
        multi_timer.set_channel_uniform(CoordSel::E, Some(width_us / count), tick_us);
        multi_timer.set_count(CoordSel::E, count);
        Some((multi_timer, n < 0))
    }
}

impl Default for PressureAdvance {
    fn default() -> Self {
        Self::new()
    }
}

/// The constraints of a move (path units) such that, when it is advanced with `k` (see
/// [PressureAdvance::is_advanced]), its extruder motor stays within its own limits. The motor runs
/// at `|u_e|·(v + K·a)` and accelerates at `|u_e|·(a + K·ȧ)`, so that, with `V`, `A`, `J` the
/// speed, acceleration and jerk limits of the move:
///
/// * `A + K·J ≤ Â`, `Â = e_accel / |u_e|` (`M201 E`). When it does not hold, the acceleration and
///   the jerk share `Â`: a move of length `d` from rest to rest at the jerk `J'` reaches `J'·τ`,
///   `τ = ∛(d / 2J')`, so the split that keeps the most jerk (the time of the short moves depends
///   on it) is `A' = Â·τ/(τ + K)`, `J' = Â/(τ + K)`, with `τ` taken at
///   `J' = Â/K` (within a few percent). Neither of them above `A` nor `J`.
/// * `V + K·A ≤ e_speed / |u_e|` (the lowest of `M203 E` and the max feed rate), and the steps of
///   all the motors together within `max_step_rate` (the extruder takes `K·A` more steps per
///   second at most). The speed is lowered first, down to half the limit; then the acceleration.
///
/// The bounds are those of the peaks (`v` and `a` do not peak together in an S-curve, and the
/// motor reverses at `K·|a| − v` while braking). Unchanged when the move is not advanced (the
/// retractions and the other moves that do not extrude), or when it is already within them: the
/// extrusions seldom reach them (`u_e` of a few hundredths).
#[allow(clippy::too_many_arguments)]
pub fn motor_constraints(
    k: Real,
    unit_vector_dir: &TVector<Real>,
    displacement_su: Real,
    constraints: Constraints,
    e_speed: Option<Real>,
    e_accel: Option<Real>,
    steps_per_su: &TVector<Real>,
    max_step_rate: u32,
) -> Constraints {
    if !PressureAdvance::is_advanced(k, unit_vector_dir) {
        return constraints;
    }
    let u_e = unit_vector_dir.get_coord(CoordSel::E).unwrap_or(math::ZERO).abs();
    let Constraints {
        mut v_max,
        mut a_max,
        mut j_max,
    } = constraints;
    // The motor acceleration
    let a_hat = e_accel.filter(|a| a.is_defined_positive()).map(|a| a / u_e);
    if let Some(a_hat) = a_hat
        && a_max + k * j_max > a_hat
    {
        let tau = (displacement_su.max(math::ZERO) * k * math::HALF / a_hat).cbrt();
        let a_split = a_hat * tau / (tau + k);
        a_max = a_max.min(a_split.max(a_hat - k * j_max));
        j_max = j_max.min((a_hat - a_max) / k);
    }
    // The motor speed: `v + c·a ≤ w`
    let mut within = |w: Real, c: Real| {
        if w.is_defined_positive() && c.is_defined_positive() && v_max + c * a_max > w {
            let half = w * math::HALF;
            match w - c * a_max >= half {
                true => v_max = w - c * a_max,
                false => {
                    a_max = half / c;
                    v_max = v_max.min(half);
                }
            }
        }
    };
    if let Some(e_speed) = e_speed.filter(|v| v.is_defined_positive()) {
        within(e_speed / u_e, k);
    }
    // The step rate of all the motors: `S·v + s_e·|u_e|·K·a ≤ R`
    let steps = (unit_vector_dir.abs() * *steps_per_su).sum();
    let e_steps = steps_per_su.get_coord(CoordSel::E).unwrap_or(math::ZERO) * u_e;
    if max_step_rate > 0 && steps.is_defined_positive() {
        within(Real::from_lit(max_step_rate as i64, 0) / steps, k * e_steps / steps);
    }
    Constraints { v_max, a_max, j_max }
}

/// How the lead mismatch of a segment is built or released (see [PressureAdvance::begin])
#[derive(Clone, Copy)]
pub struct LeadTiming {
    /// The shortest time (s) a travel releases the lead in, and the one the mismatch is built in
    /// without an acceleration limit
    pub build_s: Real,
    /// The speed and acceleration limits of the extruder motor (space units/s and /s², `None`:
    /// unlimited): the lead is built and released within them
    pub e_speed: Option<Real>,
    pub e_accel: Option<Real>,
}

/// The lead mismatch at the start of an advanced segment, built (or released) in time: the fastest
/// motion to zero within the speed and the acceleration of the extruder motor, window by window. Its
/// speed is kept from segment to segment (`PressureAdvance::build_speed`), so that a chain of short
/// segments builds it as a long one. In space units of filament: in steps, the products exceed the
/// range of the fixed point backends
struct LeadBuild {
    /// What the motor is still ahead of its target (behind it when negative)
    left: Real,
    /// The speed of the motor due to the build: the derivative of `left`
    speed: Real,
    /// The limits of the motor
    max_speed: Option<Real>,
    accel: Real,
    /// One step of the motor: a mismatch below it is dropped at once
    step: Real,
}

impl LeadBuild {
    const NONE: Self = Self {
        left: math::ZERO,
        speed: math::ZERO,
        max_speed: None,
        accel: math::ZERO,
        step: math::ZERO,
    };

    fn new(left: Real, speed: Real, steps_per_su: Real, timing: &LeadTiming) -> Self {
        let accel = match timing.e_accel.filter(|a| a.is_defined_positive()) {
            Some(accel) => accel,
            // Half of the build time speeding up, the other half braking
            None => left.abs() * Real::from_lit(4, 0) / (timing.build_s * timing.build_s),
        };
        Self {
            left,
            speed,
            max_speed: timing.e_speed.filter(|v| v.is_defined_positive()),
            accel,
            step: steps_per_su.recip(),
        }
    }

    /// Advances a window of `dt` (s)
    fn advance(&mut self, dt: Real) {
        if self.left.is_zero() && self.speed.is_zero() {
            return;
        }
        // Towards zero: positive
        let ahead = self.left > math::ZERO;
        let (left, speed) = match ahead {
            true => (self.left, -self.speed),
            false => (-self.left, self.speed),
        };
        let dv = self.accel * dt;
        let (next_left, next_speed) = if (left <= self.step && speed * speed <= Real::from_lit(4, 0) * self.accel * self.step)
            || (left <= dv * dt * math::HALF && speed.abs() <= dv)
        {
            // Less than a step (or than what the motor does in the window): done
            (math::ZERO, math::ZERO)
        } else {
            // The speed at the end of the window from which the motor can still brake along what is
            // left then: `w² = 2·a·(left − (speed + w)/2·dt)`
            let half_dv = dv * math::HALF;
            let square = half_dv * half_dv + math::TWO * self.accel * left - dv * speed;
            let mut next = square.max(math::ZERO).sqrt().unwrap_or(math::ZERO) - half_dv;
            if let Some(max) = self.max_speed {
                next = next.min(max);
            }
            let next = next.min(speed + dv).max(speed - dv);
            (left - (speed + next) * math::HALF * dt, next)
        };
        (self.left, self.speed) = match ahead {
            true => (next_left, -next_speed),
            false => (-next_left, next_speed),
        };
    }
}

/// The lead of an extrusion released along the travel after it: in time, as the smootherstep
/// `Δ·g(t/T)`, `g(x) = x³(10 − 15x + 6x²)`. Its speed and acceleration are continuous (zero at both
/// ends: the motor starts and ends the release smoothly) and peak at `15/8·Δ/T` and `10/√3·Δ/T²`.
/// `T` is the shortest that keeps them within the extruder motor, and not shorter than the build
/// time. A travel too short for it releases what the motor can within the travel (the rest is
/// carried to the next segment). Released in the build time, the motor reached ~430 mm/s and
/// ~170000 mm/s² after an extrusion at 100 mm/s with `K` 0.5 (`motion/extrusion_tests.rs`)
struct LeadRelease {
    /// The lead released (steps): all of it, or what the motor releases within the travel
    total: Real,
    /// `1/T` (µs⁻¹)
    inv_period_us: Real,
    /// `Δ · tick/T`: the release rate (steps per tick) per unit of the slope of `g`
    rate_scale: Real,
    /// Time since the start of the travel (µs)
    t_us: u32,
}

impl LeadRelease {
    /// The peak speed of the smootherstep, per unit of `Δ/T`: `g'(½)`
    const PEAK_SPEED: (i64, u32) = (1875, 3);
    /// The peak acceleration of the smootherstep, per unit of `Δ/T²`: `g''((3 − √3)/6) = 10/√3`
    const PEAK_ACCEL: (i64, u32) = (5_773_503, 6);

    /// The release of `lead` steps (`lead_su`, its length in space units) along a travel of
    /// `duration_s`. `None`: nothing to release (a travel of no duration)
    fn new(lead: Real, lead_su: Real, duration_s: Real, tick_us: u32, timing: &LeadTiming) -> Option<Self> {
        let peak_speed = Real::from_lit(Self::PEAK_SPEED.0, Self::PEAK_SPEED.1);
        let peak_accel = Real::from_lit(Self::PEAK_ACCEL.0, Self::PEAK_ACCEL.1);
        let speed = timing.e_speed.filter(|v| v.is_defined_positive());
        let accel = timing.e_accel.filter(|a| a.is_defined_positive());
        // The shortest period within the motor
        let mut period_s = timing.build_s;
        if let Some(a) = accel {
            period_s = period_s.max((lead_su * peak_accel / a).sqrt().unwrap_or(math::ZERO));
        }
        if let Some(v) = speed {
            period_s = period_s.max(lead_su * peak_speed / v);
        }
        // A shorter travel: what the motor releases within it
        let (total, period_s) = match duration_s < period_s {
            false => (lead, period_s),
            true => {
                let mut fraction = math::ONE;
                if let Some(a) = accel {
                    fraction = fraction.min(a * duration_s * duration_s / (peak_accel * lead_su));
                }
                if let Some(v) = speed {
                    fraction = fraction.min(v * duration_s / (peak_speed * lead_su));
                }
                (lead * fraction, duration_s)
            }
        };
        let period_us = period_s * Real::from_lit(1_000_000, 0);
        if !period_us.is_defined_positive() {
            return None;
        }
        Some(Self {
            total,
            inv_period_us: period_us.recip(),
            rate_scale: total * Real::from_lit(tick_us.max(1) as i64, 0) / period_us,
            t_us: 0,
        })
    }

    /// Advances a window of `width_us`: the lead released at its end (steps) and the release rate
    /// there (steps per tick)
    fn advance(&mut self, width_us: u32) -> (Real, Real) {
        self.t_us = self.t_us.saturating_add(width_us);
        let x = (Real::from_lit(self.t_us as i64, 0) * self.inv_period_us).min(math::ONE);
        let x2 = x * x;
        let g = x2 * x * (Real::from_lit(10, 0) - x * (Real::from_lit(15, 0) - Real::from_lit(6, 0) * x));
        let slope = Real::from_lit(30, 0) * x2 * (math::ONE - x) * (math::ONE - x);
        (self.total * g, self.rate_scale * slope)
    }
}

/// Generates the extruder steps of one segment with pressure advance (see the module
/// documentation), window by window, alongside the [super::MicroSegmentInterpolator] (which then
/// moves the other axes only)
pub struct ExtruderAdvance {
    /// The lead a travel releases, in time (see [LeadRelease])
    release: Option<LeadRelease>,
    /// Extruder steps per space unit along the path (the lead mismatch included when it is released
    /// along the whole segment)
    ratio: Real,
    /// The lead per unit of path speed (steps · s / space unit): `K·u_e·spm`. Zero when the
    /// segment is not advanced (a lead carried from the previous segment is being released)
    kappa: Real,
    /// The constant term of the target
    offset: Real,
    /// The lead mismatch, built in time
    build: LeadBuild,
    steps_per_su: Real,
    /// Nominal extruder steps per space unit along the path (`u_e·spm`)
    nominal: Real,
    /// Lead (steps) when the segment started
    lead_start: Real,
    /// Tick period (s)
    tick_s: Real,
    /// Path position at the end of the last window
    s: Real,
    /// The motor, relative to the segment start
    channel: SignedChannel,
    ramps: RampWindowCache,
    /// Steps of the last window
    #[cfg(any(test, feature = "assert-motion"))]
    pub count: u32,
}

impl ExtruderAdvance {
    /// Adds the extruder channel of the window ending at path position `s` with speed `v` and
    /// acceleration `a` (as the profile gives them), `width_us` wide, to `multi_timer` (the window
    /// of the other axes). Its direction is then [Self::forward].
    #[cfg_attr(feature = "motion-in-ram", inline(never))]
    pub fn advance(&mut self, multi_timer: &mut MultiTimer, s: Real, v: Real, a: Real, width_us: u32) {
        self.build.advance(Real::from_lit(width_us as i64, 6));
        let mut target = self.ratio * s + self.kappa * v + self.offset + self.build.left * self.steps_per_su;
        let mut rate = (self.ratio * v + self.kappa * a + self.build.speed * self.steps_per_su) * self.tick_s;
        if let Some(release) = self.release.as_mut() {
            let (released, released_rate) = release.advance(width_us);
            target -= released;
            rate -= released_rate;
        }
        self.ramps.set_width(width_us);
        let _n = self.channel.advance(multi_timer, CoordSel::E, target, rate, &mut self.ramps);
        #[cfg(any(test, feature = "assert-motion"))]
        {
            self.count = _n.unsigned_abs();
        }
        self.s = s;
    }

    /// The direction of the extruder (`true`: forward) in the last window that moved it
    #[inline]
    pub fn forward(&self) -> bool {
        self.channel.forward
    }
}

#[cfg(all(test, feature = "with-x-axis"))]
mod tests {
    use super::*;
    use crate::hwa::controllers::StepPlan;
    use crate::motion::{Constraints, HybridMotionProfile, MotionProfile, SegmentSampler};

    const TICK_US: u32 = 10;
    const PERIOD_US: u64 = 2500;
    /// The lead mismatch is built in two windows (as `task_stepper::PRESSURE_ADVANCE_BUILD_US`)
    const BUILD_US: u32 = 2 * PERIOD_US as u32;

    fn build_s() -> Real {
        real(BUILD_US as f64 * 1.0e-6)
    }

    /// The build time and the limits of the extruder motor of the tests
    fn timing() -> LeadTiming {
        LeadTiming {
            build_s: build_s(),
            e_speed: Some(real(E_SPEED)),
            e_accel: Some(real(E_ACCEL)),
        }
    }
    /// Extruder steps per mm
    const SPM: f32 = 400.0;

    fn real(x: f64) -> Real {
        Real::from_f32(x as f32)
    }

    /// The unit vector of a move of `xy` mm in X extruding `e` mm, and its length
    fn direction(xy: f64, e: f64) -> (TVector<Real>, Real) {
        direction_xz(xy, 0.0, e)
    }

    /// The unit vector of a move of `x` mm in X and `z` mm in Z extruding `e` mm, and its length
    fn direction_xz(x: f64, z: f64, e: f64) -> (TVector<Real>, Real) {
        let mut v = TVector::new();
        for (coord, d) in [(CoordSel::X, x), (CoordSel::Z, z), (CoordSel::E, e)] {
            if d != 0.0 {
                v.set_coord(coord, Some(real(d)));
            }
        }
        v.decompose_normal()
    }

    /// The limits of the moves of the tests
    fn limits() -> Constraints {
        Constraints {
            v_max: real(100.0),
            a_max: real(3000.0),
            j_max: real(100000.0),
        }
    }

    /// The limits of the extruder motor of the tests: 80000 steps/s at 400 steps/mm, within the
    /// tick rate (100000 ticks/s)
    const E_SPEED: f64 = 200.0;
    const E_ACCEL: f64 = 3000.0;

    fn profile(d: Real, v0: f64, v1: f64) -> HybridMotionProfile {
        profile_within(d, v0, v1, &limits())
    }

    fn profile_within(d: Real, v0: f64, v1: f64, constraints: &Constraints) -> HybridMotionProfile {
        HybridMotionProfile::compute(
            d,
            real(v0),
            real(v1),
            #[cfg(feature = "with-motion-chaining")]
            math::ZERO,
            #[cfg(feature = "with-motion-chaining")]
            math::ZERO,
            constraints,
            false,
        )
        .unwrap()
    }

    /// The profile of a move as the planner gives it: within the extruder motor when advanced
    /// (see [motor_constraints])
    fn planned_profile(k: f64, dir: &TVector<Real>, d: Real, v0: f64, v1: f64) -> HybridMotionProfile {
        let spm = TVector::new().with_coord(CoordSel::E, Some(real(SPM as f64)));
        let c = motor_constraints(real(k), dir, d, limits(), Some(real(E_SPEED)), Some(real(E_ACCEL)), &spm, 0);
        profile_within(d, v0, v1, &c)
    }

    /// What the extruder did in a segment, as the step executor would do it
    #[derive(Default)]
    struct Run {
        /// Signed steps emitted (counted by executing the windows tick by tick)
        steps: i64,
        /// Steps emitted backwards
        backwards: i64,
        /// Max |motor − (nominal + κ·(v − v₀))| at the window ends (steps, relative to the start)
        max_tracking_error: f64,
        /// Max |motor − (nominal + κ·v − lead at the start)| at the window ends once the lead
        /// mismatch is built (steps, relative to the start)
        max_built_error: f64,
        /// Signed steps of the first window
        first_window: Option<i64>,
    }

    /// Executes a segment through the generator (and the real [StepPlan], tick by tick): the
    /// stepper task loop. Returns `None` when the generator is not used
    fn run_segment(
        pa: &mut PressureAdvance,
        k: f64,
        (xy, e): (f64, f64),
        (v0, v1): (f64, f64),
    ) -> Option<Run> {
        let (dir, d) = direction(xy, e);
        run_move(pa, k, (dir, d), (v0, v1))
    }

    /// [run_segment] of any move (its unit vector and length)
    fn run_move(pa: &mut PressureAdvance, k: f64, (dir, d): (TVector<Real>, Real), (v0, v1): (f64, f64)) -> Option<Run> {
        let p = planned_profile(k, &dir, d, v0, v1);
        let lead_start = pa.lead_steps().to_f64();
        let mut advance = pa.begin(
            real(k),
            &dir,
            d,
            real(SPM as f64),
            p.eval_velocity(math::ZERO),
            p.eval_acceleration(math::ZERO),
            p.end_time(),
            TICK_US,
            &timing(),
        )?;
        let u_e = dir.get_coord(CoordSel::E).unwrap_or(math::ZERO).to_f64();
        let kappa = match PressureAdvance::is_advanced(real(k), &dir) {
            true => k * u_e * SPM as f64,
            false => 0.0,
        };
        // When the lead mismatch is built (see `PressureAdvance::begin`): at the end of the move for
        // the moves of the extruder that are not advanced
        let v_start = p.eval_velocity(math::ZERO).to_f64();
        let advanced = PressureAdvance::is_advanced(real(k), &dir);
        // An extrusion builds it in time, as fast as the motor allows: speeding up and braking, to
        // a window each
        let mismatch_mm = (lead_start - kappa * v_start).abs() / SPM as f64;
        let build_us = (2.0 * (mismatch_mm / E_ACCEL).sqrt() + mismatch_mm / E_SPEED) * 1.0e6 + 2.0 * PERIOD_US as f64;
        // A travel releases it in time instead: as fast as the extruder motor allows (the
        // smootherstep peaks at 15/8·Δ/T and 10/√3·Δ/T², see `LeadRelease`), not faster than in the
        // build time
        let travel = !PressureAdvance::is_advanced(real(k), &dir) && u_e == 0.0;
        let lead_mm = lead_start.abs() / SPM as f64;
        let release_us = (BUILD_US as f64)
            .max((10.0 / 3f64.sqrt() * lead_mm / E_ACCEL).sqrt() * 1.0e6)
            .max(15.0 / 8.0 * lead_mm / E_SPEED * 1.0e6);
        let mut t_us = 0.0f64;
        let mut sampler = SegmentSampler::new_us(&p, PERIOD_US);
        let mut run = Run::default();
        while let Some(s) = sampler.next() {
            t_us += sampler.dt_us() as f64;
            let mut mt = MultiTimer::new();
            mt.set_displace_width(sampler.dt_us() as u32);
            advance.advance(&mut mt, s, sampler.current_speed(), sampler.current_acceleration(), sampler.dt_us() as u32);
            let mut plan = StepPlan::from(
                0,
                #[cfg(feature = "with-motion-broadcast")]
                hwa::MotionDelta::new(),
                mt,
                CoordSel::E,
                CoordSel::E,
            );
            let mut ticks = 0u32;
            let mut emitted = 0i64;
            while ticks * TICK_US < sampler.dt_us() as u32 || plan.has_pending_steps() {
                if plan.next(TICK_US).is_some_and(|ch| ch.contains(CoordSel::E)) {
                    emitted += 1;
                }
                ticks += 1;
                assert!(ticks < 1_000_000);
            }
            assert_eq!(emitted, advance.count as i64, "the window emits exactly its steps");
            let signed = if advance.forward() { emitted } else { -emitted };
            run.first_window.get_or_insert(signed);
            run.steps += signed;
            if signed < 0 {
                run.backwards += emitted;
            }
            // Motor ≈ nominal + lead (plus the mismatch being built)
            let expected = u_e * SPM as f64 * s.to_f64() + kappa * (sampler.current_speed().to_f64() - v0);
            run.max_tracking_error = run.max_tracking_error.max((run.steps as f64 - expected).abs());
            // Once built: the motor (relative to where it started, `lead_start` ahead) is at the
            // nominal position plus the lead of the segment
            let built_yet = match travel {
                true => t_us >= release_us,
                false if advanced => t_us >= build_us,
                false => s.to_f64() >= d.to_f64() - 1.0e-6,
            };
            if built_yet {
                let built = u_e * SPM as f64 * s.to_f64() + kappa * sampler.current_speed().to_f64() - lead_start;
                run.max_built_error = run.max_built_error.max((run.steps as f64 - built).abs());
            }
        }
        pa.end(&advance);
        Some(run)
    }

    /// Only the extrusions are advanced (as Marlin and Klipper): the extruder moving forward along
    /// the bed, also with Z (a spiral vase). Not the travels, the retractions, the recovers, the
    /// wipes, the extruder-only moves nor the firmware retraction with its Z lift; nothing without K
    #[test]
    fn only_the_extrusions_are_advanced() {
        let k = real(0.05);
        let (extrusion, _) = direction(10.0, 0.5);
        let (vase, _) = direction_xz(10.0, 0.2, 0.5);
        for (u, name) in [(&extrusion, "extrusion"), (&vase, "spiral vase")] {
            assert!(PressureAdvance::is_advanced(k, u), "{name}");
            assert!(!PressureAdvance::is_advanced(math::ZERO, u), "{name} at K0");
            assert!(!PressureAdvance::is_advanced(-k, u), "{name} at a negative K");
        }
        for (u, name) in [
            (direction(10.0, -0.5).0, "wipe"),
            (direction(0.0, 1.0).0, "extruder only"),
            (direction(0.0, -1.0).0, "retraction"),
            (direction(10.0, 0.0).0, "travel"),
            (direction_xz(0.0, -0.4, 3.0).0, "G11 with a Z lift"),
            (direction_xz(0.0, 0.4, -3.0).0, "G10 with a Z lift"),
        ] {
            assert!(!PressureAdvance::is_advanced(k, &u), "{name}");
        }

        let mut pa = PressureAdvance::new();
        assert!(run_segment(&mut pa, 0.0, (10.0, 0.5), (0.0, 0.0)).is_none());
        assert!(run_segment(&mut pa, 0.05, (10.0, 0.0), (0.0, 0.0)).is_none());
        assert!(run_segment(&mut pa, 0.05, (0.0, 1.0), (0.0, 0.0)).is_none());
        assert!(!pa.is_leading());
        assert_eq!(pa.release(2500, TICK_US).map(|(_, f)| f), None);
    }

    /// The retractions and the recovers (by the slicer or the firmware, with a Z lift or without)
    /// are not advanced, whatever K: without a lead from the move before, the extruder is moved by
    /// the interpolator, exactly as without pressure advance, and the planner keeps their profile
    /// (it went past their end and back: a blob at every recover)
    #[test]
    fn the_retractions_and_recovers_are_not_advanced() {
        let spm = TVector::new().with_coord(CoordSel::E, Some(real(100.0)));
        let base = Constraints {
            v_max: real(45.0),
            a_max: real(3000.0),
            j_max: real(200000.0),
        };
        for k in [0.02, 0.05, 0.5] {
            for (z, e) in [(0.4, -3.0), (-0.4, 3.0), (0.0, -3.0), (0.0, 3.0), (0.0, -0.8), (0.0, 0.8)] {
                let mv = match z == 0.0 {
                    true => direction(0.0, e),
                    false => direction_xz(0.0, z, e),
                };
                let mut pa = PressureAdvance::new();
                assert!(run_move(&mut pa, k, mv, (2.5, 2.5)).is_none(), "K{k} Z{z} E{e}");
                assert!(!pa.is_leading());
                let c = motor_constraints(real(k), &mv.0, mv.1, base, Some(real(300.0)), Some(real(3000.0)), &spm, 36_000);
                assert!(c == base, "K{k} Z{z} E{e}: {c:?}");
            }
        }
    }

    /// An extrusion at speed, then a wipe or the firmware retraction (with its Z lift or without),
    /// a travel, the recover and the next extrusion (`G1 X E`, `G10`, `G1 X`, `G11`, `G1 X E`): the
    /// lead of the extrusion is released along the retraction (nothing pushes the plastic out
    /// during the travel), the retraction and the recover are not advanced (exactly their steps,
    /// the recover never past its end) and no step is lost
    #[test]
    fn the_retraction_releases_the_lead_of_the_extrusion() {
        let k = 0.5;
        let rest = 2.5;
        for (name, retraction) in [
            ("G10 with a Z lift", direction_xz(0.0, 0.4, -2.0)),
            ("G10", direction(0.0, -2.0)),
            ("a wipe", direction(2.0, -2.0)),
        ] {
            let mut pa = PressureAdvance::new();
            let mut steps = 0i64;
            steps += run_segment(&mut pa, k, (20.0, 0.8), (0.0, rest)).unwrap().steps;
            assert!(pa.is_leading(), "{name}: a lead at the junction speed");
            // The lead released along it (κ = 0)
            let run = run_move(&mut pa, k, retraction, (rest, rest)).unwrap();
            steps += run.steps;
            assert!(run.max_built_error <= 0.5 + 1e-2, "{name}: tracking {}", run.max_built_error);
            assert!(!pa.is_leading(), "{name}: no lead after the retraction: {:?}", pa.lead_steps());
            // The travel and the recover: nothing to release (only the rounding residue), the
            // interpolator moves the extruder (2 mm)
            assert!(run_segment(&mut pa, k, (30.0, 0.0), (0.0, 0.0)).is_none());
            assert!(run_move(&mut pa, k, direction_xz(0.0, -0.4, 2.0), (rest, rest)).is_none(), "{name}: G11");
            steps += (2.0 * SPM) as i64;
            // The next extrusion builds its lead from nothing
            let run = run_segment(&mut pa, k, (20.0, 0.8), (rest, 0.0)).unwrap();
            steps += run.steps;
            assert!(!pa.is_leading());
            // Every step: the two extrusions (the retraction and the recover cancel)
            let nominal = 2.0 * 0.8 * SPM as f64;
            assert!((steps as f64 - nominal).abs() <= 1.0, "{name}: {steps} steps, nominal {nominal}");
        }
    }

    /// The motor limits of the advanced moves (the extrusions): seldom reached (`u_e` of a few
    /// hundredths), not at all without K nor by the moves that are not advanced. A steep extrusion
    /// (3 mm of filament along 1 mm, `u_e` ≈ 0.95) reaches them: the motor speed limit lowers the
    /// speed first, down to half of it, and then the acceleration; the step rate of all the
    /// motors counts the lead
    #[test]
    fn the_motor_constraints() {
        let spm = TVector::new()
            .with_coord(CoordSel::X, Some(real(80.0)))
            .with_coord(CoordSel::E, Some(real(100.0)));
        let base = Constraints {
            v_max: real(100.0),
            a_max: real(3000.0),
            j_max: real(40000.0),
        };
        let (extrusion, d) = direction(40.0, 1.5);
        let c = motor_constraints(real(1.0), &extrusion, d, base, Some(real(300.0)), Some(real(3000.0)), &spm, 28_000);
        assert!(c == base, "an extrusion at K1: {c:?}");
        let (steep, d) = direction(1.0, 3.0);
        assert!(motor_constraints(math::ZERO, &steep, d, base, Some(real(300.0)), Some(real(3000.0)), &spm, 28_000) == base);
        let (retraction, d_r) = direction(0.0, -3.0);
        assert!(motor_constraints(real(0.5), &retraction, d_r, base, Some(real(300.0)), Some(real(3000.0)), &spm, 28_000) == base);
        let u_e = 3.0 / 10f64.sqrt();
        let (e_speed, e_accel) = (300.0 / u_e, 3000.0 / u_e);
        // Without limits of the motor, only the step rate (120 steps/mm of path: 233 mm/s): the
        // speed is kept (under half of it), the acceleration leaves the rest to the lead
        let steps = (80.0 + 3.0 * 100.0) / 10f64.sqrt();
        let (w, lead_steps) = (28_000.0 / steps, 0.5 * 100.0 * u_e / steps);
        let c = motor_constraints(real(0.5), &steep, d, base, None, None, &spm, 28_000);
        assert!(c.v_max == base.v_max && c.j_max == base.j_max, "{c:?}");
        assert!((c.a_max.to_f64() - w / 2.0 / lead_steps).abs() < 0.5, "{c:?}");
        // Near the speed limit with a small K: the speed down to what the lead leaves
        let fast = Constraints { v_max: real(300.0), ..base };
        let c = motor_constraints(real(0.05), &steep, d, fast, Some(real(300.0)), Some(real(3000.0)), &spm, 0);
        assert!((c.v_max + real(0.05) * c.a_max).to_f64() <= e_speed + 1e-2, "{c:?}");
        assert!(c.v_max.to_f64() > 240.0, "{c:?}");
        assert!((c.a_max + real(0.05) * c.j_max).to_f64() <= e_accel + 1e-1, "{c:?}");
        // At a Bowden K, down to half of it: the rest is the lead's
        let c = motor_constraints(real(0.5), &steep, d, fast, Some(real(300.0)), Some(real(3000.0)), &spm, 0);
        assert!((c.v_max.to_f64() - e_speed / 2.0).abs() < 1e-2, "{c:?}");
        assert!((c.a_max.to_f64() - e_speed).abs() < 1e-1, "{c:?}");
        assert!((c.a_max + real(0.5) * c.j_max).to_f64() <= e_accel + 1e-1, "{c:?}");
        // A small K keeps the acceleration and lowers the jerk only
        let jerky = Constraints { j_max: real(400000.0), ..base };
        let c = motor_constraints(real(0.01), &steep, d, jerky, Some(real(300.0)), Some(real(6000.0)), &spm, 0);
        assert!(c.a_max == base.a_max && c.v_max == base.v_max, "{c:?}");
        assert!((c.j_max.to_f64() - (6000.0 / u_e - 3000.0) / 0.01).abs() < 50.0, "{c:?}");
    }

    /// An advanced extrusion between rests: every step exact, the motor tracks the nominal
    /// position plus the lead within half a step, it retracts while braking (the more the larger
    /// K), and it ends at its nominal position (no lead at rest)
    #[test]
    fn an_advanced_extrusion_tracks_the_lead_and_ends_at_its_nominal_position() {
        for k in [0.02, 0.05, 0.2] {
            let mut pa = PressureAdvance::new();
            let run = run_segment(&mut pa, k, (40.0, 2.0), (0.0, 0.0)).unwrap();
            let nominal = 2.0 * SPM as f64;
            assert_eq!(run.steps, nominal as i64, "K={}: net steps", k);
            assert!(pa.lead_steps().abs() <= math::HALF, "K={}: lead at rest {:?}", k, pa.lead_steps());
            assert!(!pa.is_leading());
            assert!(run.backwards > 0, "K={}: the pressure relief (braking) retracts", k);
            // Within half a step: the closest step to the target
            assert!(run.max_tracking_error <= 0.5 + 1e-2, "K={}: tracking error {}", k, run.max_tracking_error);
        }
    }

    /// The same extrusion without K: the generator is not used; with a tiny K the motor never
    /// retracts but the steps are the same
    #[test]
    fn a_small_k_never_retracts() {
        let mut pa = PressureAdvance::new();
        let run = run_segment(&mut pa, 0.0005, (40.0, 2.0), (0.0, 0.0)).unwrap();
        assert_eq!(run.steps, (2.0 * SPM) as i64);
        assert_eq!(run.backwards, 0);
    }

    /// A chain of extrusions (same ratio) through junctions at speed, then a travel at speed and a
    /// stop: the lead is carried (continuous) through the junctions, released at the start of the
    /// travel (as fast as the extruder motor allows), and no step is lost: the steps add up to the
    /// nominal extrusion and the residue is dropped only once nothing leads (within half a step)
    #[test]
    fn the_lead_is_carried_through_junctions_and_released_at_the_start_of_a_travel() {
        let k = 0.05;
        let mut pa = PressureAdvance::new();
        let mut steps = 0i64;
        // Odd extrusions per segment: not a whole number of steps each (the residue is carried)
        for (v0, v1) in [(0.0, 50.0), (50.0, 60.0), (60.0, 60.0), (60.0, 40.0)] {
            let run = run_segment(&mut pa, k, (3.0, 0.1234), (v0, v1)).unwrap();
            steps += run.steps;
            assert!(pa.is_leading(), "a lead at speed");
        }
        let lead = pa.lead_steps().to_f64();
        let (dir, _) = direction(3.0, 0.1234);
        let expected_lead = k * dir.get_coord(CoordSel::E).unwrap().to_f64() * SPM as f64 * 40.0;
        assert!((lead - expected_lead).abs() <= 0.5 + 1e-3, "lead {} expected {}", lead, expected_lead);
        // A travel at speed: not advanced, the lead is released at its start, within the motor
        let run = run_segment(&mut pa, k, (5.0, 0.0), (40.0, 0.0)).unwrap();
        steps += run.steps;
        assert!(run.steps < 0, "the travel retracts the lead");
        assert!(run.max_built_error <= 0.5 + 1e-2, "released within the motor: {}", run.max_built_error);
        assert!(!pa.is_leading(), "the lead is gone after the travel: {:?}", pa.lead_steps());
        // Exact up to the last residue
        let nominal = 4.0 * 0.1234 * SPM as f64;
        assert!((steps as f64 - nominal).abs() <= 0.5, "{} steps, nominal {}", steps, nominal);
        // The next travel: nothing to carry but the residue, kept for the next extrusion
        let residue = pa.lead_steps();
        assert!(run_segment(&mut pa, k, (5.0, 0.0), (0.0, 0.0)).is_none());
        assert_eq!(pa.lead_steps(), residue);
    }

    /// A segment starting with a lead mismatch (a ratio change at speed) builds the lead of its own
    /// ratio at its start (in the build time), then tracks it to the step, up to its end
    #[test]
    fn a_ratio_change_is_built_at_the_start_of_the_segment() {
        let k = 0.05;
        let mut pa = PressureAdvance::new();
        run_segment(&mut pa, k, (3.0, 0.1), (0.0, 50.0)).unwrap();
        let run = run_segment(&mut pa, k, (3.0, 0.2), (50.0, 50.0)).unwrap();
        assert!(run.max_built_error <= 0.5 + 1e-2, "tracked once built: {}", run.max_built_error);
        let (dir, _) = direction(3.0, 0.2);
        let expected = k * dir.get_coord(CoordSel::E).unwrap().to_f64() * SPM as f64 * 50.0;
        assert!((pa.lead_steps().to_f64() - expected).abs() <= 0.5 + 1e-3, "{:?} vs {}", pa.lead_steps(), expected);
    }

    /// An extrusion starting at speed after a travel (or at the lowest speed, after a stop): its
    /// lead is built in the build time, not along the whole move (which left its start short of
    /// plastic up to its end). Same steps in total
    #[test]
    fn an_extrusion_starting_at_speed_builds_its_lead_at_once() {
        let k = 0.04;
        let mut pa = PressureAdvance::new();
        // A travel at speed (not advanced: nothing generated), then the extrusion at that speed
        assert!(run_segment(&mut pa, k, (20.0, 0.0), (0.0, 10.0)).is_none());
        let run = run_segment(&mut pa, k, (30.0, 1.56), (10.0, 0.0)).unwrap();
        assert!(run.max_built_error <= 0.5 + 1e-2, "tracked once built: {}", run.max_built_error);
        // Released at the stop: the motor back at its nominal position
        let lead = pa.lead_steps();
        let forward = pa.release(2500, TICK_US).map(|(_, forward)| forward);
        let released = (lead - pa.lead_steps()).to_f64().round() as i64;
        assert_eq!(forward, (released != 0).then_some(released < 0));
        let nominal = 1.56 * SPM as f64;
        assert!(((run.steps - released) as f64 - nominal).abs() <= 0.5, "{} steps, nominal {}", run.steps - released, nominal);
    }

    /// A lead mismatch is built within the speed and the acceleration of the motor whatever the
    /// segments are: along a chain of short ones (1 ms, and one of a few µs between them) as along a
    /// single one, its speed kept at the junctions
    #[test]
    fn the_lead_is_built_within_the_motor_along_a_chain_of_short_segments() {
        for widths in [&[2500u32][..], &[1000], &[900, 80]] {
            for sign in [1.0, -1.0] {
                let (mut left, mut speed, mut t) = (real(0.5 * sign), math::ZERO, 0.0);
                let mut i = 0;
                while !left.is_zero() {
                    let mut build = LeadBuild::new(left, speed, real(SPM as f64), &timing());
                    let dt = widths[i % widths.len()] as f64 * 1.0e-6;
                    build.advance(real(dt));
                    let accel = (build.speed - speed).to_f64() / dt;
                    // The last window stops from less than what it takes to move a step
                    assert!(accel.abs() <= E_ACCEL * 1.01 || build.left.is_zero(), "{widths:?}: {accel} mm/s²");
                    assert!(build.speed.to_f64().abs() <= E_SPEED + 1e-3);
                    (left, speed) = (build.left, build.speed);
                    t += dt;
                    i += 1;
                    assert!(i < 1000, "{widths:?}: {left:?} left");
                }
                // The fastest: 2·√(Δ/a)
                let fastest = 2.0 * (0.5f64 / E_ACCEL).sqrt();
                assert!((t - fastest).abs() <= 0.2 * fastest, "{widths:?}: {t} s instead of {fastest}");
            }
        }
    }

    /// The lead is released at a stop by an extruder-only window that leaves the motor at its
    /// nominal position (within the residue). Its steps are exact
    #[test]
    fn the_lead_is_released_at_a_stop() {
        let k = 0.1;
        let mut pa = PressureAdvance::new();
        let run = run_segment(&mut pa, k, (3.0, 0.1), (0.0, 30.0)).unwrap();
        let lead_before = pa.lead_steps();
        assert!(pa.is_leading());
        let (mt, forward) = pa.release(2500, TICK_US).unwrap();
        assert!(!forward, "a lead ahead is released backwards");
        assert!(pa.lead_steps().abs() <= math::HALF);
        let mut plan = StepPlan::from(
            0,
            #[cfg(feature = "with-motion-broadcast")]
            hwa::MotionDelta::new(),
            mt,
            CoordSel::E,
            CoordSel::empty(),
        );
        let (mut emitted, mut ticks) = (0i64, 0u32);
        while ticks * TICK_US < 2500 || plan.has_pending_steps() {
            if plan.next(TICK_US).is_some_and(|ch| ch.contains(CoordSel::E)) {
                emitted += 1;
            }
            ticks += 1;
            assert!(ticks < 100_000);
        }
        assert_eq!(emitted as f64, (lead_before - pa.lead_steps()).to_f64().round());
        // The motor ends at its nominal position (the extrusion), to the closest step
        assert!(((run.steps - emitted) as f64 - 0.1 * SPM as f64).abs() <= 0.5);
        // Nothing more to release
        assert!(pa.release(2500, TICK_US).is_none());
        // A lead behind (the motor retracted past its nominal position) is released forwards
        let mut behind = PressureAdvance { lead_steps: real(-3.2), ..PressureAdvance::new() };
        let (_, forward) = behind.release(2500, TICK_US).unwrap();
        assert!(forward);
        assert!((behind.lead_steps().to_f64() + 0.2).abs() < 1e-5);
    }

    /// An abort ends the segment where its last window ended: the lead is what the motor is ahead
    /// of its nominal position there
    #[test]
    fn an_interrupted_segment_keeps_its_lead_consistent() {
        let k = 0.05;
        let mut pa = PressureAdvance::new();
        let (dir, d) = direction(30.0, 1.0);
        let p = profile(d, 0.0, 0.0);
        let mut advance = pa
            .begin(real(k), &dir, d, real(SPM as f64), math::ZERO, math::ZERO, p.end_time(), TICK_US, &timing())
            .unwrap();
        let mut sampler = SegmentSampler::new_us(&p, PERIOD_US);
        let mut motor = 0i64;
        for _ in 0..10 {
            let s = sampler.next().unwrap();
            let mut mt = MultiTimer::new();
            advance.advance(&mut mt, s, sampler.current_speed(), sampler.current_acceleration(), PERIOD_US as u32);
            motor += if advance.forward() { advance.count as i64 } else { -(advance.count as i64) };
        }
        pa.end(&advance);
        let u_e = dir.get_coord(CoordSel::E).unwrap().to_f64();
        let nominal = u_e * SPM as f64 * sampler.current_position().to_f64();
        assert!((pa.lead_steps().to_f64() - (motor as f64 - nominal)).abs() < 1e-2);
        let expected = k * u_e * SPM as f64 * sampler.current_speed().to_f64();
        assert!((pa.lead_steps().to_f64() - expected).abs() <= 0.5 + 1e-2, "{:?} vs {}", pa.lead_steps(), expected);
    }

    /// The extruder rate ramps between the rates of the target at the window ends (second-order
    /// DDA): the steps are emitted when the (advanced) target crosses them, also in the windows
    /// where the extruder reverses
    #[test]
    fn the_extruder_steps_follow_the_target_in_time() {
        let k = 0.05;
        let mut pa = PressureAdvance::new();
        let (dir, d) = direction(40.0, 2.0);
        let p = profile(d, 0.0, 0.0);
        let u_e = dir.get_coord(CoordSel::E).unwrap().to_f64();
        let mut advance = pa
            .begin(real(k), &dir, d, real(SPM as f64), math::ZERO, math::ZERO, p.end_time(), TICK_US, &timing())
            .unwrap();
        let mut sampler = SegmentSampler::new_us(&p, PERIOD_US);
        let (mut t_us, mut motor) = (0u64, 0i64);
        let mut max_lag = 0.0f64;
        while let Some(s) = sampler.next() {
            let w = sampler.dt_us() as u32;
            let mut mt = MultiTimer::new();
            mt.set_displace_width(w);
            advance.advance(&mut mt, s, sampler.current_speed(), sampler.current_acceleration(), w);
            let step = if advance.forward() { 1 } else { -1 };
            let mut plan = StepPlan::from(
                0,
                #[cfg(feature = "with-motion-broadcast")]
                hwa::MotionDelta::new(),
                mt,
                CoordSel::E,
                CoordSel::E,
            );
            let mut ticks = 0u32;
            while ticks * TICK_US < w || plan.has_pending_steps() {
                ticks += 1;
                if plan.next(TICK_US).is_some_and(|ch| ch.contains(CoordSel::E)) {
                    motor += step;
                    // The target at this instant
                    let t = (t_us + (ticks * TICK_US) as u64) as f64 * 1e-6;
                    let target = u_e * SPM as f64 * (p.eval_position(real(t)).to_f64() + k * p.eval_velocity(real(t)).to_f64());
                    max_lag = max_lag.max((motor as f64 - target).abs());
                }
            }
            t_us += w as u64;
        }
        // Each step is emitted when the target crosses its half step (within a tick)
        assert!(max_lag < 0.6, "the steps deviate {} steps from the target", max_lag);
    }
}
