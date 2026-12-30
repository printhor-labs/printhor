//! Feed hold (GRBL's `!`), ended by the cycle start (`~`): the motion slows down to a standstill
//! along its path, waits there and goes on from it.
//!
//! It scales the time of the motion profiles: the stepper task samples the segment in its windows
//! of real time, but the profile time advances `s` times as fast ([SegmentSampler::next_scaled]),
//! `s` eased from 1 to 0 (the hold) or back (the resume) by a smootherstep ([FeedHoldRamp]). The
//! path and the profiles are the same (the position is exact, also at the end of the segment), and
//! the acceleration and the jerk stay continuous: the smootherstep starts and ends without slope
//! nor curvature.
//!
//! The real acceleration is `s²·a + v·ds/dt` (`v`, `a`: of the profile). The ramp time
//! `T = 1.875·v_max/a_max` (the limits of the segment, 1.875 the steepest slope of the
//! smootherstep) keeps the second term within `a_max`, at least [MIN_RAMP_US]: the stop takes
//! about `0.94·v²/a_max` (GRBL: `v²/(2·a_max)`, at the acceleration limit). A ramp goes on across
//! the segments, with the time computed where it began. Where the motion is at rest ([at_rest]:
//! at most the rest speed of the planner along its profile, without acceleration, as a move from a
//! stop starts) the scale changes at once: the planner starts and stops there in a step already.
//! So a hold requested while idle keeps the next move from starting.
//!
//! [SegmentSampler::next_scaled]: crate::motion::SegmentSampler::next_scaled
use crate::hwa;
use crate::motion::Constraints;
use core::sync::atomic::{AtomicBool, Ordering};
use hwa::math::Real;
use printhor_hwa_common::math;

/// The shortest ramp of the time scale (µs)
pub const MIN_RAMP_US: u32 = 20_000;

/// Time the motion stands still in the hold before the stepper task stops pushing (empty) windows
/// and waits for the resume (µs): the windows queued play meanwhile, also those an input shaper
/// delays
pub const SETTLE_US: u32 = 100_000;

/// The steepest slope of the smootherstep `u³·(10 - 15·u + 6·u²)` (at `u = 1/2`)
const RAMP_SLOPE: f32 = 1.875;

/// The largest second derivative of the smootherstep
const RAMP_CURVATURE: f32 = 5.7735;

/// Margin of speed (space units/s) and acceleration (space units/s²) of a profile at rest
const AT_REST: f32 = 1.0e-3;

/// Whether a profile with the speed `speed` and the acceleration `acceleration` is at rest: its
/// speed within `rest_speed` (the speed the planner starts and stops a move at, in a step: the
/// minimum speed along it), without acceleration
pub fn at_rest(speed: Real, acceleration: Real, rest_speed: Real) -> bool {
    let margin = Real::from_f32(AT_REST);
    speed.abs() <= rest_speed.abs() + margin && acceleration.abs() < margin
}

/// The feed hold requested (`!`) and not ended (`~`) yet
static REQUESTED: AtomicBool = AtomicBool::new(false);

/// The motion stands still in the hold (its time scale reached 0)
static HELD: AtomicBool = AtomicBool::new(false);

/// Requests the feed hold (`true`, GRBL's `!`) or its end (`false`, the cycle start `~`, or a
/// stop of the motion: M410, M112)
pub fn request(hold: bool) {
    REQUESTED.store(hold, Ordering::Release);
}

/// Whether the feed hold is requested (see [request])
pub fn requested() -> bool {
    REQUESTED.load(Ordering::Acquire)
}

/// Whether the motion stands still in the hold (the stepper task sets it, see [set_held]). While
/// nothing moves, a hold requested is complete without it
pub fn held() -> bool {
    HELD.load(Ordering::Acquire)
}

/// The stepper task tells whether the motion stands still in the hold ([FeedHoldRamp::scale] 0)
pub fn set_held(held: bool) {
    HELD.store(held, Ordering::Release);
}

/// The time scale of the motion under the feed hold (see the module documentation): 1 at full
/// speed, 0 in the hold, eased between them by a smootherstep
#[derive(Clone, Copy)]
pub struct FeedHoldRamp {
    /// The scale at the end of the last window
    scale: Real,
    /// The ramp under way: from `from` to `to`, its progress (0 to 1, 1: done) and the progress of
    /// a window
    from: Real,
    to: Real,
    progress: Real,
    step: Real,
    /// Real time the motion stood still in the hold (µs, saturated)
    still_us: u32,
}

impl Default for FeedHoldRamp {
    fn default() -> Self {
        Self::new()
    }
}

impl FeedHoldRamp {
    /// At full speed
    pub const fn new() -> Self {
        Self {
            scale: math::ONE,
            from: math::ONE,
            to: math::ONE,
            progress: math::ONE,
            step: math::ZERO,
            still_us: 0,
        }
    }

    /// The time scale at the end of the last window
    pub fn scale(&self) -> Real {
        self.scale
    }

    /// Back to the full speed at once (the motion was stopped)
    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// Whether the motion stood still in the hold for [SETTLE_US]: nothing left to play
    pub fn settled(&self) -> bool {
        self.still_us >= SETTLE_US
    }

    /// The scale at the start and at the end of the next window of `period_us` (real time),
    /// towards `target` (0: the hold, 1: the full speed, others: see [super::overrides]), along the
    /// segment of `constraints`.
    /// `at_rest` tells whether its profile is at rest at the start of the window (see [at_rest]):
    /// only called while the scale changes
    pub fn advance(
        &mut self,
        target: Real,
        period_us: u32,
        constraints: &Constraints,
        at_rest: impl FnOnce() -> bool,
    ) -> (Real, Real) {
        let start = self.scale;
        if start == target {
            self.to = target;
            self.progress = math::ONE;
            self.still_us = match target.is_zero() {
                true => self.still_us.saturating_add(period_us),
                false => 0,
            };
            return (start, start);
        }
        self.still_us = 0;
        // At rest along the profile: at once (above 1 it would start faster than the planner does)
        if target <= math::ONE && at_rest() {
            self.scale = target;
            self.to = target;
            self.progress = math::ONE;
            return (target, target);
        }
        if self.to != target || self.progress >= math::ONE {
            // A new ramp, or the one under way reversed: from where the scale is, for its span
            self.from = start;
            self.to = target;
            self.progress = math::ZERO;
            let ramp = ramp_us((target - start).abs(), start.max(target) > math::ONE, constraints);
            self.step = Real::from_lit(period_us as i64, 0) / ramp;
        }
        self.progress = (self.progress + self.step).min(math::ONE);
        self.scale = match self.progress >= math::ONE {
            true => self.to,
            false => {
                let u = self.progress;
                let eased = u * u * u * (Real::from_f32(10.0) + u * (Real::from_f32(6.0) * u - Real::from_f32(15.0)));
                self.from + (self.to - self.from) * eased
            }
        };
        (start, self.scale)
    }
}

/// How long the time scale takes to change by `span` (µs), within the acceleration limit at the full
/// speed. `boosted` (the scale is above 1 at an end of it): within the jerk limit too
pub fn ramp_us(span: Real, boosted: bool, constraints: &Constraints) -> Real {
    let dv = constraints.v_max.abs() * span;
    let mut ramp_s = match constraints.a_max.is_defined_positive() {
        true => Real::from_f32(RAMP_SLOPE) * dv / constraints.a_max,
        false => math::ZERO,
    };
    if boosted && constraints.j_max.is_defined_positive() {
        ramp_s = ramp_s.max((Real::from_f32(RAMP_CURVATURE) * dv / constraints.j_max).sqrt().unwrap_or(math::ZERO));
    }
    (ramp_s * math::ONE_MILLION).max(Real::from_lit(MIN_RAMP_US as i64, 0))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::motion::{HybridMotionProfile, MotionProfile, SegmentSampler};

    const PERIOD_US: u32 = 2_000;

    fn constraints() -> Constraints {
        Constraints {
            v_max: Real::from_f32(50.0),
            a_max: Real::from_f32(1000.0),
            j_max: Real::from_f32(20000.0),
        }
    }

    /// A segment of `length` from and to the rest speed `rest`, as the planner starts and ends them
    fn profile(length: f32, rest: f32) -> HybridMotionProfile {
        HybridMotionProfile::compute(
            Real::from_f32(length),
            Real::from_f32(rest),
            Real::from_f32(rest),
            #[cfg(feature = "with-motion-chaining")]
            math::ZERO,
            #[cfg(feature = "with-motion-chaining")]
            math::ZERO,
            &constraints(),
            false,
        )
        .unwrap_or_else(|_| panic!("profile"))
    }

    /// The windows of the segment, held at `hold_at` (µs of real time) for `held_us` and resumed:
    /// (real width µs, position, speed at the end, acceleration at the end) of each one
    fn sample(p: &HybridMotionProfile, rest_speed: Real, hold_at: u64, held_us: u64) -> Vec<(u64, f64, f64, f64)> {
        let mut sampler = SegmentSampler::new_us(p, PERIOD_US as u64);
        let mut ramp = FeedHoldRamp::new();
        let mut t_us = 0;
        let mut out = Vec::new();
        loop {
            let hold = match t_us >= hold_at && t_us < hold_at + held_us {
                true => math::ZERO,
                false => math::ONE,
            };
            let (s0, s1) = ramp.advance(hold, PERIOD_US, &constraints(), || {
                at_rest(sampler.profile_speed(), sampler.profile_acceleration(), rest_speed)
            });
            let Some(pos) = sampler.next_scaled(s0, s1) else { break };
            t_us += sampler.dt_us();
            out.push((
                sampler.dt_us(),
                pos.to_f64(),
                sampler.current_speed().to_f64(),
                sampler.current_acceleration().to_f64(),
            ));
            assert!(out.len() < 100_000, "the segment never ended");
        }
        out
    }

    /// A hold in the middle of a move stops it along its path, keeps it there, and the resume ends
    /// it exactly at its end; the speed is continuous and the acceleration within its limits
    #[test]
    fn a_hold_stops_the_motion_and_the_resume_ends_it() {
        let p = profile(40.0, 0.0);
        let free = sample(&p, math::ZERO, u64::MAX, 0);
        let held = sample(&p, math::ZERO, 300_000, 1_000_000);
        // The same end, exactly
        assert_eq!(held.last().map(|w| w.1), Some(p.end_pos().to_f64()));
        assert_eq!(free.last().map(|w| w.1), Some(p.end_pos().to_f64()));
        // It took the hold longer
        let duration = |windows: &[(u64, f64, f64, f64)]| windows.iter().map(|w| w.0).sum::<u64>();
        assert!(duration(&held) > duration(&free) + 900_000, "{} vs {}", duration(&held), duration(&free));
        // It stood still within the hold: the same position over at least 0.8 s
        let mut still = 0;
        let mut longest = 0;
        for k in 1..held.len() {
            match held[k].1 == held[k - 1].1 && held[k].2 == 0.0 {
                true => still += held[k].0,
                false => still = 0,
            }
            longest = longest.max(still);
        }
        assert!(longest >= 800_000, "stood still for {} µs only", longest);
        // Monotone, the speed continuous (each window starts where the previous one ended: it is
        // the speed at the end of a window) and the acceleration within the limits: at most the
        // profile's and the ramp's, each up to a_max
        let a_max = constraints().a_max.to_f64();
        let mut last = (0.0, 0.0);
        for w in held.iter() {
            assert!(w.1 >= last.0);
            let a_mean = (w.2 - last.1) / (w.0 as f64 * 1e-6);
            assert!(a_mean.abs() <= 2.0 * a_max * 1.02, "{:?}: mean acceleration {}", w, a_mean);
            assert!(w.3.abs() <= 2.0 * a_max * 1.02, "{:?}", w);
            last = (w.1, w.2);
        }
    }

    /// A hold requested at rest (before the move starts, from the rest speed of the planner or from
    /// a standstill) keeps it from moving at all, and the resume starts it as without a hold
    #[test]
    fn a_hold_at_rest_keeps_the_move_from_starting() {
        for rest in [0.0, 2.5] {
            let p = profile(10.0, rest);
            let rest_speed = Real::from_f32(rest);
            let held = sample(&p, rest_speed, 0, 500_000);
            let free = sample(&p, rest_speed, u64::MAX, 0);
            let still: Vec<_> = held.iter().take_while(|w| w.1 == 0.0).collect();
            assert!(still.iter().map(|w| w.0).sum::<u64>() >= 500_000, "rest speed {}", rest);
            // Then exactly the windows of the free move
            let moving: Vec<_> = held.iter().skip(still.len()).map(|w| (w.0, w.1)).collect();
            let reference: Vec<_> = free.iter().skip_while(|w| w.1 == 0.0).map(|w| (w.0, w.1)).collect();
            assert_eq!(moving, reference, "rest speed {}", rest);
        }
    }

    /// Away from the rest speed (in the middle of a move) the scale ramps, it never jumps
    #[test]
    fn at_rest_is_the_rest_speed_without_acceleration() {
        let rest = Real::from_f32(2.5);
        assert!(at_rest(Real::from_f32(2.5), math::ZERO, rest));
        assert!(at_rest(math::ZERO, math::ZERO, rest));
        assert!(!at_rest(Real::from_f32(2.6), math::ZERO, rest));
        assert!(!at_rest(Real::from_f32(1.0), Real::from_f32(100.0), rest));
    }

    /// The ramp eases the scale with continuous slope: it starts and ends flat, and lasts
    /// `1.875·v_max/a_max`
    #[test]
    fn the_ramp_is_smooth_and_as_long_as_the_limits_ask() {
        let mut ramp = FeedHoldRamp::new();
        let c = constraints();
        let v = Real::from_f32(10.0);
        let mut scales = vec![1.0];
        while scales.len() < 1000 && *scales.last().unwrap_or(&0.0) > 0.0 {
            let (s0, s1) = ramp.advance(math::ZERO, PERIOD_US, &c, || at_rest(v, math::ZERO, math::ZERO));
            assert_eq!(s0.to_f64(), *scales.last().unwrap_or(&0.0));
            scales.push(s1.to_f64());
        }
        // 1.875 · 50 / 1000 = 93.75 ms: 47 windows of 2 ms
        let expected = (1.875 * 50.0 / 1000.0 * 1e6 / PERIOD_US as f64).ceil() as usize;
        assert_eq!(scales.len() - 1, expected);
        let first = scales[0] - scales[1];
        let middle = scales[expected / 2] - scales[expected / 2 + 1];
        assert!(first < middle / 100.0, "{} vs {}", first, middle);
        assert!(ramp.scale().is_zero());
        assert!(!ramp.settled());
        for _ in 0..(SETTLE_US / PERIOD_US) {
            assert_eq!(
                ramp.advance(math::ZERO, PERIOD_US, &c, || at_rest(v, math::ZERO, math::ZERO)),
                (math::ZERO, math::ZERO)
            );
        }
        assert!(ramp.settled());
    }
}
