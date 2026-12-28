//! The real-time overrides of GRBL: the feed rate, the rapids and the laser/spindle, in percent of what
//! the program asks for, changed at any moment by single bytes (`0x90` to `0x9D`).
//!
//! The feed and the rapid ones act on the motion already queued, through the time scale of the feed
//! hold (see [super::feed_hold]): the path does not change. With a scale `k` the speeds change by `k`,
//! the accelerations by `k²` and the jerks by `k³`, so below 100 % every limit is still met. Above it:
//!
//! - the moves are planned faster ([feed_planned]), within the limits of the machine: those planned from
//!   then on, and those queued already, planned again (`MotionPlanner::replan_feed`). One planned at
//!   150 % runs at a scale of 100/150 back at 100 %
//! - the one running goes faster only along its cruise, where the acceleration is zero ([boost]), and is
//!   back at 100 % before it brakes
//!
//! The jogs and the probing keep their own speed, as in GRBL. The power override scales the output:
//! the full power (`$30`) is still the limit.
use crate::hwa;
use crate::motion::Constraints;
use core::sync::atomic::{AtomicBool, AtomicU8, Ordering};
use hwa::math::{self, CoordSel, Real, TVector};

const FULL: u8 = 100;
/// The range of the feed and the power overrides, as GRBL's
const RANGE: (u8, u8) = (10, 200);

static FEED: AtomicU8 = AtomicU8::new(FULL);
static RAPID: AtomicU8 = AtomicU8::new(FULL);
static SPINDLE: AtomicU8 = AtomicU8::new(FULL);
/// The feed override went up: the moves queued are to be planned again
static RAISED: AtomicBool = AtomicBool::new(false);

/// The feed, rapid and laser/spindle overrides (percent)
pub fn get() -> (u8, u8, u8) {
    (FEED.load(Ordering::Relaxed), RAPID.load(Ordering::Relaxed), SPINDLE.load(Ordering::Relaxed))
}

/// See [Tapping]
static TAPPING: AtomicBool = AtomicBool::new(false);

/// While it lives, a hole is tapped: the overrides are at 100 % and the feed hold waits, the feed rate goes
/// with the turns of the spindle. A stop does not wait
#[cfg(feature = "dialect-rs274ngc")]
pub struct Tapping(());

#[cfg(feature = "dialect-rs274ngc")]
impl Tapping {
    pub fn begin() -> Self {
        TAPPING.store(true, Ordering::Release);
        hwa::controllers::motion_control::STEP_DRIVER.power_override_changed();
        Self(())
    }
}

#[cfg(feature = "dialect-rs274ngc")]
impl Drop for Tapping {
    fn drop(&mut self) {
        TAPPING.store(false, Ordering::Release);
        hwa::controllers::motion_control::STEP_DRIVER.power_override_changed();
    }
}

/// Whether a hole is being tapped (see [Tapping])
pub fn tapping() -> bool {
    TAPPING.load(Ordering::Acquire)
}

/// Every override back to 100 % (the end of a program, a soft reset)
pub fn reset() {
    for value in [&FEED, &RAPID, &SPINDLE] {
        value.store(FULL, Ordering::Relaxed);
    }
}

/// Runs an override byte. `false`: it is none
pub fn real_time(byte: u8) -> bool {
    let before = feed_planned(false);
    let step = |value: &AtomicU8, delta: i16| {
        let next = i16::from(value.load(Ordering::Relaxed)) + delta;
        value.store(next.clamp(RANGE.0.into(), RANGE.1.into()) as u8, Ordering::Relaxed);
    };
    match byte {
        0x90 => FEED.store(FULL, Ordering::Relaxed),
        0x91 => step(&FEED, 10),
        0x92 => step(&FEED, -10),
        0x93 => step(&FEED, 1),
        0x94 => step(&FEED, -1),
        0x95 => RAPID.store(FULL, Ordering::Relaxed),
        0x96 => RAPID.store(50, Ordering::Relaxed),
        0x97 => RAPID.store(25, Ordering::Relaxed),
        0x99 => SPINDLE.store(FULL, Ordering::Relaxed),
        0x9A => step(&SPINDLE, 10),
        0x9B => step(&SPINDLE, -10),
        0x9C => step(&SPINDLE, 1),
        0x9D => step(&SPINDLE, -1),
        _ => return false,
    }
    if feed_planned(false) > before {
        RAISED.store(true, Ordering::Release);
    }
    true
}

/// Whether the feed override went up since the last call (above 100 %)
#[cfg(feature = "dialect-rs274ngc")]
pub fn take_raised() -> bool {
    // No swap on the Cortex-M0+: a raise in between is seen by the plan that follows
    let raised = RAISED.load(Ordering::Acquire);
    if raised {
        RAISED.store(false, Ordering::Release);
    }
    raised
}

/// The override (percent, 100 at least) that gives `speed`, when `planned` gives `full`: a move held to
/// a limit of the machine is not as fast as its override asks for
pub fn effective(planned: u8, speed: Real, full: Real) -> u8 {
    if planned <= FULL || !(speed < full) {
        return planned;
    }
    let percent = Real::from_lit(planned.into(), 0) * speed / full;
    percent.ceil().to_i32().unwrap_or(FULL.into()).clamp(FULL.into(), planned.into()) as u8
}

/// A power (thousandths of the full one) under the override
#[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
pub fn power(thousandths: u16) -> u16 {
    if TAPPING.load(Ordering::Relaxed) {
        return thousandths;
    }
    (u32::from(thousandths) * u32::from(SPINDLE.load(Ordering::Relaxed)) / 100).min(1000) as u16
}

/// The feed override a move is planned with (percent): the one above 100 % now, `0` for a move the
/// overrides leave alone (a jog, a hole tapped)
pub fn feed_planned(jog: bool) -> u8 {
    match jog || tapping() {
        true => 0,
        false => FEED.load(Ordering::Relaxed).max(FULL),
    }
}

/// The time scale a segment is to run at. `rapid`: a move without a programmed speed. `planned`: see
/// [feed_planned]. `boost`: the highest scale from where the segment is (see [boost]), only asked for
/// above 1
pub fn target(rapid: bool, planned: u8, boost: impl FnOnce(Real) -> Real) -> Real {
    let (percent, of) = match (rapid, planned) {
        (_, 0) => return math::ONE,
        (true, _) => (RAPID.load(Ordering::Relaxed), FULL),
        (false, planned) => (FEED.load(Ordering::Relaxed), planned),
    };
    if percent == of {
        return math::ONE;
    }
    let ratio = Real::from_lit(percent.into(), 0) / Real::from_lit(of.into(), 0);
    match percent > of {
        true => boost(ratio),
        false => ratio,
    }
}

/// The scale above 1 (up to `ratio`) a segment can run at: only within its cruise, while it has the
/// time to be back at 1 before its end. `scale`: the current one. `cruise`: whether it is in it and
/// the profile time left of it. `highest`: the ratio of the speed of the segment to the one the axes
/// allow
pub fn boost(
    ratio: Real,
    scale: Real,
    cruise: Option<Real>,
    highest: Real,
    period_us: u32,
    constraints: &Constraints,
) -> Real {
    let ratio = ratio.min(highest);
    let Some(left) = cruise.filter(|_| ratio > math::ONE) else {
        return math::ONE;
    };
    let top = ratio.max(scale);
    // The way back to 1 (at `top` at most, with a margin: a feed hold begun there passes 1 a bit
    // later) and two windows
    let ramp_s = super::feed_hold::ramp_us(top - math::ONE, true, constraints) * Real::from_f32(1.25e-6);
    let windows_s = Real::from_lit(2 * period_us as i64, 0) * Real::from_f32(1.0e-6);
    let back = (ramp_s + windows_s) * top;
    // Worth starting only when it also has the time to get there
    let needed = match scale > math::ONE {
        true => back,
        false => back * math::TWO,
    };
    match left > needed {
        true => ratio,
        false => math::ONE,
    }
}

/// How many times faster than `speed` along `direction` the axes allow
pub fn headroom(speed: Real, direction: &TVector<Real>, max_speed: &TVector<Real>, max_feed_rate: &TVector<Real>) -> Real {
    // The extruder: the pressure advance and the flow were planned for its speed
    #[cfg(feature = "with-e-axis")]
    if direction.get_coord(CoordSel::E).is_some_and(|u| !u.is_zero()) {
        return math::ONE;
    }
    let mut highest = Real::from_lit((RANGE.1 / FULL).into(), 0);
    direction.foreach_values(|coord: CoordSel, u| {
        let v = (*u * speed).abs();
        if v.is_defined_positive() {
            for limit in [max_speed.get_coord(coord), max_feed_rate.get_coord(coord)].into_iter().flatten() {
                highest = highest.min(limit / v);
            }
        }
    });
    highest
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::motion::{FeedHoldRamp, HybridMotionProfile, MotionProfile, SegmentSampler};

    const PERIOD_US: u32 = 2_000;

    fn limits() -> Constraints {
        Constraints { v_max: Real::from_f32(20.0), a_max: Real::from_f32(500.0), j_max: Real::from_f32(10000.0) }
    }

    /// The duration (s), the highest speed and the highest mean acceleration of a move of `length`
    /// whose scale is asked for at every window, held at `hold_at` (s) for 0.5 s
    fn run(length: f32, ratio: f32, hold_at: f64) -> (f64, f64, f64) {
        let p = HybridMotionProfile::compute(
            Real::from_f32(length),
            math::ZERO,
            math::ZERO,
            #[cfg(feature = "with-motion-chaining")]
            math::ZERO,
            #[cfg(feature = "with-motion-chaining")]
            math::ZERO,
            &limits(),
            false,
        )
        .unwrap_or_else(|_| panic!("profile"));
        let ratio = Real::from_f32(ratio);
        let mut sampler = SegmentSampler::new_us(&p, PERIOD_US as u64);
        let mut ramp = FeedHoldRamp::new();
        let (mut t, mut v, mut v_top, mut a_top, mut last) = (0.0, 0.0f64, 0.0f64, 0.0f64, 0.0);
        loop {
            let want = match ratio > math::ONE {
                true => boost(ratio, ramp.scale(), p.cruise_left(sampler.current_time()), math::TWO, PERIOD_US, &limits()),
                false => ratio,
            };
            let want = if t >= hold_at && t < hold_at + 0.5 { math::ZERO } else { want };
            let (s0, s1) = ramp.advance(want, PERIOD_US, &limits(), || t == 0.0);
            let Some(position) = sampler.next_scaled(s0, s1) else { break };
            let dt = sampler.dt_us() as f64 * 1e-6;
            t += dt;
            let v_now = sampler.current_speed().to_f64();
            // The last windows may be short
            if dt > 0.9e-6 * PERIOD_US as f64 {
                a_top = a_top.max((v_now - v).abs() / dt);
            }
            v = v_now;
            v_top = v_top.max(v);
            last = position.to_f64();
            assert!(t < 100.0, "it never ends");
        }
        assert_eq!(last, p.end_pos().to_f64());
        (t, v_top, a_top)
    }

    #[test]
    fn a_scale_runs_the_same_path_slower_or_faster() {
        let never = f64::MAX;
        let (free, v, _) = run(100.0, 1.0, never);
        assert!((v - 20.0).abs() < 0.05);
        let (slow, v, a) = run(100.0, 0.5, never);
        assert!((slow - 2.0 * free).abs() < 0.02 && (v - 10.0).abs() < 0.05 && a < 500.0, "{slow} {v} {a}");
        // Faster along the cruise, within the limit of acceleration (with the one of its braking)
        for ratio in [1.1f32, 1.5, 2.0] {
            let (fast, v, a) = run(100.0, ratio, never);
            assert!(fast < free / (0.85 * f64::from(ratio)) && fast > free / f64::from(ratio), "{ratio}: {fast} of {free}");
            assert!((v - 20.0 * f64::from(ratio)).abs() < 0.05, "{ratio}: {v}");
            assert!(a <= 510.0, "{ratio}: {a}");
        }
        // Without room for it, as planned
        let (free, _, _) = run(3.0, 1.0, never);
        let (short, v, _) = run(3.0, 2.0, never);
        assert!((free - short).abs() < 1e-6 && v < 20.05, "{short} of {free}, {v}");
    }

    /// Wherever it comes, also right before the cruise ends
    #[test]
    fn a_hold_above_100_brakes_within_the_limits() {
        for k in 0..60 {
            let (_, _, a) = run(60.0, 2.0, 0.05 * k as f64);
            // The braking of the profile and the one of the hold, as in a hold at 100 %
            assert!(a <= 1010.0, "held at {}: {a}", 0.05 * k as f64);
        }
    }

    #[test]
    fn the_speed_of_the_axes_is_the_limit() {
        let direction = hwa::make_vector_real!(x = 0.6, y = -0.8);
        let fast = hwa::make_vector_real!(x = 300.0, y = 300.0);
        let slow = hwa::make_vector_real!(x = 300.0, y = 120.0);
        let v = Real::from_f32(100.0);
        assert_eq!(headroom(v, &direction, &fast, &fast), math::TWO);
        assert!((headroom(v, &direction, &fast, &slow).to_f64() - 1.5).abs() < 1e-3);
    }

    // The only test that touches the statics
    #[test]
    fn the_bytes_of_grbl() {
        reset();
        for (byte, expected) in [
            (0x91, (110, 100, 100)), (0x93, (111, 100, 100)), (0x92, (101, 100, 100)), (0x94, (100, 100, 100)),
            (0x96, (100, 50, 100)), (0x97, (100, 25, 100)), (0x95, (100, 100, 100)),
            (0x9A, (100, 100, 110)), (0x9C, (100, 100, 111)), (0x9B, (100, 100, 101)), (0x9D, (100, 100, 100)),
        ] {
            assert!(real_time(byte));
            assert_eq!(get(), expected, "{byte:#x}");
        }
        for _ in 0..30 {
            real_time(0x91);
            real_time(0x9B);
        }
        assert_eq!(get(), (200, 100, 10));
        assert_eq!((power(1000), power(505)), (100, 50));
        assert_eq!((feed_planned(false), feed_planned(true)), (200, 0));
        real_time(0x90);
        assert_eq!((feed_planned(false), get().0), (100, 100));
        // Planned at 200 %, run at 100 %
        assert_eq!(target(false, 200, |_| panic!()), math::HALF);
        assert_eq!(target(false, 0, |_| panic!()), math::ONE);
        real_time(0x97);
        assert_eq!(target(true, 100, |_| panic!()).to_f64(), 0.25);
        real_time(0x9A);
        assert!(!real_time(0x98) && !real_time(0x84));
        reset();
        assert_eq!(get(), (100, 100, 100));
        assert_eq!(power(1000), 1000);
        // Only a raise above 100 % plans the queue again
        #[cfg(feature = "dialect-rs274ngc")]
        {
            let _ = take_raised();
            for (byte, raised) in [(0x92, false), (0x91, false), (0x93, true), (0x93, true), (0x94, false), (0x9A, false)] {
                real_time(byte);
                assert_eq!((take_raised(), take_raised()), (raised, false), "{byte:#x}");
            }
            reset();
        }
    }

    #[test]
    fn a_move_held_to_a_limit_has_a_lower_override() {
        let v = Real::from_f32;
        assert_eq!(effective(200, v(40.0), v(40.0)), 200);
        assert_eq!(effective(200, v(24.0), v(40.0)), 120);
        assert_eq!(effective(200, v(10.0), v(40.0)), 100);
        assert_eq!((effective(100, v(10.0), v(40.0)), effective(0, v(10.0), v(40.0))), (100, 0));
    }
}
