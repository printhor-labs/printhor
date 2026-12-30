use crate::{hwa, motion};
use hwa::math::Real;
use printhor_hwa_common::math;

/// Iterator over the micro-segments of a motion profile.
///
/// Time is tracked as an **integer number of microseconds**: every sample instant is
/// `k · period_us` (and the last one is exactly the profile end), so there is no accumulation of
/// rounding error over long segments and the window widths handed to the step generator add up
/// exactly to the segment duration.
///
/// Guarantees:
/// * The returned positions are monotone and bounded by `[0, end_pos]`.
/// * The last returned position is **exactly** `end_pos` (no step is lost at the segment end).
/// * No window is shorter than half a period: a short tail is merged into the previous window
///   (formerly a sub-microsecond tail rounded to a zero-width window and was dropped).
///
/// With `grbl-compat` it also scales the time ([Self::next_scaled], the feed hold): the profile
/// time then advances `s` times as fast as the real time of the windows, and the speed and the
/// acceleration it gives are the real ones.
///
/// # Type Parameters
/// - `'a`: Lifetime of the motion profile reference.
/// - `P`: Type of the motion profile, which must implement the [motion::MotionProfile] trait.
pub struct SegmentSampler<'a, P>
where
    P: motion::MotionProfile,
{
    /// Reference to the motion profile.
    profile: &'a P,
    /// Sampling period in µs (≥ 1)
    period_us: u64,
    /// Profile duration in µs (≥ 1)
    end_us: u64,
    /// Instant of the previous sample in µs
    prev_us: u64,
    /// Instant of the last sample in µs
    now_us: u64,
    /// Last evaluation position in (work) space units.
    last_evaluated_position_su: Real,
    ds: Real,
    /// State flag indicating whether the iterator is exhausted.
    exhausted: bool,
    /// The time scale at the last sample (1: the profile time is the real time), see
    /// [Self::next_scaled]
    #[cfg(feature = "grbl-compat")]
    scale: Real,
    /// How fast the time scale changed along the last window (1/s)
    #[cfg(feature = "grbl-compat")]
    scale_rate: Real,
    /// The real width of the last window in µs (its profile time with a time scale of 1)
    #[cfg(feature = "grbl-compat")]
    width_us: u64,
}

/// `Real` seconds → integer microseconds (rounded, saturating at 0)
fn secs_to_us(t: Real) -> u64 {
    (t * math::ONE_MILLION)
        .round()
        .to_i64()
        .map(|v| v.max(0) as u64)
        .unwrap_or(0)
}

/// Integer microseconds → `Real` seconds (a multiplication instead of `from_lit(us, 6)`, which
/// costs a power and a division per call)
#[inline]
fn us_to_secs(us: u64) -> Real {
    Real::from_lit(us as i64, 0) * Real::from_f32(1.0e-6)
}

impl<'a, P> SegmentSampler<'a, P>
where
    P: motion::MotionProfile,
{
    /// Creates a new sampler.
    ///
    /// # Parameters
    /// - `profile`: Reference to the motion profile.
    /// - `sampling_period_s`: The sampling period in seconds (rounded to whole microseconds).
        #[cfg_attr(feature = "motion-in-ram", inline(never))]
    pub fn new(profile: &'a P, sampling_period_s: Real) -> Self {
        Self::new_us(profile, secs_to_us(sampling_period_s))
    }

    /// Creates a new sampler with the sampling period given in microseconds.
    pub fn new_us(profile: &'a P, sampling_period_us: u64) -> Self {
        SegmentSampler {
            profile,
            period_us: sampling_period_us.max(1),
            end_us: secs_to_us(profile.end_time()).max(1),
            prev_us: 0,
            now_us: 0,
            last_evaluated_position_su: Real::zero(),
            ds: Real::zero(),
            exhausted: false,
            #[cfg(feature = "grbl-compat")]
            scale: math::ONE,
            #[cfg(feature = "grbl-compat")]
            scale_rate: math::ZERO,
            #[cfg(feature = "grbl-compat")]
            width_us: 0,
        }
    }

    /// Sets the time scale the sampling starts with (see [Self::next_scaled]): the speed and the
    /// acceleration at the start of the profile are scaled by it
    #[cfg(feature = "grbl-compat")]
    pub fn set_scale(&mut self, scale: Real) {
        self.scale = scale;
    }

    /// The speed of the profile at the last sample, unscaled (see [Self::next_scaled])
    #[cfg(feature = "grbl-compat")]
    pub fn profile_speed(&self) -> Real {
        self.profile.eval_velocity(self.current_time())
    }

    /// The acceleration of the profile at the last sample, unscaled (see [Self::next_scaled])
    #[cfg(feature = "grbl-compat")]
    pub fn profile_acceleration(&self) -> Real {
        self.profile.eval_acceleration(self.current_time())
    }

    pub fn current_position(&self) -> Real {
        self.last_evaluated_position_su
    }

    pub fn current_interval(&self) -> usize {
        self.profile.eval_interval(self.current_time())
    }

    /// The speed at the last sample (with a time scale, the real one: the speed of the profile
    /// times the scale)
    pub fn current_speed(&self) -> Real {
        #[cfg(feature = "grbl-compat")]
        return self.profile_speed() * self.scale;
        #[cfg(not(feature = "grbl-compat"))]
        self.profile.eval_velocity(self.current_time())
    }

    /// The acceleration at the last sample (with a time scale `s`, the real one: `s²·a + v·ds/dt`
    /// of the acceleration `a` and the speed `v` of the profile)
    pub fn current_acceleration(&self) -> Real {
        #[cfg(feature = "grbl-compat")]
        return self.profile_acceleration() * self.scale * self.scale + self.profile_speed() * self.scale_rate;
        #[cfg(not(feature = "grbl-compat"))]
        self.profile.eval_acceleration(self.current_time())
    }

    pub fn current_time(&self) -> Real {
        if self.exhausted {
            // Exact end instant (not the µs-rounded one)
            self.profile.end_time()
        } else {
            us_to_secs(self.now_us)
        }
    }

    /// Gets the instantaneous \[ds\] of the last advance
    pub fn ds(&self) -> Real {
        self.ds
    }

    /// Gets the width in seconds of the last advance
    pub fn dt(&self) -> Real {
        us_to_secs(self.dt_us())
    }

    /// Gets the width in microseconds of the last advance (≥ 1 after the first sample): its real
    /// time, also with a time scale (see [Self::next_scaled])
    pub fn dt_us(&self) -> u64 {
        #[cfg(feature = "grbl-compat")]
        return self.width_us;
        #[cfg(not(feature = "grbl-compat"))]
        {
            self.now_us - self.prev_us
        }
    }

    /// Gets the mean speed \[\frac{ds}{dt}\] of the last advance
    pub fn instant_velocity(&self) -> Real {
        let dt = self.dt();
        if dt.is_negligible() {
            Real::zero()
        } else {
            self.ds / dt
        }
    }

    /// Gets the instantaneous acceleration
    pub fn instant_acceleration(&self) -> Real {
        self.current_acceleration()
    }

    /// The position at the profile instant `t_next` (µs): exactly the end at it or beyond, never
    /// behind the last one. The last advance (`ds`) and position follow
    #[inline]
    fn sample_at(&mut self, t_next: u64) -> Real {
        let end_pos = self.profile.end_pos();
        let p = if t_next >= self.end_us {
            self.exhausted = true;
            end_pos
        } else {
            self.profile
                .eval_position(us_to_secs(t_next))
                .max(self.last_evaluated_position_su)
                .min(end_pos)
        };
        self.ds = p - self.last_evaluated_position_su;
        self.last_evaluated_position_su = p;
        p
    }

    /// Advances the iterator by a window of real time scaled from `s_start` to `s_end` (the feed
    /// hold, see `motion::FeedHoldRamp`): the window lasts a period of real time, the profile time
    /// advances by the period times the mean scale (rounded to whole µs: nothing at a scale 0). The
    /// window that reaches the end of the profile (within half its advance) takes the rest of it,
    /// in the same proportion of real time. A scale of 1 throughout is [Self::next].
    ///
    /// The speed and the acceleration after it ([Self::current_speed],
    /// [Self::current_acceleration]) are the real ones at `s_end`
    #[cfg(feature = "grbl-compat")]
    pub fn next_scaled(&mut self, s_start: Real, s_end: Real) -> Option<Real> {
        if s_start == math::ONE && s_end == math::ONE {
            self.scale = math::ONE;
            self.scale_rate = math::ZERO;
            return self.next();
        }
        if self.exhausted {
            return None;
        }
        let period = self.period_us;
        let advance = ((s_start + s_end) * math::HALF * Real::from_lit(period as i64, 0))
            .round()
            .to_i64()
            .map_or(0, |v| v.max(0) as u64);
        let mut width = period;
        let mut t_next = self.now_us + advance;
        if advance > 0 && t_next + (advance >> 1) >= self.end_us {
            let rest = self.end_us.saturating_sub(self.now_us);
            width = (period * rest / advance).max(1);
            t_next = self.end_us;
        }
        self.prev_us = self.now_us;
        self.now_us = t_next;
        self.width_us = width;
        self.scale = s_end;
        self.scale_rate = (s_end - s_start) / us_to_secs(period);
        Some(match advance {
            // Standing still: the same position
            0 => {
                self.ds = math::ZERO;
                self.last_evaluated_position_su
            }
            _ => self.sample_at(t_next),
        })
    }

    /// Checks if the segment is exhausted
    pub fn is_exhausted(&self) -> bool {
        self.exhausted
    }
}

impl<P> Iterator for SegmentSampler<'_, P>
where
    P: motion::MotionProfile,
{
    type Item = Real;

    /// Advances the iterator and returns the next micro-segment position.
    ///
    /// # Returns
    /// An `Option` containing:
    /// - The position as real
    /// - `None` if exhausted.
    #[cfg_attr(feature = "motion-in-ram", inline(never))]
    fn next(&mut self) -> Option<Real> {
        if self.exhausted {
            return None;
        }
        let mut t_next = self.now_us + self.period_us;
        // Merge a short tail (< half a period) into this window
        if t_next + (self.period_us >> 1) >= self.end_us {
            t_next = self.end_us;
        }
        self.prev_us = self.now_us;
        self.now_us = t_next;
        #[cfg(feature = "grbl-compat")]
        {
            self.width_us = t_next - self.prev_us;
        }
        Some(self.sample_at(t_next))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::motion::{Constraints, HybridMotionProfile, MotionProfile};

    fn profile(s: f32, v0: f32, v1: f32) -> HybridMotionProfile {
        HybridMotionProfile::compute(
            Real::from_f32(s),
            Real::from_f32(v0),
            Real::from_f32(v1),
            #[cfg(feature = "with-motion-chaining")]
            math::ZERO,
            #[cfg(feature = "with-motion-chaining")]
            math::ZERO,
            &Constraints {
                v_max: Real::from_f32(100.0),
                a_max: Real::from_f32(3000.0),
                j_max: Real::from_f32(150000.0),
            },
            false,
        )
        .unwrap()
    }

    /// The windows add up exactly to the (µs-rounded) duration, none is degenerate, positions are
    /// monotone and the last one is exactly the end position.
    #[test]
    fn windows_cover_the_whole_segment_exactly() {
        for &(s, v0, v1) in &[(10.0f32, 0.0f32, 0.0f32), (123.4, 5.0, 0.0), (0.05, 0.0, 0.0), (3.0, 40.0, 40.0)] {
            let p = profile(s, v0, v1);
            for period_us in [100u64, 2500, 10000, 333] {
                let mut sampler = SegmentSampler::new_us(&p, period_us);
                let mut total_us = 0u64;
                let mut last = Real::zero();
                let mut n = 0;
                while let Some(pos) = sampler.next() {
                    let w = sampler.dt_us();
                    assert!(w >= 1, "zero-width window");
                    let end_us = secs_to_us(p.end_time()).max(1);
                    if sampler.is_exhausted() {
                        assert!(w > period_us / 2 || w == end_us, "short tail must be merged: w={} period={}", w, period_us);
                    } else {
                        assert_eq!(w, period_us);
                    }
                    assert!(pos >= last, "monotone");
                    total_us += w;
                    last = pos;
                    n += 1;
                    assert!(n < 10_000_000);
                }
                assert_eq!(last, p.end_pos(), "last sample must be exactly the end position");
                assert_eq!(total_us, secs_to_us(p.end_time()).max(1));
            }
        }
    }
}
