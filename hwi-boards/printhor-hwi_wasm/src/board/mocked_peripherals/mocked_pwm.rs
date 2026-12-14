//! The PWM of the board: one timer whose channels drive the heaters, fans, laser, coolant and probe
//! servo (the channels of the board setup). The duty of every channel feeds the simulation (the
//! heaters) and the telemetry
#[allow(unused)]
use printhor_hwa_common as hwa;
use std::sync::Mutex;

/// The channels of the PWM
pub const NUM_PWM_CHANNELS: usize = 16;

/// The maximum duty (100 %)
#[allow(unused)]
const MAX_DUTY: u32 = 16384;

/// The duty of every channel, and whether the firmware enabled it
static DUTY: Mutex<[(u32, bool); NUM_PWM_CHANNELS]> = Mutex::new([(0, false); NUM_PWM_CHANNELS]);

#[allow(unused)]
fn duty() -> std::sync::MutexGuard<'static, [(u32, bool); NUM_PWM_CHANNELS]> {
    DUTY.lock().unwrap_or_else(std::sync::PoisonError::into_inner)
}

/// The power of every channel the firmware used (0 to 1): `(channel, power)`
pub fn pwm_powers() -> Vec<(u8, f32)> {
    duty()
        .iter()
        .enumerate()
        .filter(|(_, (_, used))| *used)
        .map(|(channel, (duty, _))| (channel as u8, *duty as f32 / MAX_DUTY as f32))
        .collect()
}

#[cfg(any(
    feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber",
    feature = "with-fan-layer", feature = "with-fan-extra-1", feature = "with-coolant",
    feature = "with-laser-or-spindle", feature = "with-probe"
))]
pub struct MockedPwm {
    #[allow(unused)]
    p: super::MockedIOPin,
}

#[cfg(any(
    feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber",
    feature = "with-fan-layer", feature = "with-fan-extra-1", feature = "with-coolant",
    feature = "with-laser-or-spindle", feature = "with-probe"
))]
impl MockedPwm {
    #[allow(unused)]
    pub(crate) fn new(id: u8) -> Self {
        Self { p: super::MockedIOPin::new(id) }
    }

    fn store(channel: u8, value: u32) {
        if let Some(slot) = duty().get_mut(channel as usize) {
            *slot = (value, true);
        }
        crate::simulation::set_pwm_power(channel, value as f32 / MAX_DUTY as f32);
    }
}

#[cfg(any(
    feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber",
    feature = "with-fan-layer", feature = "with-fan-extra-1", feature = "with-coolant",
    feature = "with-laser-or-spindle", feature = "with-probe"
))]
impl hwa::traits::Pwm for MockedPwm {
    type Channel = u8;
    type Time = u16;
    type Duty = u32;
    fn disable(&mut self, channel: <Self as hwa::traits::Pwm>::Channel) {
        Self::store(channel, 0);
    }
    fn enable(&mut self, channel: <Self as hwa::traits::Pwm>::Channel) {
        if let Some(slot) = duty().get_mut(channel as usize) {
            slot.1 = true;
        }
    }
    fn get_period(&self) -> <Self as hwa::traits::Pwm>::Time {
        0u16
    }
    fn get_duty(&self, channel: <Self as hwa::traits::Pwm>::Channel) -> <Self as hwa::traits::Pwm>::Duty {
        duty().get(channel as usize).map(|(d, _)| *d).unwrap_or(0)
    }
    fn get_max_duty(&self) -> <Self as hwa::traits::Pwm>::Duty {
        MAX_DUTY
    }
    fn set_duty(&mut self, channel: <Self as hwa::traits::Pwm>::Channel, duty: <Self as hwa::traits::Pwm>::Duty) {
        Self::store(channel, duty.min(MAX_DUTY));
    }
    fn set_period<P>(&mut self, _: P)
    where
        P: Into<u16>,
    {
    }
}
