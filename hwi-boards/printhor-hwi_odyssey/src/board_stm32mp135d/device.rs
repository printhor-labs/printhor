//! Device types of the ODYSSEY-STM32MP135D
#[allow(unused)]
use embassy_stm32mp13::{gpio, peripherals, timer};
#[allow(unused)]
use printhor_hwa_common as hwa;

pub type Watchdog = embassy_stm32mp13::wdg::IndependentWatchdog<'static, peripherals::IWDG1>;

cfg_if::cfg_if! {
    if #[cfg(feature = "with-serial-usb")] {
        pub type SerialUsbDriver = embassy_stm32mp13::usb::Driver<'static, peripherals::USB_OTG_HS>;
        pub use super::io::serial_usb::*;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-serial-port-1")] {
        /// The debug header (J11)
        pub type SerialPort1Tx = hwa::SerialTxWrapper<embassy_stm32mp13::usart::UartTx<'static, embassy_stm32mp13::mode::Async>>;
        pub type SerialPort1Rx = super::io::UartInputStream;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-serial-port-2")] {
        /// The UART of the 40-pin header
        pub type SerialPort2Tx = hwa::SerialTxWrapper<embassy_stm32mp13::usart::UartTx<'static, embassy_stm32mp13::mode::Async>>;
        pub type SerialPort2Rx = super::io::UartInputStream;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-eeprom")] {
        /// On-board AT24C256 (32 KB, pages of 64 bytes) on I2C1 (PB8: SCL, PE8: SDA)
        pub type Eeprom = hwa::eeprom::I2cEeprom24x<embassy_stm32mp13::i2c::I2c<'static, embassy_stm32mp13::mode::Async>, 32768, 64>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-motion")] {
        /// The step/dir drivers and the end-stops on the 40-pin header (see README.md)
        pub struct StepActuator {
            pub all_enable_pin: gpio::Output<'static>,

            #[cfg(all(feature = "with-endstops", feature = "with-x-axis"))]
            pub x_endstop_pin: gpio::Input<'static>,
            #[cfg(all(feature = "with-endstops", feature = "with-y-axis"))]
            pub y_endstop_pin: gpio::Input<'static>,
            #[cfg(all(feature = "with-endstops", feature = "with-z-axis"))]
            pub z_endstop_pin: gpio::Input<'static>,

            #[cfg(feature = "with-x-axis")]
            pub x_step_pin: gpio::Output<'static>,
            #[cfg(feature = "with-y-axis")]
            pub y_step_pin: gpio::Output<'static>,
            #[cfg(feature = "with-z-axis")]
            pub z_step_pin: gpio::Output<'static>,
            #[cfg(feature = "with-e-axis")]
            pub e_step_pin: gpio::Output<'static>,

            #[cfg(feature = "with-x-axis")]
            pub x_dir_pin: gpio::Output<'static>,
            #[cfg(feature = "with-y-axis")]
            pub y_dir_pin: gpio::Output<'static>,
            #[cfg(feature = "with-z-axis")]
            pub z_dir_pin: gpio::Output<'static>,
            #[cfg(feature = "with-e-axis")]
            pub e_dir_pin: gpio::Output<'static>,
        }

        impl StepActuator {
            /// Applies `f` to the step pin of every motor of `channels`
            #[inline(always)]
            fn for_each_step_pin(&mut self, channels: hwa::CoordSel, f: impl Fn(&mut gpio::Output<'static>)) {
                #[cfg(feature = "with-x-axis")]
                if channels.contains(hwa::CoordSel::X) {
                    f(&mut self.x_step_pin);
                }
                #[cfg(feature = "with-y-axis")]
                if channels.contains(hwa::CoordSel::Y) {
                    f(&mut self.y_step_pin);
                }
                #[cfg(feature = "with-z-axis")]
                if channels.contains(hwa::CoordSel::Z) {
                    f(&mut self.z_step_pin);
                }
                #[cfg(feature = "with-e-axis")]
                if channels.contains(hwa::CoordSel::E) {
                    f(&mut self.e_step_pin);
                }
            }
        }

        impl hwa::traits::StepActuatorTrait for StepActuator {
            /// One enable for every driver, active low
            fn set_enabled(&mut self, _channels: hwa::CoordSel, enabled: bool) {
                self.all_enable_pin.set_level((!enabled).into());
            }
            fn set_forward_direction(&mut self, channels: hwa::CoordSel, mask: hwa::CoordSel) {
                #[cfg(feature = "with-x-axis")]
                if mask.contains(hwa::CoordSel::X) {
                    self.x_dir_pin.set_level(channels.contains(hwa::CoordSel::X).into());
                }
                #[cfg(feature = "with-y-axis")]
                if mask.contains(hwa::CoordSel::Y) {
                    self.y_dir_pin.set_level(channels.contains(hwa::CoordSel::Y).into());
                }
                #[cfg(feature = "with-z-axis")]
                if mask.contains(hwa::CoordSel::Z) {
                    self.z_dir_pin.set_level(channels.contains(hwa::CoordSel::Z).into());
                }
                #[cfg(feature = "with-e-axis")]
                if mask.contains(hwa::CoordSel::E) {
                    self.e_dir_pin.set_level(channels.contains(hwa::CoordSel::E).into());
                }
                let _ = (channels, mask);
            }
            #[inline]
            fn step_toggle(&mut self, channels: hwa::CoordSel) {
                self.for_each_step_pin(channels, |pin| pin.toggle())
            }
            #[inline]
            fn step_high(&mut self, channels: hwa::CoordSel) {
                self.for_each_step_pin(channels, |pin| pin.set_high())
            }
            #[inline]
            fn step_low(&mut self, channels: hwa::CoordSel) {
                self.for_each_step_pin(channels, |pin| pin.set_low())
            }
            #[cfg(feature = "with-endstops")]
            fn endstop_triggered(&mut self, channels: hwa::CoordSel) -> bool {
                #[allow(unused_mut)]
                let mut triggered = false;
                #[cfg(feature = "with-x-axis")]
                if channels.contains(hwa::CoordSel::X) {
                    triggered |= self.x_endstop_pin.is_high();
                }
                #[cfg(feature = "with-y-axis")]
                if channels.contains(hwa::CoordSel::Y) {
                    triggered |= self.y_endstop_pin.is_high();
                }
                #[cfg(feature = "with-z-axis")]
                if channels.contains(hwa::CoordSel::Z) {
                    triggered |= self.z_endstop_pin.is_high();
                }
                let _ = channels;
                triggered
            }
        }
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-ps-on")] {
        pub type PsOnPin = gpio::Output<'static>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(any(feature = "with-fan-layer", feature = "with-fan-extra-1"))] {
        /// The fans: TIM2 CH3 (layer) and CH4 (extra)
        pub type PwmFans = timer::simple_pwm::SimplePwm<'static, peripherals::TIM2>;
        pub type FanPwmChannel = timer::Channel;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-laser-or-spindle")] {
        pub type PwmLaser = timer::simple_pwm::SimplePwm<'static, peripherals::TIM1>;
        pub type PwmLaserChannel = timer::Channel;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-probe")] {
        pub type PwmProbe = timer::simple_pwm::SimplePwm<'static, peripherals::TIM4>;
        pub type PwmProbeChannel = timer::Channel;
    }
}

cfg_if::cfg_if! {
    if #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed"))] {
        pub type HotEndHotBedAdc = super::io::adc::AdcWrapper;
        pub type HotEndHotBedAdcPin = embassy_stm32mp13::adc::AnyAdcChannel<'static, peripherals::ADC1>;
        /// The heaters: TIM3 CH4 (hot-end) and CH1 (bed)
        pub type HotEndHotBedPwm = timer::simple_pwm::SimplePwm<'static, peripherals::TIM3>;
        pub type HeaterPwmChannel = timer::Channel;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-coolant")] {
        pub type PwmCoolant = super::io::OnOffPwm;
        pub type CoolantPwmChannel = ();
    }
}
