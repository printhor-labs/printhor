//! The board: a machine simulated in a web browser, by the model of [crate::simulation], at the pace
//! of a real one (its motion limits are those of a cartesian printer, a P3Steel)
use hwa::HwiContext;
use printhor_hwa_common as hwa;

pub mod device;
pub mod mocked_peripherals;
mod types;

pub struct Contract;
impl hwa::HwiContract for Contract {
    //#region "Board specific constants"

    /// Machine name reported to hosts and displays (M115 `MACHINE_TYPE`)
    #[const_env::env_item("MACHINE_TYPE")]
    const MACHINE_TYPE: &'static str = "Browser simulator";
    const MACHINE_BOARD: &'static str = "WASM";
    const MACHINE_PROCESSOR: &'static str = "wasm32";

    #[const_env::env_item("PROCESSOR_SYS_CK_MHZ")]
    const PROCESSOR_SYS_CK_MHZ: u32 = 1_000;

    /// The target [hwa::CommChannel] for M117 (display)
    const DISPLAY_CHANNEL: hwa::CommChannel = hwa::CommChannel::Internal;

    /// The target [hwa::CommChannel] for M118 (host): the USB serial port, where the hosts of the
    /// browser are
    #[cfg(feature = "with-serial-usb")]
    const HOST_CHANNEL: hwa::CommChannel = hwa::CommChannel::SerialUsb;
    #[cfg(all(not(feature = "with-serial-usb"), feature = "with-serial-port-1"))]
    const HOST_CHANNEL: hwa::CommChannel = hwa::CommChannel::SerialPort1;
    #[cfg(not(any(feature = "with-serial-usb", feature = "with-serial-port-1")))]
    const HOST_CHANNEL: hwa::CommChannel = hwa::CommChannel::Internal;

    //#endregion

    //#region "Watchdog settings"

    #[const_env::env_item("WATCHDOG_TIMEOUT_US")]
    const WATCHDOG_TIMEOUT_US: u32 = 10_000_000;

    //#endregion

    /// The simulator drives up to four extruders (E motors and hot-ends): see `NUM_EXTRUDERS`
    #[cfg(feature = "with-e-axis")]
    const MAX_EXTRUDERS: usize = crate::simulation::MAX_EXTRUDERS;

    //#region "Memory management/tracking settings"

    #[const_env::env_item("MAX_HEAP_SIZE_BYTES")]
    const MAX_HEAP_SIZE_BYTES: usize = 0;

    #[const_env::env_item("MAX_EXPECTED_STATIC_ALLOC_BYTES")]
    const MAX_EXPECTED_STATIC_ALLOC_BYTES: usize = 32768;

    /// The memory of the module (its WebAssembly pages)
    fn heap_current_size() -> usize {
        crate::telemetry::module_memory_bytes()
    }

    //#endregion

    //#region "Feature [with-motion] settings"

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-motion")] {

            const DEFAULT_WORLD_SIZE_FU: hwa::math::TVector<hwa::math::Real> = const {
                hwa::make_vector_real!(env = "DEFAULT_WORLD_SIZE_FU", x=220.0, y=220.0, z=220.0)
            };

            const DEFAULT_WORLD_CENTER_FU: hwa::math::TVector<hwa::math::Real> = const {
                // The middle of the bed, on it: the travel goes up from there
                hwa::make_vector_real!(env = "DEFAULT_WORLD_CENTER_FU", x=110.0, y=110.0, z=0.0)
            };

            /// At most one step per tick of the step clock (40 kHz): X and Y at 80 steps/mm, Z at
            /// 400 and E at 100 reach it
            const DEFAULT_MAX_SPEED_PS: hwa::math::TVector<hwa::math::Real> = const {
                hwa::make_vector_real!(env = "DEFAULT_MAX_SPEED_PS", x=500.0, y=500.0, z=100.0, e=300.0)
            };

            const DEFAULT_MAX_ACCEL_PS: hwa::math::TVector<hwa::math::Real> = const {
                hwa::make_vector_real!(env = "DEFAULT_MAX_ACCEL_PS", x=3000.0, y=3000.0, z=500.0, e=3000.0)
            };

            const DEFAULT_MAX_JERK_PS: hwa::math::TVector<hwa::math::Real> = const {
                hwa::make_vector_real!(env = "DEFAULT_MAX_JERK_PS", x=40000.0, y=40000.0, z=20000.0, e=200000.0)
            };

            /// Default travel speed in physical units by second
            const DEFAULT_TRAVEL_SPEED_PS: hwa::math::Real = const {
                hwa::make_real!(env = "DEFAULT_TRAVEL_SPEED_PS", 300.0)
            };

            const DEFAULT_UNITS_PER_WU: hwa::math::TVector<hwa::math::Real> = const {
               hwa::make_vector_real!(env = "DEFAULT_UNITS_PER_WU", x=10.0, y=10.0, z=50.0, e=50.0)
            };

            /// Default micro-steps per axis
            const DEFAULT_MICRO_STEPS_PER_AXIS: hwa::math::TVector<u16> = const {
                hwa::make_vector!(env = "DEFAULT_MICRO_STEPS_PER_AXIS", x=8, y=8, z=8, e=2)
            };

            #[const_env::env_item("MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY")]
            const MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY: u32 = 125;

            /// The step ticker catches up with the clock of the browser by bursts (see
            /// [ticker]): a step clock as the one of the real boards, not more, so that the
            /// simulation keeps its pace on a slow computer
            #[const_env::env_item("STEP_PLANNER_CLOCK_FREQUENCY")]
            const STEP_PLANNER_CLOCK_FREQUENCY: u32 = 40_000;

            #[const_env::env_item("SEGMENT_QUEUE_SIZE")]
            const SEGMENT_QUEUE_SIZE: u8 = 40;
        }
    }

    //#endregion

    //#region Constant settings for with-hot-end feature [...]

    cfg_if::cfg_if! {
        if #[cfg(feature="with-hot-end")] {

            #[const_env::env_item("HOT_END_ADC_V_REF_DEFAULT_MV")]
            const HOT_END_ADC_V_REF_DEFAULT_MV: u16 = 3300;

            #[const_env::env_item("HOT_END_ADC_V_REF_DEFAULT_SAMPLE")]
            const HOT_END_ADC_V_REF_DEFAULT_SAMPLE: u16 = 4095;

            #[const_env::env_item("HOT_END_THERM_BETA")]
            const HOT_END_THERM_BETA: f32 = 3950.0;

            #[const_env::env_item("HOT_END_THERM_NOMINAL_RESISTANCE")]
            const HOT_END_THERM_NOMINAL_RESISTANCE: f32 = 100_000.0;

            #[const_env::env_item("HOT_END_THERM_PULL_UP_RESISTANCE")]
            const HOT_END_THERM_PULL_UP_RESISTANCE: f32 = 4700.0;
        }
    }

    //#endregion

    //#region Constant settings for with-hot-bed feature [...]

    cfg_if::cfg_if! {
        if #[cfg(feature="with-hot-bed")] {

            #[const_env::env_item("HOT_BED_ADC_V_REF_DEFAULT_MV")]
            const HOT_BED_ADC_V_REF_DEFAULT_MV: u16 = 3300;

            #[const_env::env_item("HOT_BED_ADC_V_REF_DEFAULT_SAMPLE")]
            const HOT_BED_ADC_V_REF_DEFAULT_SAMPLE: u16 = 4095;

            #[const_env::env_item("HOT_BED_THERM_BETA")]
            const HOT_BED_THERM_BETA: f32 = 3950.0;

            #[const_env::env_item("HOT_BED_THERM_NOMINAL_RESISTANCE")]
            const HOT_BED_THERM_NOMINAL_RESISTANCE: f32 = 100_000.0;

            #[const_env::env_item("HOT_BED_THERM_PULL_UP_RESISTANCE")]
            const HOT_BED_THERM_PULL_UP_RESISTANCE: f32 = 4700.0;
        }
    }

    //#endregion

    //#region Constant settings for with-chamber feature [...]

    cfg_if::cfg_if! {
        if #[cfg(feature="with-chamber")] {

            #[const_env::env_item("CHAMBER_ADC_V_REF_DEFAULT_MV")]
            const CHAMBER_ADC_V_REF_DEFAULT_MV: u16 = 3300;

            #[const_env::env_item("CHAMBER_ADC_V_REF_DEFAULT_SAMPLE")]
            const CHAMBER_ADC_V_REF_DEFAULT_SAMPLE: u16 = 4095;

            #[const_env::env_item("CHAMBER_THERM_BETA")]
            const CHAMBER_THERM_BETA: f32 = 3950.0;

            #[const_env::env_item("CHAMBER_THERM_NOMINAL_RESISTANCE")]
            const CHAMBER_THERM_NOMINAL_RESISTANCE: f32 = 100_000.0;

            #[const_env::env_item("CHAMBER_THERM_PULL_UP_RESISTANCE")]
            const CHAMBER_THERM_PULL_UP_RESISTANCE: f32 = 4700.0;
        }
    }

    //#endregion

    //#region Customization of Mutex types [...]

    type EventBusPubSubMutexType = types::EventBusPubSubMutexType;
    type WatchDogMutexStrategy = types::WatchDogMutexStrategy;

    cfg_if::cfg_if! {
        if #[cfg(any(feature = "with-motion", feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))] {
            type DeferChannelMutexType = types::DeferChannelMutexType;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-motion")] {
            type StepActuatorMutexType = types::StepActuatorMutexType;
            type MotionSignalMutexType = types::MotionSignalMutexType;
            type MotionRingBufferMutexType = types::MotionRingBufferMutexType;
            type MotionConfigMutexType = types::MotionConfigMutexType;
            type MotionStatusMutexType = types::MotionStatusMutexType;
            type MotionDriverMutexType = types::MotionDriverMutexType;
        }
    }

    //#endregion

    //#region Locking strategies for shared devices/controllers/adaptors [...]

    type EventBusMutexStrategy = types::EventBusMutexStrategy;

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-serial-usb")] {
            #[const_env::env_item("SERIAL_USB_PACKET_SIZE")]
            const SERIAL_USB_PACKET_SIZE: usize = 64;
            type SerialUsbTx = types::SerialUsbTxMutexStrategy;
            type SerialUsbRx = device::SerialUsbRx;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-serial-port-1")] {
            #[const_env::env_item("SERIAL_PORT1_BAUD_RATE")]
            const SERIAL_PORT1_BAUD_RATE: u32 = 115200;
            #[const_env::env_item("SERIAL_PORT1_RX_BUFFER_SIZE")]
            const SERIAL_PORT1_RX_BUFFER_SIZE: usize = 128;

            type SerialPort1Tx = types::SerialPort1TxMutexStrategy;
            type SerialPort1Rx = device::SerialPort1Rx;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-serial-port-2")] {
            #[const_env::env_item("SERIAL_PORT2_BAUD_RATE")]
            const SERIAL_PORT2_BAUD_RATE: u32 = 115200;
            #[const_env::env_item("SERIAL_PORT2_RX_BUFFER_SIZE")]
            const SERIAL_PORT2_RX_BUFFER_SIZE: usize = 128;

            type SerialPort2Tx = types::SerialPort2TxMutexStrategy;
            type SerialPort2Rx = device::SerialPort2Rx;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-motion")] {
            type StepActuatorMutexStrategy = types::StepActuatorMutexStrategy;
            type StepActuator = device::StepActuator;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-ps-on")] {
            type PSOnMutexStrategy = types::PSOnMutexStrategy;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-probe")] {
            type ProbePwm = types::ProbeMutexStrategy;
            type ProbePwmChannel = hwa::HwiResource<device::ProbePwmChannel>;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-hot-end")] {
            type HotEndAdc = types::HotEndAdcMutexStrategy;
            type HotEndAdcPin = hwa::HwiResource<device::HotEndAdcPin>;
            type HotEndPwm = types::HotEndPwmMutexStrategy;
            type HotEndPwmChannel = hwa::HwiResource<device::HotEndPwmChannel>;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-hot-bed")] {
            type HotBedAdc = types::HotBedAdcMutexStrategy;
            type HotBedAdcPin = hwa::HwiResource<device::HotBedAdcPin>;
            type HotBedPwm = types::HotBedPwmMutexStrategy;
            type HotBedPwmChannel = hwa::HwiResource<device::HotBedPwmChannel>;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(all(feature = "with-hot-end", multi_extruder))] {
            type ExtraHotEndAdc = types::HotEndAdcMutexStrategy;
            type ExtraHotEndAdcPin = hwa::HwiResource<device::HotEndAdcPin>;
            type ExtraHotEndPwm = types::HotEndPwmMutexStrategy;
            type ExtraHotEndPwmChannel = hwa::HwiResource<device::HotEndPwmChannel>;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-chamber")] {
            type ChamberAdc = types::ChamberAdcMutexStrategy;
            type ChamberAdcPin = hwa::HwiResource<device::ChamberAdcPin>;
            type ChamberPwm = types::ChamberPwmMutexStrategy;
            type ChamberPwmChannel = hwa::HwiResource<device::ChamberPwmChannel>;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-fan-layer")] {
            type FanLayerPwm = types::FanLayerPwmMutexStrategy;
            type FanLayerPwmChannel = hwa::HwiResource<device::FanLayerPwmChannel>;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-laser-or-spindle")] {
            type LaserPwm = types::LaserPwmMutexStrategy;
            type LaserPwmChannel = hwa::HwiResource<device::LaserPwmChannel>;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-fan-extra-1")] {
            type FanExtra1Pwm = types::FanExtra1PwmMutexStrategy;
            type FanExtra1PwmChannel = hwa::HwiResource<device::FanExtra1PwmChannel>;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-coolant")] {
            type CoolantPwm = types::CoolantPwmMutexStrategy;
            type CoolantPwmChannel = hwa::HwiResource<device::CoolantPwmChannel>;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-eeprom")] {
            type EepromMutexStrategy = types::EepromMutexStrategy;
        }
    }

    //#endregion

    /// The log lines go to the browser (see [crate::host])
    fn init_logger() {
        crate::host::init_logger();
    }

    /// Initialize the heap allocator (if needed)
    fn init_heap() {}

    // The HWI initialization
    async fn init(_spawner: embassy_executor::Spawner) -> HwiContext<Self> {
        #[allow(unused_imports)]
        use crate::simulation::{Heater, HEATER_ADC_PIN, HEATER_PWM_CHANNEL};
        #[allow(unused_imports)]
        use mocked_peripherals::MockedIOPin;

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-serial-usb")] {
                let (usb_tx_device, usb_rx_device) = device::SerialUsbDevice::new(crate::host::PORT_USB).split();
                let serial_usb_tx = hwa::make_static_async_controller!(
                    "UsbTx",
                    types::SerialUsbTxMutexStrategy,
                    usb_tx_device
                );
                let serial_usb_rx_stream = device::SerialUsbRx::new(usb_rx_device);
            }
        }

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-serial-port-1")] {
                let (serial_port_1_tx_device, serial_port_1_rx_device) = device::SerialPort1Device::new(crate::host::PORT_1).split();
                let serial_port_1_tx = hwa::make_static_async_controller!(
                    "UartPort1Tx",
                    types::SerialPort1TxMutexStrategy,
                    serial_port_1_tx_device
                );
                let serial_port_1_rx_stream = device::SerialPort1Rx::new(serial_port_1_rx_device);
            }
        }

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-serial-port-2")] {
                let (uart_port_2_tx_device, uart_port_2_rx_device) = device::SerialPort2Device::new(crate::host::PORT_2).split();
                let serial_port_2_tx = hwa::make_static_async_controller!(
                    "UartPort2Tx",
                    types::SerialPort2TxMutexStrategy,
                    uart_port_2_tx_device
                );
                let serial_port_2_rx_stream = device::SerialPort2Rx::new(uart_port_2_rx_device);
            }
        }

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-motion")] {
                let motion_pins = device::StepActuator {
                    x_enable_pin: MockedIOPin::new(4),
                    y_enable_pin: MockedIOPin::new(5),
                    z_enable_pin: MockedIOPin::new(6),
                    e_enable_pin: MockedIOPin::new(7),
                    #[cfg(feature = "with-endstops")]
                    x_endstop_pin: MockedIOPin::new(mocked_peripherals::END_STOP_PINS[0]),
                    #[cfg(feature = "with-endstops")]
                    y_endstop_pin: MockedIOPin::new(mocked_peripherals::END_STOP_PINS[1]),
                    #[cfg(feature = "with-endstops")]
                    z_endstop_pin: MockedIOPin::new(mocked_peripherals::END_STOP_PINS[2]),
                    #[cfg(feature = "with-endstops")]
                    e_endstop_pin: MockedIOPin::new(11),
                    x_step_pin: MockedIOPin::new(12),
                    y_step_pin: MockedIOPin::new(13),
                    z_step_pin: MockedIOPin::new(14),
                    e_step_pin: MockedIOPin::new(15),
                    x_dir_pin: MockedIOPin::new(16),
                    y_dir_pin: MockedIOPin::new(17),
                    z_dir_pin: MockedIOPin::new(18),
                    e_dir_pin: MockedIOPin::new(19),
                    // The extra extruders: pins 40 (step), 50 (dir), 60 (enable) and on
                    #[cfg(all(feature = "with-e-axis", multi_extruder))]
                    extra_e_step_pins: core::array::from_fn(|i| MockedIOPin::new(40 + i as u8)),
                    #[cfg(all(feature = "with-e-axis", multi_extruder))]
                    extra_e_dir_pins: core::array::from_fn(|i| MockedIOPin::new(50 + i as u8)),
                    #[cfg(all(feature = "with-e-axis", multi_extruder))]
                    extra_e_enable_pins: core::array::from_fn(|i| MockedIOPin::new(60 + i as u8)),
                    #[cfg(all(feature = "with-e-axis", multi_extruder))]
                    active_extruder: 0,
                };
            }
        }

        #[cfg(any(
            feature = "with-probe",
            feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber",
            feature = "with-fan-layer",
            feature = "with-fan-extra-1",
            feature = "with-laser-or-spindle",
            feature = "with-coolant"
        ))]
        let pwm1 = hwa::make_static_sync_controller!(
            "Pwm1Controller",
            types::Pwm1MutexStrategy,
            device::Pwm1::new(20)
        );

        #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))]
        let adc_any = hwa::make_static_async_controller!(
            "Adc1Controller",
            types::Adc1MutexStrategy,
            device::Adc1::new(0, 3300)
        );

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-probe")] {
                let probe_pwm = pwm1.clone();
                // Every output has a channel of its own in the shared PWM
                let probe_pwm_channel = hwa::HwiResource::new(crate::simulation::PROBE_PWM_CHANNEL);
            }
        }
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-hot-end")] {
                let hot_end_adc = adc_any.clone();
                let hot_end_adc_pin = hwa::HwiResource::new(MockedIOPin::new(HEATER_ADC_PIN[Heater::HotEnd as usize]));
                let hot_end_pwm = pwm1.clone();
                let hot_end_pwm_channel = hwa::HwiResource::new(HEATER_PWM_CHANNEL[Heater::HotEnd as usize]);
            }
        }
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-hot-bed")] {
                let hot_bed_adc = adc_any.clone();
                let hot_bed_adc_pin = hwa::HwiResource::new(MockedIOPin::new(HEATER_ADC_PIN[Heater::HotBed as usize]));
                let hot_bed_pwm = pwm1.clone();
                let hot_bed_pwm_channel = hwa::HwiResource::new(HEATER_PWM_CHANNEL[Heater::HotBed as usize]);
            }
        }
        cfg_if::cfg_if! {
            if #[cfg(all(feature = "with-hot-end", multi_extruder))] {
                let extra_hot_end_adc = adc_any.clone();
                let extra_hot_end_pwm = pwm1.clone();
                let extra_hot_end_pins = core::array::from_fn(|i| {
                    let heater = Heater::hot_end(i + 1) as usize;
                    (
                        hwa::HwiResource::new(MockedIOPin::new(HEATER_ADC_PIN[heater])),
                        hwa::HwiResource::new(HEATER_PWM_CHANNEL[heater]),
                    )
                });
            }
        }
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-chamber")] {
                let chamber_adc = adc_any.clone();
                let chamber_adc_pin = hwa::HwiResource::new(MockedIOPin::new(HEATER_ADC_PIN[Heater::Chamber as usize]));
                let chamber_pwm = pwm1.clone();
                let chamber_pwm_channel = hwa::HwiResource::new(HEATER_PWM_CHANNEL[Heater::Chamber as usize]);
            }
        }
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-fan-layer")] {
                let fan_layer_pwm = pwm1.clone();
                let fan_layer_pwm_channel = hwa::HwiResource::new(3u8);
            }
        }
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-laser-or-spindle")] {
                let laser_pwm = pwm1.clone();
                let laser_pwm_channel = hwa::HwiResource::new(4u8);
            }
        }
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-fan-extra-1")] {
                let fan_extra1_pwm = pwm1.clone();
                let fan_extra1_pwm_channel = hwa::HwiResource::new(5u8);
            }
        }
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-coolant")] {
                let coolant_pwm = pwm1.clone();
                let coolant_pwm_channel = hwa::HwiResource::new(6u8);
            }
        }

        hwa::HwiContext {
            sys_watch_dog: hwa::make_static_async_controller!(
                "WatchDogController",
                types::WatchDogMutexStrategy,
                device::WatchDog::new(Self::WATCHDOG_TIMEOUT_US)
            ),
            #[cfg(feature = "with-serial-usb")]
            serial_usb_tx,
            #[cfg(feature = "with-serial-usb")]
            serial_usb_rx_stream,
            #[cfg(feature = "with-serial-port-1")]
            serial_port_1_tx,
            #[cfg(feature = "with-serial-port-1")]
            serial_port_1_rx_stream,
            #[cfg(feature = "with-serial-port-2")]
            serial_port_2_tx,
            #[cfg(feature = "with-serial-port-2")]
            serial_port_2_rx_stream,
            #[cfg(feature = "with-ps-on")]
            ps_on: hwa::make_static_sync_controller!(
                "PSOnController",
                types::PSOnMutexStrategy,
                device::PsOnPin::new(21)
            ),
            #[cfg(feature = "with-motion")]
            motion_pins,
            #[cfg(feature = "with-probe")]
            probe_pwm,
            #[cfg(feature = "with-probe")]
            probe_pwm_channel,
            #[cfg(feature = "with-laser-or-spindle")]
            laser_pwm,
            #[cfg(feature = "with-laser-or-spindle")]
            laser_pwm_channel,
            #[cfg(feature = "with-coolant")]
            coolant_pwm,
            #[cfg(feature = "with-coolant")]
            coolant_pwm_channel,
            #[cfg(feature = "with-fan-extra-1")]
            fan_extra1_pwm,
            #[cfg(feature = "with-fan-extra-1")]
            fan_extra1_pwm_channel,
            #[cfg(feature = "with-hot-end")]
            hot_end_adc,
            #[cfg(feature = "with-hot-end")]
            hot_end_adc_pin,
            #[cfg(feature = "with-hot-end")]
            hot_end_pwm,
            #[cfg(feature = "with-hot-end")]
            hot_end_pwm_channel,
            #[cfg(feature = "with-hot-bed")]
            hot_bed_adc,
            #[cfg(feature = "with-hot-bed")]
            hot_bed_adc_pin,
            #[cfg(feature = "with-hot-bed")]
            hot_bed_pwm,
            #[cfg(feature = "with-hot-bed")]
            hot_bed_pwm_channel,
            #[cfg(all(feature = "with-hot-end", multi_extruder))]
            extra_hot_end_adc,
            #[cfg(all(feature = "with-hot-end", multi_extruder))]
            extra_hot_end_pwm,
            #[cfg(all(feature = "with-hot-end", multi_extruder))]
            extra_hot_end_pins,
            #[cfg(feature = "with-chamber")]
            chamber_adc,
            #[cfg(feature = "with-chamber")]
            chamber_adc_pin,
            #[cfg(feature = "with-chamber")]
            chamber_pwm,
            #[cfg(feature = "with-chamber")]
            chamber_pwm_channel,
            #[cfg(feature = "with-fan-layer")]
            fan_layer_pwm,
            #[cfg(feature = "with-fan-layer")]
            fan_layer_pwm_channel,
            #[cfg(feature = "with-eeprom")]
            eeprom: hwa::make_static_async_controller!(
                "Eeprom",
                types::EepromMutexStrategy,
                device::Eeprom::new()
            ),
        }
    }

    /// Restarts the board: the browser instantiates the module again (a fresh memory, as a reset
    /// of the MCU)
    fn sys_reset() {
        hwa::info!("Restarting the simulated board");
        crate::host::reset(false);
    }

    /// Stops the board: the browser drops the module
    fn sys_stop() {
        hwa::info!("Stopping the simulated board");
        crate::host::reset(true);
    }

    fn interrupt_free<F, R>(f: F) -> R
    where
        F: FnOnce() -> R
    {
        f()
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-motion")] {
            fn setup_ticker() {
                ticker::setup();
            }

            /// Also from the step ticker itself (see [Self::TICKER_STOPS_WHEN_IDLE]): no logging
            fn pause_ticker() {
                ticker::pause();
            }

            /// Also from a critical section (see [Self::TICKER_STOPS_WHEN_IDLE]): no logging
            fn resume_ticker() {
                ticker::resume();
            }

            /// As the boards that do it: no tick while the machine waits
            const TICKER_STOPS_WHEN_IDLE: bool = true;
        }
    }
}

/// The step ticker: the interrupt of a real board, here a task that runs the ticks the clock of the
/// browser went through since its last run, by bursts (a burst every millisecond at most, the
/// pace of the timers of the browser). The step pins and the simulated machine see every tick, in
/// order; the browser sees the motion at its frame rate
#[cfg(feature = "with-motion")]
pub mod ticker {
    use core::sync::atomic::{AtomicBool, AtomicU64, Ordering};
    use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
    use embassy_sync::signal::Signal;
    use hwa::HwiContract;
    use printhor_hwa_common as hwa;

    /// The ticker runs
    static RUNNING: AtomicBool = AtomicBool::new(false);
    /// The ticker was resumed: its task waits for it while paused
    static RESUMED: Signal<CriticalSectionRawMutex, ()> = Signal::new();
    /// The ticks run since the start
    static TICKS: AtomicU64 = AtomicU64::new(0);
    /// The most ticks of a burst: a browser that stalled (a tab in the background) does not make
    /// the simulation run seconds of steps at once
    const MAX_BURST_US: u64 = 50_000;

    unsafe extern "Rust" {
        fn do_tick();
    }

    /// Whether the ticker runs, and the ticks run since the start
    pub fn status() -> (bool, u64) {
        (RUNNING.load(Ordering::Relaxed), TICKS.load(Ordering::Relaxed))
    }

    pub(crate) fn setup() {
        hwa::info!("[task_stepper_ticker] starting");
        let spawned = crate::host::spawner().map(|spawner| match task_ticker() {
            Ok(token) => {
                spawner.spawn(token);
                true
            }
            Err(_) => false,
        });
        if spawned != Some(true) {
            hwa::raise_init_failure("step ticker (its task)");
        }
    }

    pub(crate) fn pause() {
        RUNNING.store(false, Ordering::Relaxed);
    }

    pub(crate) fn resume() {
        RUNNING.store(true, Ordering::Relaxed);
        RESUMED.signal(());
    }

    #[embassy_executor::task]
    async fn task_ticker() {
        let frequency = crate::Contract::STEP_PLANNER_CLOCK_FREQUENCY as u64;
        // The clock (µs) up to which the ticks were run
        let mut done_us = crate::host::now_us();
        loop {
            if !RUNNING.load(Ordering::Relaxed) {
                RESUMED.wait().await;
                done_us = crate::host::now_us();
                continue;
            }
            let now_us = crate::host::now_us();
            let elapsed_us = now_us.saturating_sub(done_us).min(MAX_BURST_US);
            let ticks = elapsed_us * frequency / 1_000_000;
            for _ in 0..ticks {
                if !RUNNING.load(Ordering::Relaxed) {
                    break;
                }
                // SAFETY: the step interrupt of the firmware, run as on the other boards (one at
                // a time, never reentered)
                unsafe { do_tick() };
                TICKS.fetch_add(1, Ordering::Relaxed);
            }
            // The clock the run ticks reached (the rest of a tick waits for the next burst)
            done_us = match elapsed_us < MAX_BURST_US {
                true => done_us + ticks * 1_000_000 / frequency,
                false => now_us,
            };
            embassy_time::Timer::after_micros(1_000).await;
        }
    }
}
