//! Hardware interface of the Seeed ODYSSEY-STM32MP135D (STM32MP135D, Cortex-A7 at 1 GHz, 512 MB of
//! DDR3L), without an operating system: see README.md

use printhor_hwa_common as hwa;
use hwa::HwiContract;
use embassy_stm32mp13 as hal;

mod device;
mod types;
#[cfg(feature = "step-engine-dma")]
mod step_engine;

pub(crate) mod io;

#[cfg(feature = "with-motion-broadcast")]
compile_error!("Odyssey: `with-motion-broadcast` is not implemented on this board");
#[cfg(feature = "with-spi")]
compile_error!("Odyssey: `with-spi` is only for an SD card on that bus, and that of this board is on the SDMMC1 (`sd-card-uses-sdio`)");
#[cfg(feature = "with-i2c")]
compile_error!("Odyssey: `with-i2c` is only for the motion broadcast, not implemented on this board (the EEPROM only needs `with-eeprom`)");
#[cfg(all(feature = "with-trinamic", feature = "with-serial-port-2"))]
compile_error!("Odyssey: `with-trinamic` and `with-serial-port-2` are the same UART (USART2, pin 8 of the header)");
#[cfg(any(feature = "with-motion-delta-kinematics", feature = "with-motion-anthropomorphic-kinematics"))]
compile_error!("Odyssey: only the cartesian and the Core-XY kinematics are implemented on this board");
#[cfg(any(feature = "with-a-axis", feature = "with-b-axis", feature = "with-c-axis", feature = "with-i-axis", feature = "with-j-axis", feature = "with-k-axis", feature = "with-u-axis", feature = "with-v-axis", feature = "with-w-axis"))]
compile_error!("Odyssey: the pinout of this board has the X, Y, Z and E motors only");
#[cfg(feature = "with-defmt")]
compile_error!("Odyssey: `with-defmt` needs a debug probe and the SWD of this board is on test pads only");
#[cfg(all(feature = "with-sd-card", not(feature = "sd-card-uses-sdio")))]
compile_error!("Odyssey: its SD card is on the SDMMC1: enable `sd-card-uses-sdio`");

#[global_allocator]
static HEAP: embedded_alloc::LlffHeap = embedded_alloc::LlffHeap::empty();

/// The channel of the M117 messages (the display): `serial-usb`, `serial-port-1`, `serial-port-2` or
/// `internal` (no port). Overridable at build time with the `DISPLAY_CHANNEL` environment variable
#[const_env::env_item("DISPLAY_CHANNEL")]
const DISPLAY_CHANNEL: &str = "internal";

/// The channel of the M118 messages (the host): `serial-usb`, `serial-port-1`, `serial-port-2` or
/// `internal` (no port). Overridable at build time with the `HOST_CHANNEL` environment variable
#[cfg(feature = "with-serial-usb")]
#[const_env::env_item("HOST_CHANNEL")]
const HOST_CHANNEL: &str = "serial-usb";
/// The channel of the M118 messages (the host): `serial-usb`, `serial-port-1`, `serial-port-2` or
/// `internal` (no port). Overridable at build time with the `HOST_CHANNEL` environment variable
#[cfg(not(feature = "with-serial-usb"))]
#[const_env::env_item("HOST_CHANNEL")]
const HOST_CHANNEL: &str = "internal";

/// The clock of the SD card once identified. 25 MHz at the most: the default speed of the cards
#[cfg(feature = "with-sd-card")]
#[const_env::env_item("SDIO_FREQUENCY")]
const SDIO_FREQUENCY: u32 = 25_000_000;

/// The PWM of the heaters. Their MOSFET board sets how fast it can be
#[cfg(any(feature = "with-hot-end", feature = "with-hot-bed"))]
#[const_env::env_item("HEATER_PWM_FREQUENCY")]
const HEATER_PWM_FREQUENCY: u32 = 1_000;

/// The clock of the MPU, as the first stage boot loader sets it (`hal::boot::init_clocks`)
const MPU_HZ: u32 = 1_000_000_000;
/// The clock of the timers of the APB1, one of them the step ticker, set there too
#[cfg(feature = "with-motion")]
const TIMER_HZ: u32 = 208_000_000;

/// The step ticker: TIM5, 32 bits, with nothing else on it
#[cfg(feature = "with-motion")]
#[inline(always)]
fn ticker() -> hal::timer::tick::TickTimer<hal::peripherals::TIM5> {
    // SAFETY: created by the init of the board, before anything uses it
    unsafe { hal::timer::tick::TickTimer::steal() }
}

/// The interrupt of the step engine, at the level of the step ticker (which only runs while the engine is
/// stopped): neither interrupts the other
#[cfg(feature = "with-motion")]
const STEP_PRIORITY: hal::interrupt::Priority = hal::interrupt::Priority::P2;
/// The executor of the motion: under every interrupt that answers to a peripheral, and over the main
/// executor
#[cfg(feature = "with-motion-core")]
const MOTION_PRIORITY: hal::interrupt::Priority = hal::interrupt::Priority::P12;
/// Its interrupt
#[cfg(feature = "with-motion-core")]
static MOTION_EXECUTOR: hal::executor::InterruptExecutor = hal::executor::InterruptExecutor::new();

/// Cycles of the ticker as cycles of the MPU, the unit of the contract (16.16 fixed point)
#[cfg(feature = "with-motion")]
#[inline(always)]
const fn to_mpu_cycles(cycles: u32) -> u32 {
    const RATIO: u64 = ((MPU_HZ as u64) << 16) / TIMER_HZ as u64;
    ((cycles as u64 * RATIO + (1 << 15)) >> 16) as u32
}

pub struct Contract;
impl HwiContract for Contract {
    /// The target [hwa::CommChannel] for M117 (display): the `DISPLAY_CHANNEL` build parameter
    const DISPLAY_CHANNEL: hwa::CommChannel = hwa::CommChannel::from_name(DISPLAY_CHANNEL);
    /// The target [hwa::CommChannel] for M118 (host): the `HOST_CHANNEL` build parameter
    const HOST_CHANNEL: hwa::CommChannel = hwa::CommChannel::from_name(HOST_CHANNEL);

    //#region "Board specific constants"

    /// Machine name reported to hosts and displays (M115 `MACHINE_TYPE`). Overridable at build
    /// time with the `MACHINE_TYPE` environment variable (see `.cargo/config.toml`)
    #[const_env::env_item("MACHINE_TYPE")]
    const MACHINE_TYPE: &'static str = "ODYSSEY";
    const MACHINE_BOARD: &'static str = "ODYSSEY-STM32MP135D";
    /// ARM Cortex-A7 (NEON, VFPv4) at 1 GHz, 512 MB of DDR3L
    const MACHINE_PROCESSOR: &'static str = "STM32MP135D";
    const PROCESSOR_SYS_CK_MHZ: u32 = MPU_HZ;

    //#endregion

    //#region "Watchdog settings"

    #[const_env::env_item("WATCHDOG_TIMEOUT_US")]
    const WATCHDOG_TIMEOUT_US: u32 = 10_000_000;

    //#endregion

    //#region "Memory management/tracking settings"

    #[const_env::env_item("MAX_HEAP_SIZE_BYTES")]
    const MAX_HEAP_SIZE_BYTES: usize = 65536;

    #[const_env::env_item("MAX_EXPECTED_STATIC_ALLOC_BYTES")]
    const MAX_EXPECTED_STATIC_ALLOC_BYTES: usize = 65536;

    fn heap_current_size() -> usize {
        HEAP.used()
    }

    //#endregion

    //#region "Feature [with-motion] settings"

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-motion")] {
            // The defaults are those of a P3Steel, as `firmwares/P3Steel-skr_mini_e3_v3.conf`

            const DEFAULT_WORLD_SIZE_FU: hwa::math::TVector<hwa::math::Real> = const {
                hwa::make_vector_real!(env = "DEFAULT_WORLD_SIZE_FU", x=220.0, y=220.0, z=220.0)
            };

            const DEFAULT_WORLD_CENTER_FU: hwa::math::TVector<hwa::math::Real> = const {
                hwa::make_vector_real!(env = "DEFAULT_WORLD_CENTER_FU", x=110.0, y=110.0, z=110.0)
            };

            /// The bed origin is 18.2 mm (X) and 21 mm (Y) from the end-stops
            const DEFAULT_WORLD_ORIGIN_WU: hwa::math::TVector<hwa::math::Real> = const {
                hwa::make_vector_real!(env = "DEFAULT_WORLD_ORIGIN_WU", x=-18.2, y=-21.0, z=-20.0)
            };

            /// The BLTouch relative to the nozzle, as Marlin's `NOZZLE_TO_PROBE_OFFSET`
            #[cfg(feature = "with-probe")]
            const DEFAULT_PROBE_OFFSET_FU: hwa::math::TVector<hwa::math::Real> = const {
                hwa::make_vector_real!(env = "DEFAULT_PROBE_OFFSET_FU", x=33.0, y=-4.0, z=-4.8)
            };

            #[cfg(feature = "with-probe")]
            const DEFAULT_Z_PROBE_POINT_FU: hwa::math::TVector<hwa::math::Real> = const {
                hwa::make_vector_real!(env = "DEFAULT_Z_PROBE_POINT_FU", x=110.0, y=110.0)
            };

            /// As Marlin's `HOMING_FEEDRATE_MM_M`; the slow approaches a quarter
            const HOMING_FEED_RATE_PS: hwa::math::TVector<hwa::math::Real> = const {
                hwa::make_vector_real!(env = "HOMING_FEED_RATE_PS", x=51.0, y=51.0, z=5.0)
            };

            /// Z has two motors on one driver, on leadscrews of 4 mm lead: faster, one of them skips steps
            const DEFAULT_MAX_SPEED_PS: hwa::math::TVector<hwa::math::Real> = const {
                hwa::make_vector_real!(env = "DEFAULT_MAX_SPEED_PS", x=500.0, y=500.0, z=12.0, e=300.0)
            };

            const DEFAULT_MAX_ACCEL_PS: hwa::math::TVector<hwa::math::Real> = const {
                hwa::make_vector_real!(env = "DEFAULT_MAX_ACCEL_PS", x=3000.0, y=3000.0, z=200.0, e=3000.0)
            };

            const DEFAULT_MAX_JERK_PS: hwa::math::TVector<hwa::math::Real> = const {
                hwa::make_vector_real!(env = "DEFAULT_MAX_JERK_PS", x=40000.0, y=40000.0, z=20000.0, e=200000.0)
            };

            const DEFAULT_TRAVEL_SPEED_PS: hwa::math::Real = const {
                hwa::make_real!(env = "DEFAULT_TRAVEL_SPEED_PS", 300.0)
            };

            const DEFAULT_CORNER_SPEED_CHANGE_PS: hwa::math::Real = const {
                hwa::make_real!(env = "DEFAULT_CORNER_SPEED_CHANGE_PS", 7.0)
            };

            /// Full steps per mm (independent of the micro-stepping)
            const DEFAULT_UNITS_PER_WU: hwa::math::TVector<hwa::math::Real> = const {
                hwa::make_vector_real!(env = "DEFAULT_UNITS_PER_WU", x=10.0, y=10.0, z=50.0, e=50.0)
            };

            const DEFAULT_MICRO_STEPS_PER_AXIS: hwa::math::TVector<u16> = const {
                hwa::make_vector!(env = "DEFAULT_MICRO_STEPS_PER_AXIS", x=8, y=8, z=8, e=2)
            };

            /// The optimum measured for this frame (Odyssey_perf.md): the moves start and stop at
            /// `2 × frequency / steps per mm` (6.25 mm/s on X and Y, half of what 500 Hz gives)
            /// and follow the profile as closely as at 500 Hz
            #[const_env::env_item("MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY")]
            const MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY: u32 = 250;

            /// The optimum measured (Odyssey_perf.md). A divisor of the 208 MHz of the timers. The
            /// step engine takes up to 250 kHz with its pulses of 2 µs, without any margin there
            #[const_env::env_item("STEP_PLANNER_CLOCK_FREQUENCY")]
            const STEP_PLANNER_CLOCK_FREQUENCY: u32 = 200_000;

            #[const_env::env_item("SEGMENT_QUEUE_SIZE")]
            const SEGMENT_QUEUE_SIZE: u8 = 10;
        }
    }

    //#endregion

    //#region "Constant settings for with-hot-end and with-hot-bed"

    cfg_if::cfg_if! {
        if #[cfg(feature="with-hot-end")] {

            #[const_env::env_item("HOT_END_ADC_V_REF_DEFAULT_MV")]
            const HOT_END_ADC_V_REF_DEFAULT_MV: u16 = 1800;

            #[const_env::env_item("HOT_END_ADC_V_REF_DEFAULT_SAMPLE")]
            const HOT_END_ADC_V_REF_DEFAULT_SAMPLE: u16 = 4095;

            #[const_env::env_item("HOT_END_THERM_BETA")]
            const HOT_END_THERM_BETA: f32 = 3950.0;

            #[const_env::env_item("HOT_END_THERM_NOMINAL_RESISTANCE")]
            const HOT_END_THERM_NOMINAL_RESISTANCE: f32 = 100000.0;

            /// The network of README.md, 8.2 kohm to 3.3 V and 10 kohm to ground: what the thermistor
            /// sees is 4505 ohm to 1.8 V, the full scale of the ADC of this board
            #[const_env::env_item("HOT_END_THERM_PULL_UP_RESISTANCE")]
            const HOT_END_THERM_PULL_UP_RESISTANCE: f32 = 4505.0;
        }
    }
    cfg_if::cfg_if! {
        if #[cfg(feature="with-hot-bed")] {

            #[const_env::env_item("HOT_BED_ADC_V_REF_DEFAULT_MV")]
            const HOT_BED_ADC_V_REF_DEFAULT_MV: u16 = 1800;

            #[const_env::env_item("HOT_BED_ADC_V_REF_DEFAULT_SAMPLE")]
            const HOT_BED_ADC_V_REF_DEFAULT_SAMPLE: u16 = 4095;

            #[const_env::env_item("HOT_BED_THERM_BETA")]
            const HOT_BED_THERM_BETA: f32 = 3950.0;

            #[const_env::env_item("HOT_BED_THERM_NOMINAL_RESISTANCE")]
            const HOT_BED_THERM_NOMINAL_RESISTANCE: f32 = 100000.0;

            /// As the hot-end
            #[const_env::env_item("HOT_BED_THERM_PULL_UP_RESISTANCE")]
            const HOT_BED_THERM_PULL_UP_RESISTANCE: f32 = 4505.0;
        }
    }

    //#endregion

    //#region Customization of Mutex types [...]

    type EventBusPubSubMutexType = types::EventBusPubSubMutexType;
    type WatchDogMutexStrategy = types::WatchDogMutexStrategy;

    cfg_if::cfg_if! {
        if #[cfg(any(feature = "with-motion", feature = "with-hot-end", feature = "with-hot-bed"))] {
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
            /// The packets of a bulk endpoint at high speed
            const SERIAL_USB_PACKET_SIZE: usize = 512;

            type SerialUsbTx = types::SerialUsbTxMutexStrategy;
            type SerialUsbRx = device::SerialUsbInputStream;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-serial-port-1")] {

            #[const_env::env_item("SERIAL_PORT1_BAUD_RATE")]
            const SERIAL_PORT1_BAUD_RATE: u32 = 115200;
            #[const_env::env_item("SERIAL_PORT1_RX_BUFFER_SIZE")]
            const SERIAL_PORT1_RX_BUFFER_SIZE: usize = 4096;

            type SerialPort1Tx = types::SerialPort1TxMutexStrategy;
            type SerialPort1Rx = device::SerialPort1Rx;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-serial-port-2")] {
            #[const_env::env_item("SERIAL_PORT2_BAUD_RATE")]
            const SERIAL_PORT2_BAUD_RATE: u32 = 115200;
            #[const_env::env_item("SERIAL_PORT2_RX_BUFFER_SIZE")]
            const SERIAL_PORT2_RX_BUFFER_SIZE: usize = 4096;

            type SerialPort2Tx = types::SerialPort2TxMutexStrategy;
            type SerialPort2Rx = device::SerialPort2Rx;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-motion")] {
            type StepActuatorMutexStrategy = types::StepActuatorMuxtexStrategy;
            type StepActuator = device::StepActuator;
        }
    }

    /// TIM8 and the DMA streams writing the ports (see [step_engine])
    #[cfg(feature = "step-engine-dma")]
    type StepEngine = step_engine::OdysseyStepEngine;

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-trinamic")] {
            #[const_env::env_item("TRINAMIC_UART_BAUD_RATE")]
            const TRINAMIC_UART_BAUD_RATE: u32 = 115200;
            type TrinamicUartDevice = types::TrinamicUartDevice;

            /// That of the usual TMC2209 modules (0R11), as Marlin's `X_RSENSE`
            #[const_env::env_item("TRINAMIC_RSENSE_OHMS")]
            const TRINAMIC_RSENSE_OHMS: f32 = 0.11;

            /// The currents of the motors of the P3Steel, mA RMS (Marlin's `X_CURRENT` to `E0_CURRENT`)
            const TRINAMIC_RUN_CURRENT_MA: hwa::math::TVector<u16> = const {
                hwa::make_vector!(env = "TRINAMIC_RUN_CURRENT_MA", x=580, y=580, z=580, e=800)
            };

            /// As Marlin's `HOLD_MULTIPLIER`
            #[const_env::env_item("TRINAMIC_HOLD_MULTIPLIER")]
            const TRINAMIC_HOLD_MULTIPLIER: f32 = 0.5;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-eeprom")] {
            type EepromMutexStrategy = types::EepromMutexStrategy;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-ps-on")] {
            type PSOnMutexStrategy = types::PSOnMutexStrategy;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-probe")] {
            type ProbePwm = types::ProbePwmMutexStrategy;
            type ProbePwmChannel = hwa::HwiResource<device::PwmProbeChannel>;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-hot-end")] {
            type HotEndAdc = types::HotEndHotBedAdcMutexStrategy;
            type HotEndAdcPin = hwa::HwiResource<device::HotEndHotBedAdcPin>;
            type HotEndPwm = types::HotEndHotBedPwmMutexStrategy;
            type HotEndPwmChannel = hwa::HwiResource<device::HeaterPwmChannel>;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-hot-bed")] {
            type HotBedAdc = types::HotEndHotBedAdcMutexStrategy;
            type HotBedAdcPin = hwa::HwiResource<device::HotEndHotBedAdcPin>;
            type HotBedPwm = types::HotEndHotBedPwmMutexStrategy;
            type HotBedPwmChannel = hwa::HwiResource<device::HeaterPwmChannel>;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-fan-layer")] {
            type FanLayerPwm = types::FansPwmMutexStrategy;
            type FanLayerPwmChannel = hwa::HwiResource<device::FanPwmChannel>;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-laser-or-spindle")] {
            type LaserPwm = types::LaserPwmMutexStrategy;
            type LaserPwmChannel = hwa::HwiResource<device::PwmLaserChannel>;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-coolant")] {
            type CoolantPwm = types::CoolantPwmMutexStrategy;
            type CoolantPwmChannel = hwa::HwiResource<device::CoolantPwmChannel>;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-fan-extra-1")] {
            type FanExtra1Pwm = types::FansPwmMutexStrategy;
            type FanExtra1PwmChannel = hwa::HwiResource<device::FanPwmChannel>;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-sd-card")] {
            #[const_env::env_item("SD_CARD_MAX_FILES")]
            const SD_CARD_MAX_FILES: usize = 4;
            #[const_env::env_item("SD_CARD_MAX_DIRS")]
            const SD_CARD_MAX_DIRS: usize = 4;
            type SDCardBlockDevice = types::SDCardBlockDevice;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-print-job")] {
            type PrinterControllerSignalMutexType = types::PrinterControllerSignalMutexType;
        }
    }

    //#endregion

    fn init_heap() {
        hwa::info!("Initializing heap ({}) bytes", Contract::MAX_HEAP_SIZE_BYTES);
        use core::mem::MaybeUninit;
        #[unsafe(link_section = ".bss")]
        static mut HEAP_MEM: [MaybeUninit<u8>; Contract::MAX_HEAP_SIZE_BYTES] =
            [MaybeUninit::uninit(); Contract::MAX_HEAP_SIZE_BYTES];
        unsafe {
            #[allow(static_mut_refs)]
            HEAP.init(HEAP_MEM.as_ptr() as usize, Contract::MAX_HEAP_SIZE_BYTES)
        }
    }

    async fn init(_spawner: embassy_executor::Spawner) -> hwa::HwiContext<Self> {
        // The first stage boot loader has set up the supplies, the clocks and the DDR
        let p = hal::init(Default::default());
        #[allow(unused)]
        use hal::gpio::{Input, Level, Output, OutputType, Pull, Speed};
        #[allow(unused)]
        use hal::timer::{Channel, simple_pwm::{CountingMode, PwmPin}};
        #[allow(unused)]
        use hal::interrupt::{InterruptExt, Priority};

        //#region "SD card"

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-sd-card")] {
                type SdCardStateType = core::cell::RefCell<io::sd_card::State>;
                let sd_card_state: &'static SdCardStateType = hwa::make_static_ref!(
                    "SdCardState",
                    SdCardStateType,
                    core::cell::RefCell::new(io::sd_card::State::new(
                        hal::sdmmc::Sdmmc::new(p.SDMMC1, p.PC12, p.PD2, p.PC8, p.PC9, p.PC10, p.PC11),
                        hal::time::hz(SDIO_FREQUENCY),
                    ))
                );
                let sd_card_block_device = io::sd_card::SdCard::new(sd_card_state);
            }
        }

        //#endregion

        //#region "Serial ports"

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-serial-usb")] {
                hal::bind_interrupts!(struct UsbIrqs {
                    OTG => hal::usb::InterruptHandler<hal::peripherals::USB_OTG_HS>;
                });
                hal::interrupt::Interrupt::OTG.set_priority(Priority::P6);

                type EndpointBufferType = [u8; 2048];
                let buffer = hwa::make_static_ref!("USB Endpoint buffer", EndpointBufferType, [0; 2048]);
                let driver = hal::usb::Driver::new(p.USB_OTG_HS, UsbIrqs, buffer, hal::usb::Config::default());
                let mut usb_serial_device = io::serial_usb::SerialUsbDevice::new(driver);
                #[cfg(feature = "with-sd-card-usb")]
                usb_serial_device.add_disk(_spawner, io::sd_card::usb_disk::card(sd_card_state));
                usb_serial_device.spawn(_spawner);

                let (usb_serial_rx_device, sender) = usb_serial_device.split();
                let serial_usb_tx = hwa::make_static_async_controller!(
                    "UsbSerialTxController",
                    types::SerialUsbTxMutexStrategy,
                    sender
                );
                let serial_usb_rx_stream = device::SerialUsbInputStream::new(usb_serial_rx_device);
            }
        }

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-serial-port-1")] {
                hal::bind_interrupts!(struct SerialPort1Irqs {
                    UART4 => hal::usart::InterruptHandler<hal::peripherals::UART4>;
                    DMA1_STREAM4 => hal::dma::InterruptHandler<hal::peripherals::DMA1_CH4>;
                    DMA1_STREAM5 => hal::dma::InterruptHandler<hal::peripherals::DMA1_CH5>;
                });
                hal::interrupt::Interrupt::UART4.set_priority(Priority::P5);
                const _: () = assert!(
                    Contract::SERIAL_PORT1_RX_BUFFER_SIZE.is_power_of_two() && Contract::SERIAL_PORT1_RX_BUFFER_SIZE <= 8192,
                    "SERIAL_PORT1_RX_BUFFER_SIZE: a power of two up to 8192 (the buffer of its DMA)"
                );

                let mut cfg = hal::usart::Config::default();
                cfg.baudrate = Self::SERIAL_PORT1_BAUD_RATE;
                // UNAVOIDABLE-PANIC: the UART is configured from build constants (baud rate) on a fixed
                // clock: it fails at every boot or never (a baud rate that clock cannot produce). The port
                // is part of the board's types: there is no board without it to go on with
                let (tx, rx) = hal::usart::Uart::new(
                    p.UART4, p.PA13, p.PE5, p.DMA1_CH5, p.DMA1_CH4, SerialPort1Irqs,
                    hal::dma_buffer!(u8, 512), hal::dma_buffer!(u8, Contract::SERIAL_PORT1_RX_BUFFER_SIZE), cfg,
                ).expect("SERIAL_PORT1_BAUD_RATE").split();
                let serial_port_1_tx = hwa::make_static_async_controller!(
                    "SerialPort1Tx",
                    types::SerialPort1TxMutexStrategy,
                    hwa::SerialTxWrapper::new(tx, Self::SERIAL_PORT1_BAUD_RATE)
                );
                let serial_port_1_rx_stream = device::SerialPort1Rx::new(rx);
            }
        }

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-serial-port-2")] {
                hal::bind_interrupts!(struct SerialPort2Irqs {
                    USART2 => hal::usart::InterruptHandler<hal::peripherals::USART2>;
                    DMA1_STREAM0 => hal::dma::InterruptHandler<hal::peripherals::DMA1_CH0>;
                    DMA1_STREAM1 => hal::dma::InterruptHandler<hal::peripherals::DMA1_CH1>;
                });
                hal::interrupt::Interrupt::USART2.set_priority(Priority::P5);
                const _: () = assert!(
                    Contract::SERIAL_PORT2_RX_BUFFER_SIZE.is_power_of_two() && Contract::SERIAL_PORT2_RX_BUFFER_SIZE <= 8192,
                    "SERIAL_PORT2_RX_BUFFER_SIZE: a power of two up to 8192 (the buffer of its DMA)"
                );

                let mut cfg = hal::usart::Config::default();
                cfg.baudrate = Self::SERIAL_PORT2_BAUD_RATE;
                // UNAVOIDABLE-PANIC: the UART is configured from build constants (baud rate) on a fixed
                // clock: it fails at every boot or never (a baud rate that clock cannot produce). The port
                // is part of the board's types: there is no board without it to go on with
                let (tx, rx) = hal::usart::Uart::new(
                    p.USART2, p.PF13, p.PD15, p.DMA1_CH1, p.DMA1_CH0, SerialPort2Irqs,
                    hal::dma_buffer!(u8, 512), hal::dma_buffer!(u8, Contract::SERIAL_PORT2_RX_BUFFER_SIZE), cfg,
                ).expect("SERIAL_PORT2_BAUD_RATE").split();
                let serial_port_2_tx = hwa::make_static_async_controller!(
                    "SerialPort2Tx",
                    types::SerialPort2TxMutexStrategy,
                    hwa::SerialTxWrapper::new(tx, Self::SERIAL_PORT2_BAUD_RATE)
                );
                let serial_port_2_rx_stream = device::SerialPort2Rx::new(rx);
            }
        }

        //#endregion

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-trinamic")] {
                hal::bind_interrupts!(struct TrinamicIrqs {
                    USART2 => hal::usart::InterruptHandler<hal::peripherals::USART2>;
                    DMA1_STREAM0 => hal::dma::InterruptHandler<hal::peripherals::DMA1_CH0>;
                    DMA1_STREAM1 => hal::dma::InterruptHandler<hal::peripherals::DMA1_CH1>;
                });
                // It turns the line around at the end of a request, before the driver answers
                hal::interrupt::Interrupt::USART2.set_priority(Priority::P5);
                let mut cfg = hal::usart::Config::default();
                cfg.baudrate = Self::TRINAMIC_UART_BAUD_RATE;
                // UNAVOIDABLE-PANIC: as the serial ports, configured from build constants on a fixed clock
                let trinamic_uart = io::trinamic::TrinamicUart::new(hal::usart::Uart::new_half_duplex(
                    p.USART2, p.PF13, p.DMA1_CH1, p.DMA1_CH0, TrinamicIrqs,
                    hal::dma_buffer!(u8, 64), hal::dma_buffer!(u8, 256), cfg,
                ).expect("TRINAMIC_UART_BAUD_RATE"));
            }
        }

        //#region "Storage: EEPROM"

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-eeprom")] {
                hal::bind_interrupts!(struct EepromIrqs {
                    I2C1_EV => hal::i2c::EventInterruptHandler<hal::peripherals::I2C1>;
                    I2C1_ER => hal::i2c::ErrorInterruptHandler<hal::peripherals::I2C1>;
                    DMA1_STREAM2 => hal::dma::InterruptHandler<hal::peripherals::DMA1_CH2>;
                    DMA1_STREAM3 => hal::dma::InterruptHandler<hal::peripherals::DMA1_CH3>;
                });
                // Its write protection has a pull-up: low, writable
                core::mem::forget(Output::new(p.PF12, Level::Low, Speed::Low));
                let mut cfg = hal::i2c::Config::default();
                cfg.frequency = hal::time::khz(400);
                cfg.timeout = embassy_time::Duration::from_millis(100);
                // UNAVOIDABLE-PANIC: a frequency and a buffer of build time, which the I2C takes at every boot
                let i2c = hal::i2c::I2c::new(
                    p.I2C1, p.PB8, p.PE8, p.DMA1_CH3, p.DMA1_CH2, EepromIrqs,
                    hal::dma_buffer!(u8, hal::i2c::DMA_LEN), cfg,
                ).expect("EEPROM I2C");
                let eeprom = hwa::make_static_async_controller!(
                    "Eeprom",
                    types::EepromMutexStrategy,
                    device::Eeprom::new(i2c, hwa::eeprom::DEFAULT_I2C_24CXX_ADDRESS)
                );
            }
        }

        //#endregion

        //#region "with-motion"

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-motion")] {
                let motion_pins = device::StepActuator {
                    // The drivers disabled until the first move
                    all_enable_pin: Output::new(p.PH11, Level::High, Speed::Low),
                    #[cfg(all(feature = "with-endstops", feature = "with-x-axis"))]
                    x_endstop_pin: Input::new(p.PG10, Pull::Down),
                    #[cfg(all(feature = "with-endstops", feature = "with-y-axis"))]
                    y_endstop_pin: Input::new(p.PA0, Pull::Down),
                    #[cfg(all(feature = "with-endstops", feature = "with-z-axis"))]
                    z_endstop_pin: Input::new(p.PE4, Pull::Down),
                    #[cfg(feature = "with-x-axis")]
                    x_step_pin: Output::new(p.PD4, Level::Low, Speed::Medium),
                    #[cfg(feature = "with-y-axis")]
                    y_step_pin: Output::new(p.PF10, Level::Low, Speed::Medium),
                    #[cfg(feature = "with-z-axis")]
                    z_step_pin: Output::new(p.PD5, Level::Low, Speed::Medium),
                    #[cfg(feature = "with-e-axis")]
                    e_step_pin: Output::new(p.PD3, Level::Low, Speed::Medium),
                    #[cfg(feature = "with-x-axis")]
                    x_dir_pin: Output::new(p.PE10, Level::Low, Speed::Medium),
                    #[cfg(feature = "with-y-axis")]
                    y_dir_pin: Output::new(p.PE14, Level::Low, Speed::Medium),
                    #[cfg(feature = "with-z-axis")]
                    z_dir_pin: Output::new(p.PF9, Level::Low, Speed::Medium),
                    #[cfg(feature = "with-e-axis")]
                    e_dir_pin: Output::new(p.PD11, Level::Low, Speed::Medium),
                };
                let ticker = hal::timer::tick::TickTimer::new(
                    p.TIM5, TIMER_HZ / Self::STEP_PLANNER_CLOCK_FREQUENCY, STEP_PRIORITY,
                );
                #[cfg(feature = "step-engine-dma")]
                step_engine::init(p.TIM8, p.DMA2_CH1, p.DMA2_CH2, p.DMA2_CH3, p.DMA2_CH4, STEP_PRIORITY);
                // The clocks are those of a boot loader that may be another version
                if ticker.clock().0.abs_diff(TIMER_HZ) > TIMER_HZ / 1000 || hal::rcc::clocks().mpu != MPU_HZ {
                    hwa::raise_init_failure("clocks (another version of the first stage boot loader?)");
                }
            }
        }

        //#endregion

        //#region "Fans, tools, probe and power supply"

        cfg_if::cfg_if! {
            if #[cfg(any(feature = "with-fan-layer", feature = "with-fan-extra-1"))] {
                #[cfg(feature = "with-fan-layer")]
                let layer = Some(PwmPin::new(p.PB10, OutputType::PushPull));
                #[cfg(not(feature = "with-fan-layer"))]
                let layer = None;
                #[cfg(feature = "with-fan-extra-1")]
                let extra = Some(PwmPin::new(p.PA3, OutputType::PushPull));
                #[cfg(not(feature = "with-fan-extra-1"))]
                let extra = None;
                let fans_pwm = hwa::make_static_sync_controller!(
                    "PwmFans",
                    types::FansPwmMutexStrategy,
                    device::PwmFans::new(
                        p.TIM2, None, None, layer, extra, hal::time::khz(5), CountingMode::EdgeAlignedUp,
                    )
                );
            }
        }
        #[cfg(feature = "with-fan-layer")]
        let (fan_layer_pwm, fan_layer_pwm_channel) = (fans_pwm.clone(), hwa::HwiResource::new(Channel::Ch3));
        #[cfg(feature = "with-fan-extra-1")]
        let (fan_extra1_pwm, fan_extra1_pwm_channel) = (fans_pwm.clone(), hwa::HwiResource::new(Channel::Ch4));

        #[cfg(feature = "with-ps-on")]
        let ps_on = hwa::make_static_sync_controller!(
            "PSOn",
            types::PSOnMutexStrategy,
            device::PsOnPin::new(p.PH12, Level::Low, Speed::Low)
        );

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-probe")] {
                // A servo signal (BLTouch): 50 Hz
                let probe_pwm = hwa::make_static_sync_controller!(
                    "ProbeController",
                    types::ProbePwmMutexStrategy,
                    device::PwmProbe::new(
                        p.TIM4, None, Some(PwmPin::new(p.PD13, OutputType::PushPull)), None, None,
                        hal::time::hz(50), CountingMode::EdgeAlignedUp,
                    )
                );
                let probe_pwm_channel = hwa::HwiResource::new(Channel::Ch2);
            }
        }

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-laser-or-spindle")] {
                let laser_pwm = hwa::make_static_sync_controller!(
                    "LaserController",
                    types::LaserPwmMutexStrategy,
                    device::PwmLaser::new(
                        p.TIM1, None, Some(PwmPin::new(p.PE11, OutputType::PushPull)), None, None,
                        hal::time::khz(5), CountingMode::EdgeAlignedUp,
                    )
                );
                let laser_pwm_channel = hwa::HwiResource::new(Channel::Ch2);
            }
        }

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-coolant")] {
                let coolant_pwm = hwa::make_static_sync_controller!(
                    "PwmCoolant",
                    types::CoolantPwmMutexStrategy,
                    device::PwmCoolant::new(Output::new(p.PA7, Level::Low, Speed::Low))
                );
                let coolant_pwm_channel = hwa::HwiResource::new(());
            }
        }

        //#endregion

        //#region "with-hot-end, with-hot-bed"

        cfg_if::cfg_if! {
            if #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed"))] {
                let hotend_hotbed_adc = hwa::make_static_async_controller!(
                    "AdcHotendHotbedController",
                    types::HotEndHotBedAdcMutexStrategy,
                    device::HotEndHotBedAdc::new(p.ADC1)
                );
                #[cfg(feature = "with-hot-end")]
                let hot_end = Some(PwmPin::new(p.PB1, OutputType::PushPull));
                #[cfg(not(feature = "with-hot-end"))]
                let hot_end = None;
                #[cfg(feature = "with-hot-bed")]
                let hot_bed = Some(PwmPin::new(p.PA6, OutputType::PushPull));
                #[cfg(not(feature = "with-hot-bed"))]
                let hot_bed = None;
                let hotend_hotbed_pwm = hwa::make_static_sync_controller!(
                    "PwmHotendHotbedController",
                    types::HotEndHotBedPwmMutexStrategy,
                    device::HotEndHotBedPwm::new(
                        p.TIM3, hot_bed, None, None, hot_end, hal::time::hz(HEATER_PWM_FREQUENCY), CountingMode::EdgeAlignedUp,
                    )
                );
            }
        }

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-hot-end")] {
                let hot_end_adc = hotend_hotbed_adc.clone();
                let hot_end_adc_pin = hwa::HwiResource::new(hal::adc::AnyAdcChannel::new(p.PC0));
                let hot_end_pwm = hotend_hotbed_pwm.clone();
                let hot_end_pwm_channel = hwa::HwiResource::new(Channel::Ch4);
            }
        }
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-hot-bed")] {
                let hot_bed_adc = hotend_hotbed_adc.clone();
                let hot_bed_adc_pin = hwa::HwiResource::new(hal::adc::AnyAdcChannel::new(p.PA5));
                let hot_bed_pwm = hotend_hotbed_pwm.clone();
                let hot_bed_pwm_channel = hwa::HwiResource::new(Channel::Ch1);
            }
        }

        //#endregion

        // Return the HWI Context with HWI peripherals and controllers
        
        hwa::HwiContext {
            sys_watch_dog : hwa::make_static_async_controller!(
                "WatchDogController",
                types::WatchDogMutexStrategy,
                device::Watchdog::new(p.IWDG1, Self::WATCHDOG_TIMEOUT_US)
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
            #[cfg(feature = "with-trinamic")]
            trinamic_uart,
            #[cfg(feature = "with-motion-core")]
            motion_core: hwa::NoDevice,
            #[cfg(feature = "with-sd-card")]
            sd_card_block_device,
            #[cfg(feature = "with-eeprom")]
            eeprom,
            #[cfg(feature = "with-ps-on")]
            ps_on,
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
            #[cfg(feature = "with-fan-layer")]
            fan_layer_pwm,
            #[cfg(feature = "with-fan-layer")]
            fan_layer_pwm_channel,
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
        }
    }

    fn sys_reset() {
        hal::rcc::system_reset()
    }

    fn sys_stop() {
        // Not needed
    }

    fn interrupt_free<F, R>(f: F) -> R
    where
        F: FnOnce() -> R,
    {
        f()
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-motion")] {

            fn setup_ticker() {
                ticker().set_period(TIMER_HZ / Self::STEP_PLANNER_CLOCK_FREQUENCY);
            }

            fn pause_ticker() {
                ticker().pause();
            }

            fn resume_ticker() {
                ticker().resume();
            }

            #[inline(always)]
            fn ticker_elapsed_cycles() -> u32 {
                to_mpu_cycles(ticker().elapsed())
            }

            #[inline(always)]
            fn ticker_period_cycles() -> u32 {
                to_mpu_cycles(ticker().period())
            }

            fn set_ticker_period_cycles(cycles: u32) {
                ticker().set_period((cycles as u64 * TIMER_HZ as u64 / MPU_HZ as u64) as u32);
            }

            /// With the step engine, the ticker only runs the watched plans (homing, probing) and
            /// stops when it has nothing to step
            #[cfg(feature = "step-engine-dma")]
            const TICKER_STOPS_WHEN_IDLE: bool = true;
        }
    }

    #[cfg(feature = "with-motion-core")]
    type MotionCore = hwa::NoDevice;

    /// The MCU has a single core: the motion runs in an executor of a higher priority, on a software
    /// interrupt. The planning of the moves interrupts the I/O, the G-code parsing, the SD card and the
    /// heaters, whatever they take. Stuck, it would leave no time to the main executor, which feeds the
    /// watchdog
    #[cfg(feature = "with-motion-core")]
    fn launch_motion_core<F>(_core: Self::MotionCore, init: F)
    where
        F: FnOnce(embassy_executor::Spawner) + Send + 'static,
    {
        if MOTION_EXECUTOR.start_with(hal::interrupt::Interrupt::SGI0, MOTION_PRIORITY, init).is_none() {
            hwa::raise_init_failure("motion executor");
        }
    }
}

/// The executor of the motion
#[cfg(feature = "with-motion-core")]
#[unsafe(no_mangle)]
extern "C" fn SGI0() {
    // SAFETY: the interrupt it was started on
    unsafe { MOTION_EXECUTOR.on_interrupt() }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-motion")] {
        unsafe extern "Rust" {
            fn do_tick();
        }

        /// The step ticker
        #[unsafe(no_mangle)]
        extern "C" fn TIM5() {
            ticker().clear();
            // SAFETY: the tick of the firmware, called from this interrupt only
            unsafe { do_tick() }
        }
    }
}
