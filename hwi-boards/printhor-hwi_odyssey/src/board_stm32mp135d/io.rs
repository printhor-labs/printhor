//! IO device wrappers of the ODYSSEY-STM32MP135D
#[allow(unused)]
use printhor_hwa_common as hwa;

/// The USB-C port of the board, as a CDC-ACM serial port at high speed
#[cfg(feature = "with-serial-usb")]
pub mod serial_usb {
    use printhor_hwa_common as hwa;
    use hwa::HwiContract;
    use super::super::device::SerialUsbDriver;

    /// The transmission side of the port: the replies of the G-code processor, also from the executor of
    /// the motion (`with-motion-core`), always through the lock of its controller
    pub struct SerialUsbSender(embassy_usb::class::cdc_acm::Sender<'static, SerialUsbDriver>);

    impl SerialUsbSender {
        /// Writes a packet (at most the max packet size of the endpoint)
        pub async fn write_packet(&mut self, data: &[u8]) -> Result<(), embassy_usb::driver::EndpointError> {
            self.0.write_packet(data).await
        }
    }

    // SAFETY: the only part of the sender of embassy-usb that is not thread safe is the waker cell of the
    // control state it shares with the control handler of the port, which `write_packet`, the only method
    // exposed, never touches: it only uses the IN endpoint, whose registers are changed with the
    // interrupts masked. The callers are serialized by the lock of the controller
    unsafe impl Send for SerialUsbSender {}
    pub type SerialUsbReceiver = embassy_usb::class::cdc_acm::Receiver<'static, SerialUsbDriver>;

    pub struct SerialUsbDevice {
        pub builder: Option<embassy_usb::Builder<'static, SerialUsbDriver>>,
        pub sender: SerialUsbSender,
        pub receiver: SerialUsbReceiver,
    }

    #[embassy_executor::task(pool_size = 1)]
    pub async fn serial_usb_task(mut usb: embassy_usb::UsbDevice<'static, SerialUsbDriver>) -> ! {
        hwa::debug!("Running serial usb task...");
        usb.run().await;
    }

    impl SerialUsbDevice {
        pub fn new(driver: SerialUsbDriver) -> Self {
            let mut config = embassy_usb::Config::new(0xc0de, 0xcafe);
            config.manufacturer = Some("Printhor");
            config.product = Some("Printhor USBSerial");
            config.serial_number = Some("printhor0");

            config.device_class = 0xEF;
            config.device_sub_class = 0x02;
            config.device_protocol = 0x01;
            config.composite_with_iads = true;
            type UsbConfigDescriptorType = [u8; 256];
            let config_descriptor =
                hwa::make_static_ref!("UsbConfigDescriptor", UsbConfigDescriptorType, [0; 256]);
            type UsbBOSDescriptorType = [u8; 256];
            let bos_descriptor =
                hwa::make_static_ref!("UsbBOSDescriptor", UsbBOSDescriptorType, [0; 256]);
            type UsbMSOSDescriptorType = [u8; 256];
            let m_sos_descriptor =
                hwa::make_static_ref!("UsbMSOSDescriptor", UsbMSOSDescriptorType, [0; 256]);
            type UsbControlBuffType = [u8; 64];
            let control_buf =
                hwa::make_static_ref!("UsbControlBuffer", UsbControlBuffType, [0; 64]);

            let state = hwa::make_static_ref!(
                "UsbCDCACMState",
                embassy_usb::class::cdc_acm::State,
                embassy_usb::class::cdc_acm::State::new(),
            );

            let mut builder = embassy_usb::Builder::new(
                driver,
                config,
                config_descriptor,
                bos_descriptor,
                m_sos_descriptor,
                control_buf,
            );

            // Create classes on the builder.
            let class = embassy_usb::class::cdc_acm::CdcAcmClass::new(
                &mut builder,
                state,
                <crate::Contract as HwiContract>::SERIAL_USB_PACKET_SIZE as u16,
            );

            let (sender, receiver) = class.split();

            Self {
                builder: Some(builder),
                sender: SerialUsbSender(sender),
                receiver,
            }
        }

        /// The SD card as a disk, next to the port. Before [Self::spawn]
        #[cfg(feature = "with-sd-card-usb")]
        pub fn add_disk(&mut self, spawner: embassy_executor::Spawner, card: super::sd_card::usb_disk::Card) {
            use super::sd_card::usb_disk::{BUFFER, usb_disk_task};
            use hwa::sd_card_usb::{Control, MassStorage, Suspension};
            let Some(builder) = self.builder.as_mut() else { return };
            type DiskBufferType = [u8; BUFFER];
            let buffer = hwa::make_static_ref!("UsbDiskBuffer", DiskBufferType, [0; BUFFER]);
            let (storage, control) = MassStorage::new(builder, buffer);
            builder.handler(hwa::make_static_ref!("UsbDiskControl", Control, control));
            builder.handler(hwa::make_static_ref!("UsbSuspension", Suspension, Suspension));
            match usb_disk_task(storage, card) {
                Ok(token) => spawner.spawn(token),
                Err(_) => hwa::raise_init_failure("USB disk task"),
            }
        }

        pub fn spawn(&mut self, spawner: embassy_executor::Spawner) {
            self.builder
                .take()
                // The builder is taken: the task is spawned once (its pool is never busy). Should it
                // be, an unrecoverable failure of the start-up: the port stays silent
                .map(|builder| match serial_usb_task(builder.build()) {
                    Ok(token) => spawner.spawn(token),
                    Err(_) => hwa::raise_init_failure("USB task"),
                });
        }

        pub fn split(self) -> (SerialUsbReceiver, SerialUsbSender) {
            (self.receiver, self.sender)
        }
    }

    pub struct SerialUsbInputStream {
        receiver: embassy_usb::class::cdc_acm::Receiver<'static, SerialUsbDriver>,
        buffer: [u8; <crate::Contract as HwiContract>::SERIAL_USB_PACKET_SIZE],
        bytes_read: usize,
        current_byte_index: usize,
    }

    impl SerialUsbInputStream {
        pub fn new(receiver: SerialUsbReceiver) -> Self {
            Self {
                receiver,
                buffer: [0; <crate::Contract as HwiContract>::SERIAL_USB_PACKET_SIZE],
                bytes_read: 0,
                current_byte_index: 0,
            }
        }
    }

    impl async_gcode::ByteStream for SerialUsbInputStream {
        type Item = Result<u8, async_gcode::Error>;

        async fn next(&mut self) -> Option<Self::Item> {
            if self.current_byte_index < self.bytes_read {
                let byte = self.buffer[self.current_byte_index];
                self.current_byte_index += 1;
                Some(Ok(byte))
            } else {
                self.current_byte_index = 0;
                self.bytes_read = 0;
                self.receiver.wait_connection().await;

                let r = self.receiver.read_packet(&mut self.buffer).await;
                match r {
                    Ok(n) => {
                        self.bytes_read = n;
                        if n > 0 {
                            let byte = self.buffer[self.current_byte_index];
                            self.current_byte_index += 1;
                            Some(Ok(byte))
                        } else {
                            None
                        }
                    }
                    Err(_e) => None,
                }
            }
        }

        async fn recovery_check(&mut self) {}
    }
}

/// The characters received by a UART, from the circular buffer of its DMA
#[cfg(any(feature = "with-serial-port-1", feature = "with-serial-port-2"))]
pub struct UartInputStream {
    receiver: embassy_stm32mp13::usart::RingBufferedUartRx<'static>,
    buffer: [u8; 64],
    len: usize,
    next: usize,
}

#[cfg(any(feature = "with-serial-port-1", feature = "with-serial-port-2"))]
impl UartInputStream {
    pub fn new(receiver: embassy_stm32mp13::usart::UartRx<'static, embassy_stm32mp13::mode::Async>) -> Self {
        Self { receiver: receiver.into_ring_buffered(), buffer: [0; 64], len: 0, next: 0 }
    }
}

#[cfg(any(feature = "with-serial-port-1", feature = "with-serial-port-2"))]
impl async_gcode::ByteStream for UartInputStream {
    type Item = Result<u8, async_gcode::Error>;

    async fn next(&mut self) -> Option<Self::Item> {
        if self.next >= self.len {
            self.next = 0;
            self.len = loop {
                match self.receiver.read(&mut self.buffer).await {
                    Ok(n) => break n,
                    Err(embassy_stm32mp13::usart::Error::Overrun) => {
                        hwa::warn!("Serial port: characters lost");
                        break 0;
                    }
                    // Noise on the line, or a cable plugged in: the character was taken as it came
                    Err(_) => {}
                }
            };
        }
        if self.next < self.len {
            self.next += 1;
            Some(Ok(self.buffer[self.next - 1]))
        } else {
            None
        }
    }

    async fn recovery_check(&mut self) {}
}

/// The TMC2209 drivers on the USART2, on a single wire
#[cfg(feature = "with-trinamic")]
pub mod trinamic {
    use embassy_stm32mp13::{mode::Async, usart};
    use printhor_hwa_common as hwa;

    pub struct TrinamicUart {
        tx: usart::UartTx<'static, Async>,
        rx: usart::UartRx<'static, Async>,
    }
    impl TrinamicUart {
        pub fn new(uart: usart::Uart<'static, Async>) -> Self {
            let (tx, rx) = uart.split();
            Self { tx, rx }
        }
    }
    impl hwa::traits::TrinamicUartTrait for TrinamicUart {
        /// The addresses to strap (MS1 and MS2) on the drivers: X 0, Y 1, Z 2, E 3
        fn get_tmc_address(&self, channel: hwa::CoordSel) -> Result<u8, ()> {
            match channel {
                #[cfg(feature = "with-x-axis")]
                hwa::CoordSel::X => Ok(0),
                #[cfg(feature = "with-y-axis")]
                hwa::CoordSel::Y => Ok(1),
                #[cfg(feature = "with-z-axis")]
                hwa::CoordSel::Z => Ok(2),
                #[cfg(feature = "with-e-axis")]
                hwa::CoordSel::E => Ok(3),
                _ => Err(()),
            }
        }
        async fn read_until_idle(&mut self, buffer: &mut [u8]) -> Result<usize, hwa::uart::SerialError> {
            let answer = async {
                loop {
                    match self.rx.read_until_idle(buffer).await {
                        // A glitch as the line turns around, before the answer: its CRC tells if it is good
                        Err(usart::Error::Framing | usart::Error::Noise) => {}
                        result => break result,
                    }
                }
            };
            match embassy_time::with_timeout(embassy_time::Duration::from_secs(1), answer).await {
                Ok(result) => result.map_err(|_| hwa::uart::SerialError::Framing),
                Err(_) => Err(hwa::uart::SerialError::Timeout),
            }
        }
        async fn write(&mut self, buffer: &[u8]) -> Result<(), hwa::uart::SerialError> {
            // What is left of an answer that came late
            self.rx.clear();
            self.tx.write(buffer).await.map_err(|_| hwa::uart::SerialError::Framing)
        }
        async fn flush(&mut self) -> Result<(), hwa::uart::SerialError> {
            self.tx.flush().await.map_err(|_| hwa::uart::SerialError::Framing)
        }
    }
}

/// ADC for the thermistors: 12 bits, 16x hardware oversampling, awaited on its interrupt.
///
/// The full scale is VDDA, 1.8 V on this board (LDO1 of the PMIC). It is measured through the internal
/// reference (VREFINT) and its factory calibration: `M802` reports the voltages of the board as they are
#[cfg(any(feature = "with-hot-end", feature = "with-hot-bed"))]
pub mod adc {
    use embassy_stm32mp13::{Peri, adc, peripherals};
    use printhor_hwa_common as hwa;

    embassy_stm32mp13::bind_interrupts!(struct AdcIrqs {
        ADC1 => adc::InterruptHandler<peripherals::ADC1>;
    });

    pub struct AdcWrapper {
        adc: adc::Adc<'static, peripherals::ADC1>,
        vrefint: adc::AnyAdcChannel<'static, peripherals::ADC1>,
    }

    impl AdcWrapper {
        pub fn new(instance: Peri<'static, peripherals::ADC1>) -> Self {
            let mut adc = adc::Adc::new(instance, AdcIrqs);
            let vrefint = adc.enable_vrefint();
            Self { adc, vrefint }
        }
    }

    impl hwa::traits::UnifiedAdc16 for AdcWrapper {
        type VRefPin = ();
        type SamplePin = adc::AnyAdcChannel<'static, peripherals::ADC1>;

        async fn read_reference_mv(&mut self) -> Result<u16, ()> {
            let reading = self.adc.read(&mut self.vrefint).await;
            hwa::reference_mv_from_vrefint(adc::Adc::vrefint_calibration(), adc::VREF_CALIB_MV, reading)
        }

        async fn read_adc(&mut self, pin: &mut Self::SamplePin) -> u16 {
            self.adc.read(pin).await
        }
    }
}

/// The micro SD slot of the board, on the SDMMC1, as printhor's (blocking) block device. The card is
/// identified on the first access and again after [hwa::traits::AsyncSDBlockDevice::reset_card] (a
/// card inserted or replaced after the boot).
///
/// With `with-sd-card-usb` the host uses it too, as a USB disk (see [hwa::sd_card_usb])
#[cfg(feature = "with-sd-card")]
pub mod sd_card {
    use core::cell::RefCell;
    use embassy_stm32mp13::sdmmc::{self, BLOCK_SIZE, Sdmmc};
    use embassy_stm32mp13::time::Hertz;
    use hwa::traits::{Block, BlockCount, BlockIdx};
    use printhor_hwa_common as hwa;

    #[derive(Clone, Copy, Debug)]
    pub enum Error {
        Card(sdmmc::Error),
        Busy,
    }
    impl core::fmt::Display for Error {
        fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
            core::fmt::Debug::fmt(self, f)
        }
    }
    impl core::error::Error for Error {}
    impl From<sdmmc::Error> for Error {
        fn from(error: sdmmc::Error) -> Self {
            Error::Card(error)
        }
    }

    pub struct State {
        sdmmc: Sdmmc<'static>,
        /// An access failed (see `AsyncSDBlockDevice::take_fault`)
        fault: bool,
        /// The accesses are refused (see `AsyncSDBlockDevice::set_offline`)
        offline: bool,
        frequency: Hertz,
    }

    impl State {
        /// `frequency`: the bus clock of the data transfers (the identification runs at 400 kHz)
        pub fn new(sdmmc: Sdmmc<'static>, frequency: Hertz) -> Self {
            State { sdmmc, fault: false, offline: false, frequency }
        }

        /// Runs `access` on the card, identified first when it is not yet
        fn access<R>(&mut self, access: impl FnOnce(&mut Sdmmc<'static>) -> Result<R, sdmmc::Error>) -> Result<R, Error> {
            let result = match self.sdmmc.card() {
                Some(_) => Ok(()),
                None => self.sdmmc.blocking_init_card(self.frequency).map(|_| ()),
            }
            .and_then(|()| access(&mut self.sdmmc));
            if result.is_err() {
                // The card may have been taken out: identified again on the next access
                self.sdmmc.reset_card();
                self.fault = true;
                #[cfg(feature = "with-sd-card-usb")]
                hwa::sd_card_usb::share::card_changed();
            }
            Ok(result?)
        }
        /// An access of printhor. Refused while offline (not noted as a fault)
        fn own_access<R>(&mut self, access: impl FnOnce(&mut Sdmmc<'static>) -> Result<R, sdmmc::Error>) -> Result<R, Error> {
            if self.offline {
                return Err(sdmmc::Error::NoCard.into());
            }
            let result = self.access(access);
            if result.is_err() {
                hwa::warn!("SD card: access failed");
            }
            result
        }
    }

    pub struct SdCard {
        state: &'static RefCell<State>,
    }

    impl SdCard {
        pub fn new(state: &'static RefCell<State>) -> Self {
            Self { state }
        }
        fn with<R>(&self, f: impl FnOnce(&mut State) -> Result<R, Error>) -> Result<R, Error> {
            f(&mut *self.state.try_borrow_mut().map_err(|_| Error::Busy)?)
        }
    }

    impl hwa::traits::SDBlockDevice for SdCard {
        type Error = Error;

        fn read(&self, blocks: &mut [Block], start_block_idx: BlockIdx) -> Result<(), Self::Error> {
            const _: () = assert!(size_of::<Block>() == BLOCK_SIZE);
            self.with(|state| state.own_access(|sdmmc| {
                for (i, block) in blocks.iter_mut().enumerate() {
                    sdmmc.blocking_read_blocks(start_block_idx.0 + i as u32, &mut block.contents)?;
                }
                Ok(())
            }))
        }

        fn write(&self, blocks: &[Block], start_block_idx: BlockIdx) -> Result<(), Self::Error> {
            self.with(|state| state.own_access(|sdmmc| {
                for (i, block) in blocks.iter().enumerate() {
                    sdmmc.blocking_write_blocks(start_block_idx.0 + i as u32, &block.contents)?;
                }
                Ok(())
            }))
        }

        fn num_blocks(&self) -> Result<BlockCount, Self::Error> {
            self.with(|state| state.own_access(|sdmmc| sdmmc.card().map(|card| BlockCount(card.blocks)).ok_or(sdmmc::Error::NoCard)))
        }
    }

    impl hwa::traits::AsyncSDBlockDevice for SdCard {
        /// The SDMMC1 is the card's own: nothing to lock
        type Lock = ();

        fn do_lock(&self) -> impl core::future::Future<Output = Option<Self::Lock>> + use<> {
            core::future::ready(Some(()))
        }

        fn do_hold(&self, _lock: Self::Lock) -> Result<(), ()> {
            Ok(())
        }

        fn do_release(&self) -> Result<(), ()> {
            Ok(())
        }

        fn reset_card(&mut self) {
            let _ = self.with(|state| {
                state.sdmmc.reset_card();
                Ok(())
            });
        }

        fn take_fault(&mut self) -> bool {
            self.with(|state| Ok(core::mem::take(&mut state.fault))).unwrap_or(false)
        }

        fn set_offline(&mut self, offline: bool) {
            let _ = self.with(|state| {
                state.offline = offline;
                Ok(())
            });
        }
    }

    /// The card as a USB disk of the host
    #[cfg(feature = "with-sd-card-usb")]
    pub mod usb_disk {
        use core::cell::RefCell;
        use super::State;
        use super::super::super::device::SerialUsbDriver;
        use embassy_time::Timer;
        use hwa::HwiContract;
        use hwa::sd_card_usb::{BLOCK, HostBlocks, MassStorage, UsbCard};
        use printhor_hwa_common as hwa;

        /// What goes at once to the card: the rest of the firmware waits for no more than this
        pub const BUFFER: usize = 8 * BLOCK;
        const PACKET: usize = <crate::Contract as HwiContract>::SERIAL_USB_PACKET_SIZE;

        pub struct Blocks(&'static RefCell<State>);
        pub type Card = UsbCard<Blocks>;

        /// The package the boot loader installs (see README.md)
        pub fn card(state: &'static RefCell<State>) -> Card {
            UsbCard::new(Blocks(state), &["PRINTHOR.IMG"])
        }

        impl HostBlocks for Blocks {
            async fn blocks(&self) -> Option<u32> {
                let mut state = self.0.try_borrow_mut().ok()?;
                state.access(|sdmmc| Ok(sdmmc.card())).ok()?.map(|card| card.blocks)
            }
            async fn read(&self, first: u32, data: &mut [u8]) -> Result<(), ()> {
                let mut state = self.0.try_borrow_mut().map_err(|_| ())?;
                state.access(|sdmmc| sdmmc.blocking_read_blocks(first, data)).map_err(|_| ())
            }
            async fn write(&self, first: u32, data: &[u8]) -> Result<(), ()> {
                self.0.try_borrow_mut().map_err(|_| ())?.access(|sdmmc| sdmmc.blocking_start_write(first, data)).map_err(|_| ())?;
                while self.0.try_borrow().is_ok_and(|state| state.sdmmc.busy()) {
                    Timer::after_micros(100).await;
                }
                self.0.try_borrow_mut().map_err(|_| ())?.access(|sdmmc| sdmmc.blocking_finish_write()).map_err(|_| ())
            }
        }

        #[embassy_executor::task(pool_size = 1)]
        pub async fn usb_disk_task(storage: MassStorage<'static, SerialUsbDriver, PACKET>, card: Card) -> ! {
            hwa::sd_card_usb::run(storage, card).await
        }
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-coolant")] {
        /// On/off output with the PWM interface: the coolant relay. Any duty greater than zero turns the output on
        pub struct OnOffPwm {
            pin: embassy_stm32mp13::gpio::Output<'static>,
            duty: u32,
            enabled: bool,
        }

        impl OnOffPwm {
            pub fn new(pin: embassy_stm32mp13::gpio::Output<'static>) -> Self {
                Self { pin, duty: 0, enabled: false }
            }

            fn apply(&mut self) {
                if self.enabled && self.duty > 0 {
                    self.pin.set_high();
                } else {
                    self.pin.set_low();
                }
            }
        }

        impl printhor_hwa_common::traits::Pwm for OnOffPwm {
            type Channel = ();
            type Time = u32;
            type Duty = u32;

            fn disable(&mut self, _channel: Self::Channel) {
                self.enabled = false;
                self.apply();
            }

            fn enable(&mut self, _channel: Self::Channel) {
                self.enabled = true;
                self.apply();
            }

            fn get_period(&self) -> Self::Time {
                0
            }

            fn get_duty(&self, _channel: Self::Channel) -> Self::Duty {
                self.duty
            }

            fn get_max_duty(&self) -> Self::Duty {
                100
            }

            fn set_duty(&mut self, _channel: Self::Channel, duty: Self::Duty) {
                self.duty = duty.min(100);
                self.apply();
            }

            fn set_period<P>(&mut self, _period: P)
            where
                P: Into<Self::Time>,
            {
            }
        }
    }
}
