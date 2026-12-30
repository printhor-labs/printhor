//! Mutex and strategy types of the shared devices
use printhor_hwa_common as hwa;

cfg_if::cfg_if! {
    if #[cfg(feature = "with-motion-core")] {
        /// The controllers are shared by two executors, and that of the motion interrupts the main one:
        /// critical section mutexes
        pub type AsyncSharedMutexType = hwa::AsyncCsMutexType;
        #[allow(unused)]
        pub type SyncSharedMutexType = hwa::SyncCsMutexType;
    }
    else {
        /// A single executor: no locking needed
        pub type AsyncSharedMutexType = hwa::AsyncNoopMutexType;
        #[allow(unused)]
        pub type SyncSharedMutexType = hwa::SyncNoopMutexType;
    }
}

//#region "General controllers lock types"
pub type EventBusPubSubMutexType = AsyncSharedMutexType;
pub type EventBusLockType = AsyncSharedMutexType;
//#endregion

//#region "HWI Shared controllers lock types"
pub type WatchDogLockType = AsyncSharedMutexType;

//#endregion

//#region "General controllers locking strategy customization"
pub type EventBusMutexStrategy = hwa::AsyncStandardStrategy<EventBusLockType, hwa::EventBusChannelController<EventBusPubSubMutexType>>;
pub type WatchDogMutexStrategy = hwa::AsyncStandardStrategy<WatchDogLockType, super::device::Watchdog>;
//#endregion

//#region "Shared controllers locking strategy customization"
cfg_if::cfg_if! {
    if #[cfg(feature = "with-serial-port-1")] {
        pub type SerialPort1TxLockType = AsyncSharedMutexType;
        pub type SerialPort1TxMutexStrategy = hwa::AsyncStandardStrategy<SerialPort1TxLockType, super::device::SerialPort1Tx>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-serial-port-2")] {
        pub type SerialPort2TxLockType = AsyncSharedMutexType;
        pub type SerialPort2TxMutexStrategy = hwa::AsyncStandardStrategy<SerialPort2TxLockType, super::device::SerialPort2Tx>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(any(feature = "with-motion", feature = "with-hot-end", feature = "with-hot-bed"))] {
        pub type DeferChannelMutexType = AsyncSharedMutexType;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-motion")] {
        pub type StepActuatorMutexType = hwa::SyncCsMutexType;
        pub type MotionSignalMutexType = AsyncSharedMutexType;
        pub type MotionRingBufferMutexType = AsyncSharedMutexType;
        pub type MotionConfigMutexType = hwa::AsyncCsMutexType;
        pub type MotionStatusMutexType = AsyncSharedMutexType;
        pub type MotionDriverMutexType = AsyncSharedMutexType;

        pub type StepActuatorMuxtexStrategy = hwa::SyncStandardStrategy<StepActuatorMutexType, super::device::StepActuator>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-ps-on")] {
        pub type PSOnLockType = SyncSharedMutexType;
        pub type PSOnMutexStrategy = hwa::SyncStandardStrategy<PSOnLockType, super::device::PsOnPin>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-coolant")] {
        /// A critical section mutex: the step executor (ISR) switches it along the motion
        pub type CoolantPwmMutexStrategy = hwa::SyncStandardStrategy<hwa::SyncCsMutexType, super::device::PwmCoolant>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-laser-or-spindle")] {
        pub type LaserMutexType = hwa::SyncCsMutexType;
        pub type LaserPwmMutexStrategy = hwa::SyncStandardStrategy<LaserMutexType, super::device::PwmLaser>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(any(feature = "with-fan-layer", feature = "with-fan-extra-1"))] {
        /// Both fans are channels of one timer
        pub type FansPwmMutexStrategy = hwa::SyncStandardStrategy<hwa::SyncCsMutexType, super::device::PwmFans>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-serial-usb")] {
        pub type SerialUsbTxMutexStrategy = hwa::AsyncStandardStrategy<AsyncSharedMutexType, super::device::SerialUsbSender>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-eeprom")] {
        pub type EepromMutexStrategy = hwa::AsyncStandardStrategy<AsyncSharedMutexType, super::device::Eeprom>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-sd-card")] {
        pub type SDCardBlockDevice = super::io::sd_card::SdCard;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-trinamic")] {
        pub type TrinamicUartDevice = super::io::trinamic::TrinamicUart;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-print-job")] {
        pub type PrinterControllerSignalMutexType = AsyncSharedMutexType;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-probe")] {
        pub type ProbeMutexType = hwa::SyncCsMutexType;
        pub type ProbePwmMutexStrategy = hwa::SyncStandardStrategy<ProbeMutexType, super::device::PwmProbe>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(any(feature="with-hot-end", feature = "with-hot-bed"))] {
        pub type HotEndHotBedAdcMutexType = hwa::SyncCsMutexType;
        pub type HotEndHotBedAdcMutexStrategy = hwa::AsyncStandardStrategy<HotEndHotBedAdcMutexType, super::device::HotEndHotBedAdc>;

        pub type HotEndHotBedPwmMutexType = SyncSharedMutexType;
        pub type HotEndHotBedPwmMutexStrategy = hwa::SyncStandardStrategy<HotEndHotBedPwmMutexType, super::device::HotEndHotBedPwm>;
    }
}
//#endregion
