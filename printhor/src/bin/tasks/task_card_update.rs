//! The firmware update by the SD card as a USB disk (`with-sd-card-usb`): when the host ejects it, or the
//! USB is disconnected, and there is a new firmware file in it, the machine is restarted for its boot
//! loader to install it. Never in a job nor in motion: it waits for the machine to be idle
use crate::hwa;
use crate::processing::GCodeProcessor;
use embassy_time::{Duration, Timer};
use hwa::{EventFlags, HwiContract};

/// How long the machine is idle before the restart: more than the pauses of a job sent by the host
const IDLE: Duration = Duration::from_secs(3);
const PERIOD: Duration = Duration::from_millis(100);

/// Whether nothing is running
pub fn is_idle(flags: EventFlags) -> bool {
    let running = EventFlags::JOB_PRINTING | EventFlags::JOB_PAUSED | EventFlags::MOVING | EventFlags::HOMING;
    !flags.intersects(running) && (!cfg!(feature = "with-motion") || flags.contains(EventFlags::MOV_QUEUE_EMPTY))
}

#[embassy_executor::task(pool_size = 1)]
pub async fn task_card_update(processor: GCodeProcessor, card: hwa::types::SDCardController) -> ! {
    let mut wanted = None;
    // Nothing has run yet: the host gets the card at full speed from the start, when it mounts it
    let mut idle = IDLE;
    loop {
        Timer::after(PERIOD).await;
        let flags = processor.event_bus.get_status().await;
        if is_idle(flags) {
            idle = (idle + PERIOD).min(IDLE);
        } else {
            idle = Duration::from_ticks(0);
        }
        // The host gets the card at full speed only with the machine idle
        #[cfg(feature = "with-sd-card-usb")]
        hwa::sd_card_usb::share::set_busy(idle < IDLE);
        if let Some(files) = hwa::sd_card::take_update_request() {
            wanted = Some(files);
            // A file selected (`M23`) and not started is a job too
            if flags.intersects(EventFlags::JOB_PRINTING | EventFlags::JOB_PAUSED) {
                processor
                    .write_all("echo: SD card: a new firmware in it waits for the end of the job (M524 aborts it)\n")
                    .await;
            }
        }
        if idle < IDLE {
            continue;
        }
        for file in wanted.take().unwrap_or_default() {
            if !card.has_file(file).await {
                continue;
            }
            processor.write_all("echo: New firmware in the SD card: restarting to install it\n").await;
            // The message goes out first
            Timer::after(PERIOD).await;
            hwa::Contract::sys_reset();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_an_idle_machine_restarts() {
        let idle = EventFlags::SYS_READY | EventFlags::MOV_QUEUE_EMPTY;
        assert!(is_idle(idle));
        for busy in [EventFlags::JOB_PRINTING, EventFlags::JOB_PAUSED, EventFlags::MOVING, EventFlags::HOMING] {
            assert!(!is_idle(idle | busy));
        }
        #[cfg(feature = "with-motion")]
        assert!(!is_idle(EventFlags::SYS_READY), "moves are queued");
    }
}
