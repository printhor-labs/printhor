//! The probing cycles of the RS274NGC dialect (`G38.2` to `G38.5`): a straight move that ends where the
//! probe input changes.
//!
//! The probe input is the one of the Z end-stop (where the boards wire the probe): a touch plate or a
//! 3D probe on it. It is read at every tick before stepping, as in the homing, so the machine stops in
//! the step where it changed: the position reported is the one of the contact. A BLTouch has to be
//! deployed first (`M401`), and stowed after (`M402`).
use super::{CodeExecutionFailure, CodeExecutionResult, CodeExecutionSuccess, FXYZ, GCodeProcessor, HaltReason, rs274};
use crate::hwa;
use core::sync::atomic::{AtomicBool, Ordering};
use hwa::controllers::motion_control::STEP_DRIVER;
use hwa::drivers::motion_driver::ProbeStop;
use hwa::math::{self, Real, TVector};
use hwa::{CommChannel, EventFlags};

/// GRBL's alarms: the probe input was already as the cycle ends, or it never changed
const ALARM_INITIAL: &str = "ALARM:4\n";
const ALARM_NOT_FOUND: &str = "ALARM:5\n";

/// A probing move runs: it cannot be held
static PROBING: AtomicBool = AtomicBool::new(false);

/// Whether a probing move runs
pub(crate) fn active() -> bool {
    PROBING.load(Ordering::Relaxed)
}

impl GCodeProcessor {
    /// `G38.<mode>` to `target` (absolute, G-code frame) at its feed rate: `2` and `3` until the contact,
    /// `4` and `5` until the contact is lost. `2` and `4` halt the machine when nothing changed on the
    /// way (what follows would work from a wrong origin), `3` and `5` go on.
    pub(crate) async fn probe_towards(
        &self,
        channel: CommChannel,
        order_num: u32,
        target: &FXYZ,
        mode: u8,
    ) -> CodeExecutionResult {
        self.require_motion_ready(channel).await?;
        self.wait_for_motion_idle().await;
        if self.event_bus.has_flags(EventFlags::HOMING).await {
            return Err(CodeExecutionFailure::BUSY);
        }
        if !self.motion_planner.motion_status().get_last_planned_position().is_set {
            return Err(CodeExecutionFailure::HomingRequired);
        }
        let release = mode >= 4;
        // At once: the last window of the motion may still play
        STEP_DRIVER.flush().await;
        let result = match self.motion_planner.step_actuator().end_stop_triggered(hwa::CoordSel::Z) != release {
            true => ProbeStop::AlreadyThere,
            false => {
                // In a straight line of the motors: without the correction of the bed mesh
                #[cfg(feature = "with-mesh-leveling")]
                let leveled = self
                    .change_mesh(order_num, |m| {
                        let enabled = m.is_enabled();
                        m.set_enabled(false);
                        enabled
                    })
                    .await;
                let result = self.probe_line(order_num, target, release).await;
                #[cfg(feature = "with-mesh-leveling")]
                if leveled {
                    self.change_mesh(order_num, |m| m.set_enabled(true)).await;
                }
                result
            }
        };
        if result == ProbeStop::Aborted {
            // Somewhere along the move
            self.motion_planner.motion_status().invalidate_position();
            return Err(CodeExecutionFailure::HomingRequired);
        }
        let found = result == ProbeStop::Found;
        let alarm = match result {
            ProbeStop::AlreadyThere => Some(ALARM_INITIAL),
            ProbeStop::NotFound if matches!(mode, 2 | 4) => Some(ALARM_NOT_FOUND),
            _ => None,
        };
        let position = self.motion_planner.motion_status().get_current_position().world_pos;
        rs274::state().await.set_probed(&position, found);
        // A step of a block has no channel of its own: every host, as its other messages
        let line = self.probed_line().await;
        self.write_all(line.as_str()).await;
        if let Some(_alarm) = alarm {
            #[cfg(grbl_replies)]
            self.write_all(_alarm).await;
            self.emergency_stop(HaltReason::ProbingFailed).await;
            return Err(CodeExecutionFailure::Halted);
        }
        Ok(CodeExecutionSuccess::OK)
    }

    /// The move of [Self::probe_towards], and the position where it ended
    async fn probe_line(&self, order_num: u32, target: &FXYZ, release: bool) -> ProbeStop {
        let status = self.motion_planner.motion_status();
        let start = status.get_current_position().world_pos;
        let mut delta: TVector<Real> = TVector::new();
        let to: TVector<Real> = target.into();
        to.foreach_values(|coord, v| {
            let d = *v - start.get_coord(coord).unwrap_or(math::ZERO);
            if !d.is_zero() {
                delta.set_coord(coord, Some(d));
            }
        });
        // mm/min to mm/s
        let speed = target.f.unwrap_or(math::ZERO) / Real::from_lit(60, 0);
        PROBING.store(true, Ordering::Relaxed);
        let (result, moved) = self
            .motion_planner
            .motion_driver()
            .lock()
            .await
            .probe_move(self.motion_planner.motion_config(), &delta, speed, release)
            .await;
        PROBING.store(false, Ordering::Relaxed);
        // Not planned: where the steps done took it
        let mut reached: TVector<Real> = TVector::new();
        moved.foreach_values(|coord, d| {
            if let Some(from) = start.get_coord(coord) {
                reached.set_coord(coord, Some(from + *d));
            }
        });
        let position = status.get_current_position().complete_and_project(&reached);
        status.update_current_position(order_num, &position);
        status.update_last_planned_position(order_num, &position);
        result
    }
}
