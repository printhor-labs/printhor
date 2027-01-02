//! Step 8: verify and adjust the machine. Guided tests over the serial console, in the order a
//! new machine needs them ([ORDER]): end-stops, directions, speed, positioning, leveling, heaters,
//! extrusion. Each one says what to look at, sends a few G-codes and asks what happened; what it
//! finds can be applied at once (`M92`, `M851`... then `M500`) and to the configuration (the next
//! build).
//!
//! Safety first (see `studio_core::verify`):
//! - a STOP button (and the Esc key) always visible: `M112` past the queue of commands, whatever
//!   runs; then everything is off and the position lost, until Resume (`M999`) and a new homing;
//! - no move until the position is known: homed (`G28`), or set by hand in the middle of every
//!   axis (`G92`) for the direction test, which runs before any homing; releasing the motors or
//!   stopping forgets it. printhor reports whether it is homed (`M114 H`, read on connecting and by
//!   the actions): homed already, nothing asks for a homing, and the Home buttons home only when
//!   needed (`G28 O`), but where a fresh homing is the point (the speed test, the positioning
//!   check, the bed mesh) and after a new probe Z offset (Z0 comes from the homing);
//! - short, slow, relative moves (the firmware keeps them inside the travel), capped temperatures,
//!   and the heaters turned off when leaving the page.

use leptos::prelude::*;
use leptos::task::spawn_local;
use std::collections::BTreeSet;
use std::future::Future;
use studio_core::BuildSpec;
use studio_core::format::trimmed;
use studio_core::geometry::{GeometryLayout, XYZ, XYZ_LETTERS};
use studio_core::mcu;
use studio_core::settings::gcode_number;
use studio_core::thermistor::{Advice, Calibration, Measurement, Refusal, calibrate, parse_value, pull_up_param};
use studio_core::verify::{
    self, Endstops, JOG_FEED, JOG_FEED_Z, Limits, Temps, ThermistorState, e_steps, middle_of_travel,
    CornerReading, MeshReport, TRAMMING_INSET, TRAMMING_TOLERANCE, parse_m105, parse_m114, parse_m119, parse_m802, parse_mesh, parse_pid,
    parse_probe, parse_probe_offset, parse_probe_z, plausible_room_temp, probe_points, probe_z_after_paper, shift_origin, spread,
    tramming_corners, tramming_plan, turned_the_other_way, BedScrews, MeshCheck, ScrewTurn, TrammingPlan, PROBE_REPEATABILITY, SCREW_PITCHES,
    mesh_check, Dynamics, Extrusion, NOZZLES, Retraction, SpeedProfile, dynamics_command, extruder_dynamics, limits_mismatch,
    speed_test_home, speed_test_moves, speed_test_z_stroke,
};

use crate::app::{Studio, use_studio};
use crate::console::{self, LineKind, SHORT_TIMEOUT_MS, read_report, request as send, send_all};
use crate::glue;
use crate::machine::{SafetyBar, powered, save, with_save};
use crate::pages::{IndexEntry, PageHead, RouteLink, SectionIndex, tip};
use crate::route::{Route, Step};
use crate::storage::{self, machine_key};
use crate::ui::{Modal, Note, answer_button, choice_button, note_view, temperature_input};

mod sd_job;

/// The steps of the jog buttons (mm), on every axis
const JOG_STEPS: [f64; 6] = [-10.0, -1.0, -0.1, 0.1, 1.0, 10.0];
/// The finer Z steps of the paper tests (mm), besides [JOG_STEPS]
const JOG_PAPER_STEPS: [f64; 2] = [-0.02, 0.02];
/// Long commands (a homing, a 100 mm extrusion): every line of the board restarts the wait
const LONG_MS: u32 = 180_000;

/// The sections, in their order (their number is their place, also when a build leaves some out):
/// the motion checked first (end-stops, directions, speed) with its own homing, then the
/// positioning, the leveling and the heaters, and the extrusion once homed, leveled and the PID tuned
const ORDER: [&str; 12] = ["start", "endstops", "direction", "speed", "positioning", "mcu", "leveling", "heaters", "extrusion", "laser-spindle", "finish", "sd-job"];

/// The number of a section ([ORDER])
fn number(id: &str) -> usize {
    ORDER.iter().position(|s| *s == id).unwrap_or(0)
}

/// Why what needs the position cannot run: it is not known
fn not_homed() -> String {
    t!("The position is not known: home first (Home, G28).")
}

/// Homes every axis: [verify::HOME_IF_NEEDED] (nothing moves when the board is homed already),
/// else a real homing (`G28`) when `forced` or the homing of the board is stale ([Ctx::rehome]).
/// `wrap`: the commands around ([powered], [unleveled]). `Ok(true)` when it homed
async fn home_every_axis(ctx: Ctx, forced: bool, wrap: impl Fn(Studio, Vec<String>) -> Vec<String>) -> Result<bool, String> {
    let studio = ctx.studio;
    let real = forced || ctx.rehome.get_untracked();
    let g28 = if real { "G28" } else { verify::HOME_IF_NEEDED };
    console::comment(studio, match real {
        true => t!("Homing first: Z0 from a fresh homing"),
        false => t!("Homing first, unless homed already"),
    });
    let reply = send_all(studio, &wrap(studio, vec![g28.into(), "M400".into()]), LONG_MS).await?;
    ctx.rehome.set(false);
    ctx.homed.set(true);
    ctx.middle.set(false);
    Ok(real || verify::homed_now(&reply))
}

/// The label of a Home button: what it sends
fn home_label(forced: bool) -> String {
    match forced {
        true => t!("Home (G28)"),
        false => t!("Home (G28 O)"),
    }
}

/// The tooltip of a Home button (and why it waits, when it does)
fn home_tip(ctx: Ctx, forced: bool) -> String {
    let what = match forced {
        true => t!("Homes every axis (G28), also when the board is homed already: this step starts from a fresh homing"),
        false => t!("Homes every axis only when the board is not homed yet (G28 O): nothing moves when it is"),
    };
    tip(&what, ctx.blocked())
}

/// Why an extrusion waits: the hot-end is not at its temperature
fn cold() -> String {
    t!("Heat the hot-end first and wait until it reaches the temperature (Heat, M104).")
}

/// Why the laser (or the spindle) cannot be used yet: it is not the tool selected over the mark
fn tool_not_selected() -> String {
    t!("Bring the laser/spindle to the mark first (Laser/spindle to the mark).")
}

/// Why a move needs the tool at a corner first
fn not_at_corner() -> String {
    t!("Go to a point first: the home point or a corner (their buttons).")
}

/// The state of the session, shared by the sections
#[derive(Clone, Copy)]
struct Ctx {
    studio: Studio,
    /// What runs now (the buttons wait meanwhile)
    busy: RwSignal<Option<String>>,
    /// After STOP: everything is off until Resume
    stopped: RwSignal<bool>,
    /// The Cancel of what runs is stopping it (the buttons wait meanwhile)
    cancelling: RwSignal<bool>,
    /// What the Cancel of what runs sends after its quick stop (the heater of an autotune off)
    undo: StoredValue<Vec<String>>,
    /// What runs was cancelled (its note says so)
    cancelled: StoredValue<bool>,
    /// The position is known: homed (by the page, or as the board reports it)
    homed: RwSignal<bool>,
    /// The homing of the board is stale (a new probe Z offset: Z0 comes from the homing), whatever
    /// it reports: the next homing is a real one (`G28`, not `G28 O`)
    rehome: RwSignal<bool>,
    /// The position is known: set by hand in the middle of the axes (direction test)
    middle: RwSignal<bool>,
    /// The probe offset of the board (`M851`: X, Y, Z), as last read or set by a test: its EEPROM
    /// may keep another one than the configuration. Forgotten without a connection
    probe_offset: RwSignal<Option<[Option<f64>; 3]>>,
    /// A test set a temperature: the heaters are turned off when leaving
    heated: StoredValue<bool>,
    /// The configuration changed during the calibration: build and flash again
    changed: RwSignal<bool>,
    /// The page is shown (the polls end with it)
    alive: StoredValue<bool>,
    /// The sections the user marked done (kept in the browser, by machine)
    done: RwSignal<BTreeSet<String>>,
    /// The machine the progress belongs to (the name of the configuration)
    machine: StoredValue<String>,
}

impl Ctx {
    fn idle(&self) -> bool {
        self.blocked().is_none()
    }

    /// Why nothing can be sent now, if it cannot (the tooltip of the controls that wait)
    fn blocked(&self) -> Option<String> {
        if self.stopped.get() {
            return Some(t!("Stopped (STOP): press Resume (M999) first."));
        }
        if self.cancelling.get() {
            return Some(t!("Wait: what was running is being cancelled."));
        }
        if let Some(what) = self.busy.get() {
            return Some(t!("Busy: {what}. Wait until it ends, or cancel it.", what = what));
        }
        // A task of the console: the head bar (park, home, Z), the settings applied, a print
        self.studio.console.closed_reason().or_else(|| self.studio.console.busy_reason())
    }

    /// Why the axes cannot move now, if they cannot: waiting, or the position not known
    fn move_blocked(&self) -> Option<String> {
        self.blocked().or_else(|| (!self.homed.get() && !self.middle.get()).then(not_homed))
    }

    /// Why what needs a homing cannot run now, if it cannot: waiting, or not homed
    fn home_blocked(&self) -> Option<String> {
        self.blocked().or_else(|| (!self.homed.get()).then(not_homed))
    }

    /// Cancels what runs: a quick stop (`M410`) past the queue of commands, whatever it waits for
    /// (a probing, a homing, a move), the machine kept on; then what the action left to undo
    fn cancel(&self) {
        let ctx = *self;
        if ctx.busy.get_untracked().is_none() || ctx.stopped.get_untracked() || ctx.cancelling.get_untracked() {
            return;
        }
        ctx.cancelling.set(true);
        ctx.cancelled.set_value(true);
        let undo = ctx.undo.get_value();
        spawn_local(async move {
            let _ = console::quick_stop(ctx.studio, &undo).await;
            ctx.cancelling.try_set(false);
        });
    }

    fn can_move(&self) -> bool {
        self.move_blocked().is_none()
    }

    /// The position is no longer known (motors released, stopped)
    fn forget_position(&self) {
        self.homed.set(false);
        self.middle.set(false);
    }

    /// Whether the board is homed, as it reports it ([Console::homed](crate::console::Console)):
    /// not while its homing is stale ([Ctx::rehome]). Set only when it changes: what follows the
    /// homing (the tramming forgets its corner) does not react to every report
    fn board_homed(&self, homed: bool) {
        let homed = homed && !self.rehome.get_untracked();
        if self.homed.get_untracked() != homed {
            self.homed.set(homed);
        }
    }

    /// The page is still shown. The background loops wake up after a sleep, maybe once the page
    /// (and its signals) is gone: they ask this first, which never panics
    fn alive(&self) -> bool {
        self.alive.try_get_value().unwrap_or(false)
    }

    fn is_done(&self, section: &str) -> bool {
        self.done.with(|d| d.contains(section))
    }

    /// Marks a section done (or not), kept in the browser
    fn set_done(&self, section: &str, on: bool) {
        self.done.update(|d| {
            if on {
                d.insert(section.to_string());
            } else {
                d.remove(section);
            }
        });
        self.done.with_untracked(|d| storage::store_verify_done(&self.machine.get_value(), d));
    }

    /// Sends commands in the background, without a note (a section marked done turns off what it
    /// left running: the heaters, the fan, the probe). They queue after whatever runs
    fn quietly(&self, commands: Vec<String>) {
        let studio = self.studio;
        if self.stopped.get_untracked() || !studio.console.is_open() {
            return;
        }
        spawn_local(async move {
            let _ = send_all(studio, &commands, SHORT_TIMEOUT_MS).await;
        });
    }
}

/// The title of a section of the page ([ORDER])
fn section_title(studio: Studio, id: &str) -> String {
    match id {
        "start" => t!("Before you start"),
        "endstops" => t!("End-stops"),
        "direction" => t!("Directions"),
        "speed" => t!("Speed and acceleration"),
        "positioning" => t!("Positioning"),
        "mcu" => t!("MCU performance"),
        "leveling" => match studio.has_feature("with-mesh-leveling") {
            true => t!("Leveling and bed mesh"),
            false => t!("Leveling"),
        },
        "heaters" => t!("Heaters"),
        "extrusion" => t!("Extrusion"),
        "laser-spindle" => t!("Laser/spindle tool"),
        "finish" => t!("Save"),
        "sd-job" => t!("Job of the SD card"),
        _ => String::new(),
    }
}

/// Where an action of the page runs: its section ([ORDER]) and its step there (empty: a control of
/// the section itself). See [Doing]
#[derive(Clone, Copy, Debug, PartialEq)]
struct At {
    section: &'static str,
    step: &'static str,
}

const fn at(section: &'static str, step: &'static str) -> At {
    At { section, step }
}

impl At {
    /// The action `label` (what runs, shown while it runs) here, for `purpose`
    fn doing(self, label: String, purpose: String) -> Doing {
        Doing { at: self, label, purpose }
    }
}

/// What an action does, where and what for: its label shows while it runs, and all of it goes to
/// the console log as a comment before its commands (see [console::comment]): the log tells which
/// test, which step and what for each command was sent
struct Doing {
    at: At,
    label: String,
    purpose: String,
}

impl Doing {
    /// The comment of the console log: `6. Leveling and bed mesh › step 7 › Going to a corner:
    /// <purpose>`
    fn comment(&self, studio: Studio) -> String {
        let section = format!("{}. {}", number(self.at.section), section_title(studio, self.at.section));
        match self.at.step.is_empty() {
            true => t!("{section} \u{203a} {action}: {purpose}", section = section, action = self.label.clone(), purpose = self.purpose.clone()),
            false => t!("{section} \u{203a} step {step} \u{203a} {action}: {purpose}", section = section, step = self.at.step, action = self.label.clone(), purpose = self.purpose.clone()),
        }
    }
}

/// Runs an action: one at a time, its result (or why it failed) in `note`
fn act<F, Fut>(ctx: Ctx, doing: Doing, note: Note, f: F)
where
    F: FnOnce() -> Fut + 'static,
    Fut: Future<Output = Result<String, String>> + 'static,
{
    act_undoing(ctx, doing, note, Vec::new(), f)
}

/// [act], with what its Cancel sends after the quick stop (`undo`): the quick stop only ends the
/// motion
fn act_undoing<F, Fut>(ctx: Ctx, doing: Doing, note: Note, undo: Vec<String>, f: F)
where
    F: FnOnce() -> Fut + 'static,
    Fut: Future<Output = Result<String, String>> + 'static,
{
    if ctx.busy.get_untracked().is_some() || ctx.stopped.get_untracked() || ctx.cancelling.get_untracked() {
        return;
    }
    // Before its commands: which test, which step and what for
    console::comment(ctx.studio, doing.comment(ctx.studio));
    ctx.busy.set(Some(doing.label));
    ctx.undo.set_value(undo);
    ctx.cancelled.set_value(false);
    note.set(None);
    spawn_local(async move {
        let result = f().await;
        // The page may be gone meanwhile (its signals with it)
        ctx.busy.try_set(None);
        // Not homed (the page thinks): maybe the board is (homed from the console, or by a print)
        if matches!(&result, Err(e) if e.contains("HomingRequired")) {
            ctx.homed.try_set(false);
        } else if ctx.alive() && !ctx.homed.get_untracked() && !ctx.stopped.get_untracked() {
            ctx.quietly(vec![verify::HOMED_REPORT.into()]);
        }
        match result {
            Ok(text) => {
                note.try_set((!text.is_empty()).then_some((true, text)));
            }
            Err(_) if ctx.cancelled.try_get_value().unwrap_or(false) => {
                note.try_set(Some((false, t!("Cancelled."))));
            }
            // The STOP said it already
            Err(e) if e == "stopped" => {}
            Err(e) => {
                note.try_set(Some((false, explain(&e))));
            }
        }
    });
}

/// What a failed command means, in words (printhor's error names)
fn explain(error: &str) -> String {
    if error.contains("PowerRequired") {
        t!("The machine has no power: turn it on (Before you start). {error}", error = error)
    } else if error.contains("HomingRequired") {
        t!("The position is not known: home first (Positioning), or set the middle (Directions). {error}", error = error)
    } else if error.contains("SYS_ALARM") || error.contains("halted") {
        t!("The machine is halted: resume (M999) after checking it. {error}", error = error)
    } else {
        error.to_string()
    }
}

/// The commands of a move before the leveling (the sections before it, and its homing and paper
/// test): [powered], with the bed mesh off first (`M420 S0`) on a build with it
fn unleveled(studio: Studio, commands: Vec<String>) -> Vec<String> {
    match studio.has_feature("with-mesh-leveling") {
        true => powered(studio, std::iter::once(verify::MESH_OFF.to_string()).chain(commands).collect()),
        false => powered(studio, commands),
    }
}

/// The extruders of the build (`T0`...): 0 without an E axis
fn extruders(studio: Studio) -> usize {
    studio.with_resolved(|r| r.extruders()).unwrap_or(1)
}

/// The highest temperatures the tests set: what printhor accepts, from the max temperatures of the
/// build
fn limits(studio: Studio) -> Limits {
    studio.with_resolved(Limits::of).unwrap_or_default()
}

/// The commands that turn every heater of the build off
fn heaters_off(studio: Studio) -> Vec<String> {
    verify::heaters_off(studio.has_feature("with-hot-end"), extruders(studio), studio.has_feature("with-hot-bed"), studio.has_feature("with-chamber"))
}

/// Whether the build has the laser/spindle tool of an FDM machine (its offset from the probe, or
/// from the nozzle without one)
fn has_laser_spindle_tool(studio: Studio) -> bool {
    studio
        .with_resolved(|r| r.params().iter().any(|p| p.name == studio_core::machine::targets::LASER_SPINDLE_OFFSET))
        .unwrap_or(false)
}

/// Whether the build extrudes: an E axis and a hot-end (the extrusion section)
fn has_extrusion(studio: Studio) -> bool {
    studio.has_feature("with-e-axis") && studio.has_feature("with-hot-end")
}

/// Whether the build has a heater
fn has_heaters(studio: Studio) -> bool {
    studio.has_feature("with-hot-end") || studio.has_feature("with-hot-bed") || studio.has_feature("with-chamber")
}

/// Whether the MCU bench shows: the advanced view, a moving build with its metrics or its
/// micro-benchmarks
fn mcu_bench(studio: Studio) -> bool {
    studio.advanced.get() && studio.has_feature("with-motion") && (studio.has_feature("motion-metrics") || studio.has_feature("mcu-bench"))
}

fn layout(studio: Studio) -> Option<GeometryLayout> {
    studio.with_resolved(|r| r.geometry_layout())
}

/// The value of a vector parameter for an axis in this build
fn axis_value(studio: Studio, name: &str, axis: &str) -> Option<f64> {
    studio.with_resolved(|r| r.axis(name, axis)).flatten()
}

/// The value of a boolean parameter in this build
fn flag(studio: Studio, name: &str) -> bool {
    studio.with_resolved(|r| r.flag(name)).unwrap_or(false)
}

/// The value of a number parameter in this build
fn scalar(studio: Studio, name: &str) -> Option<f64> {
    studio.with_resolved(|r| r.scalar(name)).flatten()
}

/// Sets a boolean parameter in the configuration (back to the default: no override)
fn set_flag(ctx: Ctx, name: &str, value: bool) {
    ctx.studio.update_spec_with_catalog(|s, catalog| s.set_value(catalog, name, None, if value { "true" } else { "false" }));
    ctx.changed.set(true);
}

/// Sets a numeric parameter in the configuration (back to the default: no override)
fn set_number(ctx: Ctx, name: &str, value: f64) {
    ctx.studio.update_spec_with_catalog(|s, catalog| s.set_number(catalog, name, None, value));
    ctx.changed.set(true);
}

/// The PID parameters (Kp, Ki, Kd) of a heater as `M303 E` numbers it: the hot-end of an extruder
/// (0...), the bed (-1), the chamber (-2). `None`: a hot-end past T3, which takes the first's
fn pid_params(heater: i32) -> Option<[String; 3]> {
    let prefix = match heater {
        -2 => "CHAMBER".to_string(),
        -1 => "HOT_BED".to_string(),
        0 => "HOT_END".to_string(),
        1..=3 => format!("HOT_END_{heater}"),
        _ => return None,
    };
    Some(["KP", "KI", "KD"].map(|k| format!("{prefix}_PID_{k}")))
}

/// Sets one axis of a vector parameter in the configuration (back to the default: no override)
fn set_axis(ctx: Ctx, name: &str, axis: &str, value: f64) {
    ctx.studio.update_spec_with_catalog(|s, catalog| s.set_number(catalog, name, Some(axis), value));
    ctx.changed.set(true);
}

/// Sets the geometry of the configuration
fn set_layout(ctx: Ctx, layout: GeometryLayout) {
    let (Some(catalog), Some(spec)) = (ctx.studio.catalog.get_untracked(), ctx.studio.spec.get_untracked()) else { return };
    let updated = {
        let Ok(r) = spec.resolve(&catalog) else { return };
        let mut updated = spec.clone();
        updated.set_geometry(&r, layout);
        updated
    };
    ctx.studio.spec.set(Some(updated));
    ctx.changed.set(true);
}

/// The current position (`M114`)
async fn position(studio: Studio) -> Result<[Option<f64>; 4], String> {
    Ok(parse_m114(&send(studio, "M114", SHORT_TIMEOUT_MS).await?))
}

/// The latest temperatures in the console (`M105`, and the reports of `M303`)
fn temps(studio: Studio) -> Temps {
    studio.console.log.lines.with(|log| {
        log.iter()
            .rev()
            .filter(|l| matches!(l.kind, LineKind::Received | LineKind::Ok) && l.text.contains("T:"))
            .map(|l| parse_m105(&[l.text.as_str()]))
            .find(Temps::any)
            .unwrap_or_default()
    })
}

/// The tool to probe offset the board uses now (`M851`: X, Y, Z), which its EEPROM may have
/// changed from the configuration's
async fn board_probe_offset(studio: Studio) -> Result<Option<[Option<f64>; 3]>, String> {
    Ok(parse_probe_offset(&send(studio, verify::PROBE_OFFSET_QUERY, SHORT_TIMEOUT_MS).await?))
}

/// Polls `M105` while the page is shown and a heater is in use (one per second, when nothing else
/// runs)
fn poll_temperatures(ctx: Ctx, on: RwSignal<bool>) {
    spawn_local(async move {
        while ctx.alive() {
            if on.try_get_untracked().unwrap_or(false) && ctx.busy.get_untracked().is_none() && !ctx.stopped.get_untracked() && ctx.studio.console.is_open() {
                let _ = send(ctx.studio, "M105", SHORT_TIMEOUT_MS).await;
            }
            glue::sleep(1000).await;
        }
    });
}

#[component]
pub fn VerifyPage() -> impl IntoView {
    let studio = use_studio();
    if glue::serial_supported() {
        console::find_remembered(studio);
    }
    let ctx = Ctx {
        studio,
        busy: RwSignal::new(None),
        // The board halted (alarm mode), whatever halted it: the STOP here, another page, the board
        stopped: studio.console.halted,
        cancelling: RwSignal::new(false),
        undo: StoredValue::new(Vec::new()),
        cancelled: StoredValue::new(false),
        homed: RwSignal::new(studio.console.homed.get_untracked() == Some(true)),
        rehome: RwSignal::new(false),
        middle: RwSignal::new(false),
        probe_offset: RwSignal::new(None),
        heated: StoredValue::new(false),
        changed: RwSignal::new(false),
        alive: StoredValue::new(true),
        done: RwSignal::new(storage::load_verify_done(&machine_key(studio))),
        machine: StoredValue::new(machine_key(studio)),
    };
    // Another board may be connected next
    Effect::new(move |_| {
        if !studio.console.is_open() {
            ctx.probe_offset.set(None);
            ctx.rehome.set(false);
        }
    });
    // Homed or not, as the board reports it (`M114 H`, `G28 O`): at every report
    Effect::new(move |_| {
        if let Some(homed) = studio.console.homed.get() {
            ctx.board_homed(homed);
        }
    });
    // Halted (a STOP, the board itself): the position is lost, what ran is over
    Effect::new(move |_| {
        if ctx.stopped.get() {
            ctx.forget_position();
            ctx.busy.set(None);
        }
    });
    // Whether the board is homed, when shown connected (it may have been homed meanwhile)
    if studio.console.is_open() {
        ctx.quietly(vec![verify::HOMED_REPORT.into()]);
    }
    let off = heaters_off(studio);
    on_cleanup(move || {
        ctx.alive.set_value(false);
        // Leaving with a heater on: off
        if ctx.heated.get_value() && studio.console.is_open() {
            spawn_local(async move {
                for command in off {
                    let _ = send(studio, &command, SHORT_TIMEOUT_MS).await;
                }
            });
        }
    });
    // The head bar homed: as the homings of the sections
    let head_homed = Callback::new(move |_| {
        ctx.rehome.set(false);
        ctx.homed.set(true);
        ctx.middle.set(false);
    });
    // What the page runs (cancellable), or its cancelling
    let running = Signal::derive(move || match ctx.cancelling.get() {
        true => Some((t!("Cancelling…"), false)),
        false => ctx.busy.get().map(|what| (what, true)),
    });
    let ready = Signal::derive(move || {
        if ctx.homed.get() {
            t!(" Homed.")
        } else if ctx.middle.get() {
            t!(" Position set by hand.")
        } else {
            String::new()
        }
    });

    let sections = move || {
        let shown = [
            ("start", true),
            ("endstops", studio.has_feature("with-endstops")),
            ("direction", true),
            ("speed", true),
            ("positioning", true),
            ("mcu", mcu_bench(studio)),
            ("leveling", studio.has_feature("with-z-axis")),
            ("heaters", has_heaters(studio)),
            ("extrusion", has_extrusion(studio)),
            ("laser-spindle", has_laser_spindle_tool(studio)),
            ("finish", true),
            ("sd-job", studio.has_feature("with-print-job")),
        ];
        shown.into_iter().filter(|(_, on)| *on).map(|(id, _)| (id, section_title(studio, id))).collect::<Vec<_>>()
    };
    let entries = Signal::derive(move || {
        sections()
            .into_iter()
            .map(|(id, label)| IndexEntry::new(id, label, ctx.is_done(id).then(|| "\u{2713}".to_string())))
            .collect()
    });

    view! {
        // Always in sight, in the page head: what runs, the state after a stop, and the STOP
        <PageHead title=Step::Verify.label()>
        <SafetyBar
            prefix="verify"
            blocked=Signal::derive(move || ctx.blocked())
            running=running
            on_cancel=Callback::new(move |_| ctx.cancel())
            ready=ready
            on_stop=Callback::new(move |_| {
                ctx.stopped.set(true);
                ctx.forget_position();
            })
            on_disconnect=Callback::new(move |_| {
                ctx.busy.set(None);
                ctx.forget_position();
            })
            on_homed=head_homed
        />
        </PageHead>
        <div class="with-index">
            <SectionIndex step=Step::Verify entries=entries />
            <div class="sections">
                <StartSection ctx=ctx />
                <Show when=move || studio.has_feature("with-endstops")>
                    <EndstopsSection ctx=ctx />
                </Show>
                <DirectionSection ctx=ctx />
                <SpeedSection ctx=ctx />
                <PositioningSection ctx=ctx />
                <Show when=move || mcu_bench(studio)>
                    <McuSection ctx=ctx />
                </Show>
                <Show when=move || studio.has_feature("with-z-axis")>
                    <LevelingSection ctx=ctx />
                </Show>
                <Show when=move || has_heaters(studio)>
                    <HeatersSection ctx=ctx />
                </Show>
                <Show when=move || has_extrusion(studio)>
                    <ExtrusionSection ctx=ctx />
                </Show>
                <Show when=move || has_laser_spindle_tool(studio)>
                    <LaserSpindleSection ctx=ctx />
                </Show>
                <FinishSection ctx=ctx />
                <Show when=move || studio.has_feature("with-print-job")>
                    <sd_job::SdJobSection ctx=ctx />
                </Show>
            </div>
        </div>
    }
}

/// A section of the page (numbered by its place in [ORDER]), with its "done" check: marking it
/// done runs `on_done` (turns off what the section left running in the background)
fn section(ctx: Ctx, id: &'static str, intro: String, body: impl IntoView + 'static, on_done: impl Fn() + 'static) -> impl IntoView {
    let title = section_title(ctx.studio, id);
    view! {
        <section class="panel verify-section" class:verify-section-done=move || ctx.is_done(id) id=format!("section-{id}") data-spy>
            <header class="panel-head">
                <h2>{format!("{}. {title}", number(id))}</h2>
                <label class="verify-done-check" title=t!("Mark it done when you finish it: it shows what is left (and turns off what it left running)")>
                    <input
                        type="checkbox"
                        id=format!("verify-done-{id}")
                        prop:checked=move || ctx.is_done(id)
                        on:change=move |ev| {
                            let on = event_target_checked(&ev);
                            ctx.set_done(id, on);
                            if on {
                                on_done();
                            }
                        }
                    />
                    {t!("Done")}
                </label>
            </header>
            <div class="panel-body">
                <p class="muted small intro">{intro}</p>
                {body}
            </div>
        </section>
    }
}

/// A step of a test: a number, what to do, its controls
fn step(n: &'static str, text: String, controls: impl IntoView + 'static) -> impl IntoView {
    view! {
        <div class="verify-step">
            <span class="verify-step-n">{n}</span>
            <div class="verify-step-body">
                <p>{text}</p>
                {controls}
            </div>
        </div>
    }
}

#[component]
fn StartSection(ctx: Ctx) -> impl IntoView {
    let studio = ctx.studio;
    let note = RwSignal::new(None);
    let ps_on = studio.has_feature("with-ps-on");
    let firmware = move || {
        studio.console.firmware.get().map(|f| {
            if f.is_printhor() {
                view! { <p class="ok small">{t!("Connected to {name} {version}.", name = f.name.clone(), version = f.version.clone().unwrap_or_default())}</p> }.into_any()
            } else {
                view! { <p class="field-error small">{t!("The board runs {name}, not printhor: these tests are for printhor.", name = f.name.clone())}</p> }.into_any()
            }
        })
    };
    let body = view! {
        <ul class="verify-rules small">
            <li>{t!("Keep a hand near STOP (or the Esc key): it stops the motion and turns the heaters off at once.")}</li>
            <li>{t!("Clear the bed and the travel of the axes. Stay by the machine during every test.")}</li>
            <li>{t!("Follow the sections in order: a motor turning the wrong way must be found before homing.")}</li>
        </ul>
        {step("1", t!("Connect to the board (USB). Everything sent and received shows in the console at the end of this page."), view! {
            <div class="row-actions">
                <button class="btn btn-primary" id="verify-connect" prop:disabled=move || studio.console.is_open() title=move || studio.console.is_open().then(|| t!("Already connected.")) on:click=move |_| console::connect(studio, false)>
                    {move || if studio.console.is_open() { t!("Connected") } else { t!("Connect") }}
                </button>
                // The last port is taken without asking; another one from the picker
                {move || (!studio.console.is_open()).then(|| studio.console.remembered.get()).flatten().map(|port| view! {
                    <button
                        class="btn"
                        id="verify-pick"
                        title=t!("The last port ({port}) is taken without asking: pick another one", port = port)
                        on:click=move |_| console::connect(studio, true)
                    >
                        {t!("Choose another port\u{2026}")}
                    </button>
                })}
            </div>
            {firmware}
        })}
        {ps_on.then(|| step("2", t!("Power the motors and heaters (the power supply of the machine)."), view! {
            <div class="row-actions">
                <button class="btn" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| act(ctx, at("start", "2").doing(t!("Power on"), t!("power supply on")), note, move || async move {
                    send_all(studio, &["M80".into()], SHORT_TIMEOUT_MS).await.map(|_| t!("Powered."))
                })>{t!("Power on (M80)")}</button>
                <button class="btn" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| act(ctx, at("start", "2").doing(t!("Power off"), t!("power supply off")), note, move || async move {
                    ctx.forget_position();
                    send_all(studio, &["M81".into()], SHORT_TIMEOUT_MS).await.map(|_| t!("Powered off."))
                })>{t!("Power off (M81)")}</button>
            </div>
        }))}
        {note_view(note)}
    };
    // The power stays as the user left it
    section(ctx, "start", t!("The tests send G-codes to the running printhor and ask what you see. What they find goes to the board (and saved with M500) and, for the build settings, to the configuration: build and flash again then."), body, || {})
}

/// Releases the motors (the head can be moved by hand): the position is no longer known. `here`:
/// the step it is in (see [Doing])
fn release_button(ctx: Ctx, here: At, note: Note) -> impl IntoView {
    let studio = ctx.studio;
    view! {
        <button class="btn" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| act(ctx, here.doing(t!("Releasing the motors"), t!("to move the axes by hand")), note, move || async move {
            ctx.forget_position();
            send_all(studio, &[verify::MOTORS_OFF.into()], SHORT_TIMEOUT_MS).await.map(|_| t!("Motors released: move the axes by hand."))
        })>{t!("Release the motors (M84)")}</button>
    }
}

#[component]
fn EndstopsSection(ctx: Ctx) -> impl IntoView {
    let studio = ctx.studio;
    let note = RwSignal::new(None);
    let states = RwSignal::new(Endstops::default());
    let watching = RwSignal::new(false);
    // The end-stops seen triggered while watching (they respond)
    let responded = RwSignal::new([false; 3]);
    let axes = move || studio.with_resolved(|r| r.xyz()).unwrap_or([true; 3]);
    let probe = studio.has_feature("with-probe");
    // The steps are numbered after the probe one, when there is a probe (step 0 is the probe)
    let n = move |i: usize| ["1", "2", "3", "4", "5"][i + probe as usize - 1];
    let watch = move |_| {
        if watching.get_untracked() {
            watching.set(false);
            return;
        }
        watching.set(true);
        console::comment(studio, at("endstops", n(1)).doing(t!("Watching the end-stops"), t!("each must read TRIGGERED when pressed")).comment(studio));
        responded.set([false; 3]);
        spawn_local(async move {
            while ctx.alive() && watching.try_get_untracked().unwrap_or(false) && !ctx.stopped.get_untracked() && studio.console.is_open() {
                if ctx.busy.get_untracked().is_none()
                    && let Ok(lines) = send(studio, "M119", SHORT_TIMEOUT_MS).await
                {
                    let s = parse_m119(&lines);
                    states.try_set(s);
                    responded.try_update(|r| {
                        for (i, seen) in r.iter_mut().enumerate() {
                            *seen |= s.get(i) == Some(true);
                        }
                    });
                }
                glue::sleep(400).await;
            }
            watching.try_set(false);
        });
    };
    let chips = move || {
        (0..3)
            .filter(|i| axes()[*i])
            .map(|i| {
                let state = states.get().get(i);
                let (class, text) = match state {
                    Some(true) => ("chip endstop endstop-on", t!("TRIGGERED")),
                    Some(false) => ("chip endstop", t!("open")),
                    None => ("chip endstop muted", "?".to_string()),
                };
                let ok = responded.get()[i];
                view! {
                    <span class=class>
                        <strong>{XYZ_LETTERS[i].to_string()}</strong> " " {text} {ok.then_some(" \u{2713}")}
                    </span>
                }
            })
            .collect_view()
    };
    // At rest, every end-stop must read open: one TRIGGERED is inverted (or the head rests on it)
    let at_rest = RwSignal::new(None::<Endstops>);
    let check_rest = move |_| {
        act(ctx, at("endstops", n(2)).doing(t!("Reading the end-stops"), t!("at rest each one must read open")), note, move || async move {
            let s = parse_m119(&send(studio, "M119", SHORT_TIMEOUT_MS).await?);
            states.set(s);
            at_rest.set(Some(s));
            Ok(String::new())
        })
    };
    let rest_result = move || {
        at_rest.get().map(|s| {
            (0..3)
                .filter(|i| axes()[*i])
                .map(|i| {
                    let name = format!("{}_ENDSTOP_INVERTED", XYZ_LETTERS[i]);
                    let inverted = flag(studio, &name);
                    match s.get(i) {
                        Some(true) => view! {
                            <div class="verify-finding warn-text small">
                                {t!("{axis} reads TRIGGERED with nothing pressing it: its signal is inverted (if the head is not resting on it).", axis = XYZ_LETTERS[i].to_string())}
                                <button class="btn btn-small" on:click={
                                    let name = name.clone();
                                    move |_| set_flag(ctx, &name, !inverted)
                                }>
                                    {t!("Invert the {axis} signal in the configuration", axis = XYZ_LETTERS[i].to_string())}
                                </button>
                            </div>
                        }.into_any(),
                        Some(false) => view! { <div class="ok small">{t!("{axis}: open at rest \u{2713}", axis = XYZ_LETTERS[i].to_string())}</div> }.into_any(),
                        None => view! { <div class="muted small">{t!("{axis}: not reported", axis = XYZ_LETTERS[i].to_string())}</div> }.into_any(),
                    }
                })
                .collect_view()
        })
    };
    // Where each end-stop is: at the lowest or the highest coordinate of its axis (Z homes downwards)
    let side = move |axis: usize| {
        let name = ["X_HOME_TO_MAX", "Y_HOME_TO_MAX"][axis];
        let (question, min, max) = match axis {
            0 => (
                t!("Push the head by hand until the X end-stop triggers. The tool is then at:"),
                t!("The lowest X (the left end)"),
                t!("The highest X (the right end)"),
            ),
            _ => (
                t!("Push the head (or the bed) by hand until the Y end-stop triggers. The tool is then, over the bed, at:"),
                t!("The lowest Y: the front edge of the bed (a moving bed is at the back)"),
                t!("The highest Y: the back edge of the bed (a moving bed is at the front)"),
            ),
        };
        let at_max = move || flag(studio, name);
        view! {
            <div class="verify-choice">
                <span>{question}</span>
                {choice_button(Some(format!("verify-side-{}-min", XYZ_LETTERS[axis])), move || !at_max(), move || set_flag(ctx, name, false), min.clone())}
                {choice_button(Some(format!("verify-side-{}-max", XYZ_LETTERS[axis])), at_max, move || set_flag(ctx, name, true), max.clone())}
            </div>
        }
    };
    let probe_note = RwSignal::new(None);
    let stow = move || {
        act(ctx, at("endstops", n(0)).doing(t!("Stowing the probe"), t!("the pin must go back")), probe_note, move || async move {
            send_all(studio, &["M402".into()], SHORT_TIMEOUT_MS).await.map(|_| t!("Stowed: did the pin go back?"))
        })
    };
    let body = view! {
        {probe.then(|| step(n(0), t!("The probe is the Z end-stop: deploy it (the pin comes out) to test it while watching, and stow it when done. Did the pin come out and go back?"), view! {
            <div class="row-actions">
                <button class="btn" id="verify-probe-deploy" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| act(ctx, at("endstops", n(0)).doing(t!("Deploying the probe"), t!("the pin must come out")), probe_note, move || async move {
                    send_all(studio, &["M401".into()], SHORT_TIMEOUT_MS).await.map(|_| t!("Deployed: did the pin come out?"))
                })>{t!("Deploy (M401)")}</button>
                <button class="btn" id="verify-probe-stow" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| stow()>{t!("Stow (M402)")}</button>
            </div>
            {note_view(probe_note)}
        }))}
        {step(n(1), t!("Release the motors and watch the end-stops: the state of each one shows here, live."), view! {
            <div class="row-actions">
                {release_button(ctx, at("endstops", n(1)), note)}
                <button class="btn btn-primary" id="verify-watch" prop:disabled=move || !studio.console.is_open() || ctx.stopped.get() title=move || studio.console.closed_reason().or_else(|| ctx.stopped.get().then(|| t!("Stopped (STOP): press Resume (M999) first."))) on:click=watch>
                    {move || if watching.get() { t!("Stop watching") } else { t!("Watch the end-stops (M119)") }}
                </button>
            </div>
            <div class="verify-chips">{chips}</div>
        })}
        {step(n(2), t!("Move every head away from its end-stop, then check: every end-stop must read open."), view! {
            <div class="row-actions">
                <button class="btn" id="verify-rest" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=check_rest>{t!("Check at rest")}</button>
            </div>
            {rest_result}
        })}
        {step(n(3), if probe {
            t!("Press each end-stop with a finger (or push the head against it, gently), and push the pin of the deployed probe up: it must read TRIGGERED (\u{2713} once seen). One that never triggers is unplugged or broken.")
        } else {
            t!("Press each end-stop with a finger (or push the head against it, gently): it must read TRIGGERED (\u{2713} once seen). One that never triggers is unplugged or broken.")
        }, view! { <span></span> })}
        {step(n(4), t!("Tell where each end-stop is, by where the tool is when it triggers (not by which way the bed moves): the homing goes towards it. Z always homes downwards. A homing that later runs away from its end-stop is a motor turning the wrong way (Directions), not an end-stop on the other side."), view! {
            {move || axes()[0].then(|| side(0))}
            {move || axes()[1].then(|| side(1))}
        })}
        {note_view(note)}
    };
    // Done: no more watching, and the probe stowed
    let on_done = move || {
        watching.set(false);
        if probe {
            ctx.quietly(vec!["M402".into()]);
        }
    };
    section(ctx, "endstops", t!("Whether each end-stop responds, reads open at rest (else its signal is inverted) and where it is: at the lowest or the highest position of its axis."), body, on_done)
}

#[component]
fn DirectionSection(ctx: Ctx) -> impl IntoView {
    let studio = ctx.studio;
    let note = RwSignal::new(None);
    let ready = RwSignal::new(false);
    let core_xy = studio.with_resolved(|r| r.kinematics() == studio_core::machine::Kinematics::CoreXy).unwrap_or(false);
    let axes = move || studio.with_resolved(|r| r.xyz()).unwrap_or([true; 3]);
    let set_middle = move |_| {
        act(ctx, at("direction", "2").doing(t!("Setting the middle"), t!("a known position for the test moves")), note, move || async move {
            let layout = layout(studio).ok_or_else(|| t!("No geometry"))?;
            let command = verify::set_position(middle_of_travel(&layout), axes());
            send_all(studio, &unleveled(studio, vec![command]), SHORT_TIMEOUT_MS).await?;
            ctx.middle.set(true);
            Ok(t!("The middle is set: the test moves stay well inside the travel."))
        })
    };
    let answers = RwSignal::new([None::<bool>; 3]);
    let axis_test = move |i: usize| {
        let axis = XYZ_LETTERS[i];
        let (good, bad) = match i {
            0 => (t!("To the right"), t!("To the left")),
            1 => (t!("The nozzle towards the back of the bed (a moving bed comes towards you)"), t!("The opposite")),
            _ => (t!("Up: the nozzle away from the bed"), t!("Down")),
        };
        let invert = format!("INVERT_{axis}_DIR");
        let invert_now = invert.clone();
        let mm = if i == 2 { 5.0 } else { 10.0 };
        let feed = if i == 2 { JOG_FEED_Z } else { JOG_FEED };
        view! {
            <div class="verify-axis">
                <button class="btn" id=format!("verify-move-{axis}") prop:disabled=move || !ctx.can_move() title=move || ctx.move_blocked() on:click=move |_| {
                    answers.update(|a| a[i] = None);
                    act(ctx, at("direction", "3").doing(t!("Moving {axis} +{mm} mm", axis = axis.to_string(), mm = mm), t!("it must move the positive way")), note, move || async move {
                        send_all(studio, &unleveled(studio, verify::jog_wait(axis, mm, feed)), LONG_MS).await.map(|_| String::new())
                    })
                }>{t!("Move {axis} +{mm} mm", axis = axis.to_string(), mm = mm)}</button>
                <span class="small">{t!("Which way?")}</span>
                {choice_button(None, move || answers.get()[i] == Some(true), move || answers.update(|a| a[i] = Some(true)), good)}
                {choice_button(None, move || answers.get()[i] == Some(false), move || answers.update(|a| a[i] = Some(false)), bad)}
                {move || match answers.get()[i] {
                    Some(true) => view! { <span class="ok small">"\u{2713}"</span> }.into_any(),
                    Some(false) => {
                        let invert = invert_now.clone();
                        let now = flag(studio, &invert);
                        view! {
                            <button class="btn btn-small btn-primary" on:click=move |_| set_flag(ctx, &invert, !now)>
                                {t!("Invert the {axis} motor in the configuration", axis = axis.to_string())}
                            </button>
                        }.into_any()
                    }
                    None => view! { <span></span> }.into_any(),
                }}
            </div>
        }
    };
    let body = view! {
        {step("1", t!("Release the motors and move every axis by hand to about the middle of its travel (the bed too, on a moving-bed printer)."), view! {
            <div class="row-actions">{release_button(ctx, at("direction", "1"), note)}</div>
        })}
        {step("2", t!("Tell the board it is in the middle: the test moves (10 mm, slow) cannot reach an end."), view! {
            <label class="verify-check">
                <input type="checkbox" id="verify-middle-ready" prop:checked=move || ready.get() on:change=move |ev| ready.set(event_target_checked(&ev)) />
                {t!("Every axis is about the middle, nothing is in the way")}
            </label>
            <div class="row-actions">
                <button class="btn btn-primary" id="verify-set-middle" prop:disabled=move || !ctx.idle() || !ready.get() title=move || ctx.blocked().or_else(|| (!ready.get()).then(|| t!("Tick the box above first: every axis is about the middle."))) on:click=set_middle>{t!("Set the middle (G92)")}</button>
            </div>
        })}
        {step("3", t!("Move each axis and tell which way it went. Seen from the front (ENU), the tool over the work: X+ to the right, Y+ the nozzle towards the back of the bed (a moving bed comes towards you), Z+ up, away from the bed."), view! {
            {move || (0..3).filter(|i| axes()[*i]).map(axis_test).collect_view()}
            {core_xy.then(|| view! {
                <p class="small muted">{t!("Core-XY: a move along a diagonal means the motors are swapped or one is inverted. Invert the motor the table of core_xy.rs tells, build, flash and test again.")}</p>
            })}
            <p class="small muted">{t!("Did not move at all? Check the power, the motor cable and the driver current. A motor inverted in the configuration needs a new build: flash it and test again.")}</p>
        })}
        {note_view(note)}
    };
    section(ctx, "direction", t!("Each motor must move its axis the positive way. Done before any homing: a motor turning the wrong way would drive the head into the frame."), body, || {})
}

/// The extrusion, once homed (the firmware moves nothing, not even the extruder, before; `G28` parks
/// the head at the homing corner, raised after the Z homing: the purge falls there), leveled and the
/// PID tuned: the hot-end heated, the filament purged until it comes out of the nozzle (its
/// direction), the strand looked at (bubbles, an uneven thickness), the oozing stopped by the
/// retraction (its length and speed, saved) and the steps per mm. Every extrusion runs at the speed
/// set, ends with a retraction, as a print does, and gives back the one before first: the filament
/// gone in is known, the retractions included
#[component]
fn ExtrusionSection(ctx: Ctx) -> impl IntoView {
    let studio = ctx.studio;
    let note = RwSignal::new(None);
    let target = RwSignal::new(200.0f64);
    let polling = RwSignal::new(false);
    poll_temperatures(ctx, polling);
    // With more than one extruder, the one tested (`T<n>` before its commands: `M104` and `T:`
    // are the active one's)
    let extruders = extruders(studio);
    let extruder = RwSignal::new(0usize);
    let selected = move |commands: Vec<String>| match extruders > 1 {
        true => std::iter::once(format!("T{}", extruder.get_untracked())).chain(commands).collect(),
        false => commands,
    };
    let hot = move || temps(studio).hot_end;
    let warm = move || hot().is_some_and(|h| h.target > 0.0 && (h.current - h.target).abs() < 4.0);
    let heat = move |_| {
        let t = target.get_untracked().clamp(0.0, limits(studio).hot_end);
        ctx.heated.set_value(true);
        polling.set(true);
        act(ctx, at("extrusion", "2").doing(t!("Heating the hot-end"), t!("hot enough to extrude")), note, move || async move {
            send_all(studio, &powered(studio, selected(vec![verify::hot_end_target(t)])), SHORT_TIMEOUT_MS).await.map(|_| t!("Heating: wait for the temperature below."))
        })
    };
    let pos: Position = RwSignal::new([None; 4]);
    let homed = move || ctx.homed.get();
    let z_after_homing = scalar(studio, "Z_AFTER_HOMING_MM").filter(|z| *z > 0.0).unwrap_or(10.0);
    // The extrusion speed (mm/s of filament), for every extrusion here: the flow any hot-end melts
    // at first, never above the top speed of E on the board (`M203 E`, read with `M503`)
    let usual = Extrusion::default();
    let filament = scalar(studio, "DEFAULT_FILAMENT_DIAMETER_MM").filter(|d| *d > 0.0).unwrap_or(usual.filament);
    // With the volumetric extrusion (`with-volumetric-extrusion`) the lengths are by default of strand
    // out of the nozzle (its diameter from the settings of the calibration tests), as a print gives
    // it; unticked, of filament going into the extruder. The steps per mm test always in filament
    let volumetric_build = studio.has_feature("with-volumetric-extrusion");
    let nozzle = storage::load_print_tests(&machine_key(studio)).common.unwrap_or_default().nozzle;
    let nozzle = if nozzle.is_finite() && nozzle > 0.0 { nozzle } else { 0.4 };
    let out_of_nozzle = RwSignal::new(volumetric_build);
    let units_of = move |on: bool| match volumetric_build && on {
        true => verify::ExtrudeUnits::Nozzle(nozzle),
        false => verify::ExtrudeUnits::Filament,
    };
    let units_note = move || {
        let units = units_of(out_of_nozzle.get());
        let (volume, fed) = (units.volume_of(10.0, filament), units.filament_of(10.0, filament));
        match units {
            verify::ExtrudeUnits::Nozzle(_) => t!("10 mm come out of the nozzle: {volume} mm\u{b3}, {fed} mm of filament go in. The steps per mm test extrudes filament: it measures what goes in.", volume = trimmed(volume, 2), fed = trimmed(fed, 2)),
            verify::ExtrudeUnits::Filament => t!("10 mm of filament go into the extruder: {volume} mm\u{b3}.", volume = trimmed(volume, 2)),
        }
    };
    // Every extrusion of the section with the pressure advance of the board (`M900 K`: the
    // retractions and the recovers are not advanced) or, unticked, without it (`K0` for their
    // moves, the board's back after them): ticked by default in the builds with it
    let pa_build = studio.has_feature("with-pressure-advance");
    let with_pa = RwSignal::new(pa_build);
    let pa_k = RwSignal::new(None::<f64>);
    let e_max = RwSignal::new(None::<f64>);
    let speed_max = move || e_max.get().unwrap_or(verify::MAX_EXTRUDE_SPEED);
    let slow = move || verify::speed_of_flow(verify::EXTRUDE_FLOW, filament, speed_max());
    let speed = RwSignal::new(verify::speed_of_flow(verify::EXTRUDE_FLOW, filament, verify::MAX_EXTRUDE_SPEED));
    let flow = move || verify::extrude_flow(speed.get(), filament);
    // The retraction tried: the configuration's, the board's once read (`M503`: `M207`, `M208`)
    let firmware_retraction = studio.has_feature("with-firmware-retraction");
    let eeprom = studio.has_feature("with-eeprom");
    let retract_length = RwSignal::new(scalar(studio, "DEFAULT_RETRACT_LENGTH_MM").unwrap_or(usual.retract_length));
    let retract_speed = RwSignal::new(scalar(studio, "DEFAULT_RETRACT_SPEED_PS").unwrap_or(usual.retract_speed));
    let recover_speed = RwSignal::new(scalar(studio, "DEFAULT_RECOVER_SPEED_PS").unwrap_or(usual.recover_speed));
    let tried = move || {
        Retraction { length: retract_length.get_untracked(), speed: retract_speed.get_untracked(), recover_speed: recover_speed.get_untracked() }.clamped()
    };
    let shown = move || Retraction { length: retract_length.get(), speed: retract_speed.get(), recover_speed: recover_speed.get() }.clamped();
    // The filament each extruder has retracted (mm): the last extrusion here pulled it back, the
    // next one gives it back first
    let retracted = RwSignal::new(vec![0.0f64; extruders.max(1)]);
    let retracted_now = move || retracted.with(|r| r.get(extruder.get()).copied().unwrap_or(0.0));
    let direction = RwSignal::new(None::<bool>);
    // What the strand looks like: 0 smooth and even, 1 bubbles, 2 thick and thin parts
    let strand = RwSignal::new(None::<u8>);
    let dripping = RwSignal::new(None::<bool>);
    let retract_note = RwSignal::new(None);
    let steps_now = RwSignal::new(None::<f64>);
    // The steps per mm test: the filament that went in (the retractions included), and what is
    // left from the mark to the entrance of the extruder
    let fed = RwSignal::new(None::<f64>);
    let left = RwSignal::new(None::<f64>);
    let new_steps = move || {
        let current = steps_now.get()?;
        e_steps(current, fed.get()?, STEPS_MARK_MM - left.get()?)
    };
    // What the board runs (`M503`): the steps and the top speed of E (the extrusion speed kept
    // below it) and, with `retraction`, its retraction in the inputs
    let take_report = move |report: &studio_core::console::Report, retraction: bool| {
        steps_now.set(report.get("M92").and_then(|w| w.get(&'E').copied()));
        pa_k.set(report.get("M900").and_then(|w| w.get(&'K').copied()).filter(|k| k.is_finite() && *k >= 0.0));
        let max = report.get("M203").and_then(|w| w.get(&'E').copied()).filter(|v| v.is_finite() && *v > 0.0);
        e_max.set(max);
        if let Some(max) = max {
            speed.update(|s| *s = verify::extrude_speed(*s, max));
        }
        if retraction && firmware_retraction {
            let now = tried();
            let board = Extrusion { retract_length: now.length, retract_speed: now.speed, recover_speed: now.recover_speed, ..usual }.with_report(report);
            retract_length.set(board.retract_length);
            retract_speed.set(board.retract_speed);
            recover_speed.set(board.recover_speed);
            dripping.set(None);
        }
    };
    let read_board = move || {
        spawn_local(async move {
            if let Ok(report) = read_report(studio).await {
                take_report(&report, true);
            }
        });
    };
    // Where the homing parks the head, at the default travel speed, without homing again
    let travel = scalar(studio, "DEFAULT_TRAVEL_SPEED_PS").filter(|v| *v > 0.0).unwrap_or(verify::PARK_TRAVEL_FALLBACK);
    // Homed (`G28 O`): the head parked at the homing corner, raised after the Z homing (homed
    // already: moved there); then what the board runs (not its retraction: the inputs keep what
    // was typed)
    let home = move |_| {
        act(ctx, at("extrusion", "1").doing(t!("Homing"), t!("nothing moves, not even the extruder, before it")), note, move || async move {
            let homed = home_every_axis(ctx, false, powered).await?;
            if !homed {
                let layout = layout(studio).ok_or_else(|| t!("No geometry"))?;
                let z_now = position(studio).await?[2];
                send_all(studio, &powered(studio, verify::to_homing_park(&layout, z_after_homing, z_now, travel)), LONG_MS).await?;
            }
            pos.set(position(studio).await?);
            if let Ok(report) = read_report(studio).await {
                take_report(&report, false);
            }
            Ok(match homed {
                true => t!("Homed: the nozzle is parked at the homing corner, raised above the bed."),
                false => t!("Homed already (G28 O): the nozzle went to the homing corner, raised above the bed."),
            })
        })
    };
    // Homed already (here, in another section, before another extrusion): back to where the homing
    // parks the head
    let to_park = move |_| {
        act(ctx, at("extrusion", "1").doing(t!("Going to the homing corner"), t!("the purge falls there")), note, move || async move {
            let layout = layout(studio).ok_or_else(|| t!("No geometry"))?;
            let z_now = position(studio).await?[2];
            send_all(studio, &powered(studio, verify::to_homing_park(&layout, z_after_homing, z_now, travel)), LONG_MS).await?;
            pos.set(position(studio).await?);
            Ok(t!("The nozzle is at the homing corner, at Z {z}: the purged filament falls there.", z = trimmed(z_after_homing, 2)))
        })
    };
    // Feeds `mm` at the extrusion speed as a print does: the last retraction given back, the
    // extrusion, the retraction tried. `into`: where the filament gone in is kept
    let extrude = move |step: &'static str, mm: f64, into: Option<RwSignal<Option<f64>>>| {
        let purpose = match step {
            "3" => t!("which way the filament goes"),
            "4" => t!("the strand must be even"),
            "5" => t!("then retracted: the oozing must stop"),
            _ => t!("measured from the mark: the steps per mm"),
        };
        let n = extruder.get_untracked();
        let recover = retracted.with_untracked(|r| r.get(n).copied().unwrap_or(0.0));
        let retraction = tried();
        let feed = (speed.get_untracked() * 60.0).round().max(1.0);
        // The steps per mm test (`into`) measures the filament that goes in: always in filament
        let units = match into {
            Some(_) => verify::ExtrudeUnits::Filament,
            None => units_of(out_of_nozzle.get_untracked()),
        };
        let without_pa = pa_build && !with_pa.get_untracked();
        act(ctx, at("extrusion", step).doing(t!("Extruding {mm} mm", mm = mm), purpose), note, move || async move {
            // The volumetric extrusion as the units need it for the moves (printhor boots with it
            // off, on with VOLUMETRIC_DEFAULT_ON): back as the board had it after them, also when
            // they fail
            let (volumetric, diameter) =
                send(studio, verify::VOLUMETRIC_QUERY, SHORT_TIMEOUT_MS).await.map(|reply| verify::board_volumetric(&reply)).unwrap_or((false, None));
            if matches!(units, verify::ExtrudeUnits::Nozzle(_)) && diameter.is_none() {
                return Err(t!("The board reports no volumetric extrusion (M200): untick the lengths out of the nozzle to extrude filament."));
            }
            // Without pressure advance: K0 for the moves, the board's back after them, also when
            // they fail (nothing to do when the board has K0)
            let pressure = match without_pa {
                true => {
                    let reply = send(studio, verify::PRESSURE_ADVANCE_QUERY, SHORT_TIMEOUT_MS).await?;
                    let k = verify::board_pressure_advance(&reply)
                        .ok_or_else(|| t!("The board does not report its pressure advance (M900): tick the pressure advance to extrude with the board's."))?;
                    pa_k.try_set(Some(k));
                    verify::without_pressure_advance(k)
                }
                false => None,
            };
            let mut commands = verify::extrude_in(units, mm, feed, recover, &retraction, volumetric, diameter.unwrap_or(filament));
            if let Some([off, _]) = &pressure {
                commands.insert(0, off.clone());
            }
            let moved = send_all(studio, &powered(studio, selected(commands)), LONG_MS).await;
            let restored = match verify::extrude_restore(units, volumetric) {
                Some(command) => send_all(studio, &[command.to_string()], SHORT_TIMEOUT_MS).await.map(|_| ()),
                None => Ok(()),
            };
            let pressure_back = match &pressure {
                Some([_, back]) => send_all(studio, std::slice::from_ref(back), SHORT_TIMEOUT_MS).await.map(|_| ()),
                None => Ok(()),
            };
            // Cancelled or failed midway, what is retracted is not known: the next one gives
            // nothing back
            let pulled = if moved.is_ok() { retraction.length } else { 0.0 };
            retracted.try_update(|r| {
                if let Some(x) = r.get_mut(n) {
                    *x = pulled;
                }
            });
            moved.and(restored).and(pressure_back)?;
            if let Some(into) = into {
                into.try_set(Some(retraction.fed(mm, recover)));
            }
            Ok(String::new())
        })
    };
    // Homed and hot first: the firmware moves nothing before the homing, nor extrudes cold
    let extrude_button = move |step: &'static str, mm: f64, label: String, primary: bool, into: Option<RwSignal<Option<f64>>>| {
        view! {
            <button class="btn" class:btn-primary=primary prop:disabled=move || !ctx.idle() || !homed() || !warm() title=move || ctx.home_blocked().or_else(|| (!warm()).then(cold)) on:click=move |_| extrude(step, mm, into)>{label}</button>
        }
    };
    let set_speed = move |v: f64| {
        speed.set(verify::extrude_speed(v, speed_max()));
        strand.set(None);
    };
    // A speed typed: within the minimum and the top speed (said when capped); not a number, the
    // input shows the speed again
    let type_speed = move |ev: leptos::ev::Event| match event_target_value(&ev).trim().parse::<f64>() {
        Ok(v) => {
            let kept = verify::extrude_speed(v, speed_max());
            if kept < v {
                note.set(Some((false, t!("Capped at {max} mm/s: the top speed of E on the board (M203 E), or of these tests.", max = trimmed(kept, 2)))));
            }
            set_speed(kept);
        }
        Err(_) => speed.update(|_| {}),
    };
    let speed_input = view! {
        <div class="row-actions">
            <label class="small" for="verify-extrude-speed">{t!("Extrusion speed")}</label>
            <input
                class="verify-number"
                type="number"
                id="verify-extrude-speed"
                name="verify-extrude-speed"
                min=gcode_number(verify::MIN_EXTRUDE_SPEED)
                max=move || gcode_number(speed_max())
                step="0.1"
                prop:value=move || gcode_number(speed.get())
                on:change=type_speed
            />
            <span class="small">"mm/s"</span>
            <span class="small muted">{move || t!("{flow} mm\u{b3}/s of {filament} mm filament", flow = trimmed(flow(), 2), filament = trimmed(filament, 2))}</span>
            {move || e_max.get().map(|max| view! {
                <span class="small muted" title=t!("The top speed of E on the board (M203 E): the extrusion never goes above it")>{format!("\u{2264} {}", trimmed(max, 2))}</span>
            })}
        </div>
        <p class="small muted">{t!("Every extrusion of this section runs at this speed (the filament going into the extruder). The default, {flow} mm\u{b3}/s, is what any hot-end melts; faster, it shows where yours stops keeping up (the strand turns thin or uneven).", flow = trimmed(verify::EXTRUDE_FLOW, 2))}</p>
    };
    // The retraction typed, kept: with the firmware retraction on the board (`M207`, `M500` with
    // an EEPROM) and in the configuration; without it, in the settings of the calibration tests
    // (their retractions as E moves) and in the slicer, by hand
    let save_retraction = move |_| {
        let r = tried();
        if !firmware_retraction {
            if !studio_core::print_tests::retraction_in_range(r.length, r.speed) {
                retract_note.set(Some((false, t!("The test settings take a retraction of 0-10 mm at 5-150 mm/s."))));
                return;
            }
            let machine = ctx.machine.get_value();
            let mut tests = storage::load_print_tests(&machine);
            let mut common = tests.common.clone().unwrap_or_default();
            common.retract = r.length;
            common.retract_speed = r.speed;
            tests.common = Some(common);
            storage::store_print_tests(&machine, &tests);
            retract_note.set(Some((true, t!("Retraction {length} mm at {speed} mm/s saved in the test settings (Calibration tests). Set it as the retraction of your slicer too.", length = trimmed(r.length, 2), speed = trimmed(r.speed, 2)))));
            return;
        }
        act(ctx, at("extrusion", "5").doing(t!("Saving the retraction"), t!("the one that stops the oozing")), retract_note, move || async move {
            let commands = verify::firmware_retraction(r.length, r.speed, r.recover_speed);
            send_all(studio, &with_save(studio, commands), SHORT_TIMEOUT_MS).await?;
            set_number(ctx, "DEFAULT_RETRACT_LENGTH_MM", r.length);
            set_number(ctx, "DEFAULT_RETRACT_SPEED_PS", r.speed);
            set_number(ctx, "DEFAULT_RECOVER_SPEED_PS", r.recover_speed);
            Ok(match eeprom {
                true => t!("Retraction {length} mm at {speed} mm/s, recovered at {recover} mm/s: applied, saved on the board (M207, M208, M500) and set in the configuration.", length = trimmed(r.length, 2), speed = trimmed(r.speed, 2), recover = trimmed(r.recover_speed, 2)),
                false => t!("Retraction {length} mm at {speed} mm/s, recovered at {recover} mm/s: applied (M207, M208) and set in the configuration. This board has no EEPROM: build and flash to keep it.", length = trimmed(r.length, 2), speed = trimmed(r.speed, 2), recover = trimmed(r.recover_speed, 2)),
            })
        })
    };
    let micro = move || axis_value(studio, "DEFAULT_MICRO_STEPS_PER_AXIS", "e");
    // The retraction inputs: a change asks for a new check of the oozing
    let retraction_input = move |id: &'static str, label: String, unit: &'static str, value: RwSignal<f64>, max: f64, step: &'static str| {
        view! {
            <label class="small" for=id>{label}</label>
            <input class="verify-number" type="number" id=id name=id min="0" max=max.to_string() step=step prop:value=move || gcode_number(value.get()) on:change=move |ev| {
                if let Ok(v) = event_target_value(&ev).parse::<f64>() {
                    value.set(v);
                    dripping.set(None);
                    retract_note.set(None);
                }
            } />
            <span class="small">{unit}</span>
        }
    };
    let strand_choice = move |id: &'static str, value: u8, label: String| answer_button(Some(id.to_string()), strand, value, label);
    let body = view! {
        {step("1", t!("Home every axis first: the firmware moves nothing, not even the extruder, until the position is known. After the Z homing the nozzle rises {z} mm and parks at the start of the X/Y travel (the homing corner): the purged filament falls there, away from the middle of the bed. Remove what piles up under the nozzle with tweezers (it is hot). Homed already (in another section, or before another extrusion): send the nozzle back there at the travel speed, without homing again.", z = trimmed(z_after_homing, 2)), view! {
            <div class="row-actions">
                <button class="btn btn-primary" id="verify-extrude-home" prop:disabled=move || !ctx.idle() title=move || home_tip(ctx, false) on:click=home>{home_label(false)}</button>
                <button class="btn" id="verify-extrude-park" prop:disabled=move || !ctx.idle() || !homed() title=move || ctx.home_blocked() on:click=to_park>{t!("To the homing corner ({v} mm/s)", v = trimmed(travel, 2))}</button>
                <span class="small mono">{move || position_text(pos)}</span>
                {move || homed().then(|| view! { <span class="ok small">{t!("Homed \u{2713}")}</span> })}
            </div>
        })}
        {step("2", t!("Heat the hot-end to the temperature of your filament (PLA about 200 \u{b0}C). The firmware does not extrude cold."), view! {
            {(extruders > 1).then(|| view! {
                <div class="row-actions">
                    <label for="verify-extruder">{t!("Extruder")}</label>
                    <select id="verify-extruder" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:change=move |ev| {
                        if let Ok(n) = event_target_value(&ev).parse::<usize>() {
                            extruder.set(n);
                            // Its hot-end in `T:` from now on
                            ctx.quietly(vec![format!("T{n}")]);
                        }
                    }>
                        {(0..extruders).map(|n| view! { <option value=n.to_string() prop:selected=move || extruder.get() == n>{format!("T{n}")}</option> }).collect_view()}
                    </select>
                </div>
                <p class="small muted">{t!("Every extruder shares the direction and the steps per mm (M92 E) of the firmware: check each one, the others follow what you set.")}</p>
            })}
            <div class="row-actions">
                {temperature_input("verify-extrude-temperature", t!("Hot-end temperature (\u{b0}C)"), "0", move || limits(studio).hot_end, target, 200.0)}
                <button class="btn btn-primary" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=heat>{t!("Heat (M104)")}</button>
                <button class="btn" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| act(ctx, at("extrusion", "2").doing(t!("Turning the hot-end off"), t!("no more extrusions")), note, move || async move {
                    send_all(studio, &["M104 S0".into()], SHORT_TIMEOUT_MS).await.map(|_| t!("Hot-end off."))
                })>{t!("Off")}</button>
            </div>
            <p class="small">
                {move || hot().map(|h| t!("Hot-end: {current} \u{b0}C (target {target} \u{b0}C)", current = trimmed(h.current, 2), target = trimmed(h.target, 2))).unwrap_or_default()}
                {move || warm().then(|| view! { <span class="ok">" \u{2713}"</span> })}
            </p>
        })}
        {step("3", t!("Purge and direction: with the filament loaded down to the hot-end, extrude until it comes out of the nozzle (again and again if needed: a Bowden tube or an empty hot-end takes a few). Each extrusion ends with a retraction, as a print does."), view! {
            {volumetric_build.then(|| view! {
                <label class="switch-label small">
                    <input type="checkbox" id="verify-extrude-volumetric" prop:checked=move || out_of_nozzle.get() on:change=move |ev| out_of_nozzle.set(event_target_checked(&ev)) />
                    {t!("Volumetric: the lengths are of strand out of the nozzle (\u{2300} {d} mm, from the settings of the calibration tests); unticked, of filament into the extruder", d = trimmed(nozzle, 2))}
                </label>
                <p class="small muted" id="verify-extrude-units">{units_note}</p>
            })}
            <label class="switch-label small" title=move || (!pa_build).then(|| t!("This build has no pressure advance (with-pressure-advance): the extrusions run without it. Enable the feature, build and flash to try them with it."))>
                <input type="checkbox" id="verify-extrude-pressure-advance" prop:disabled=!pa_build prop:checked=move || with_pa.get() on:change=move |ev| {
                    with_pa.set(event_target_checked(&ev));
                    strand.set(None);
                    dripping.set(None);
                } />
                {t!("Pressure advance: every extrusion of this section with the factor of the board (M900 K; never its retraction nor what it gives back); unticked, without it (K0 for their moves, the board's back after them)")}
            </label>
            {move || (pa_build && with_pa.get()).then(|| match pa_k.get() {
                Some(k) if k > 0.0 => view! { <p class="small muted" id="verify-extrude-pa">{t!("K {k} on the board: the extruder leads by K times its speed while it extrudes (the retraction and what it gives back run as without it). Compare the strand and the oozing with it ticked and unticked.", k = trimmed(k, 2))}</p> }.into_any(),
                Some(_) => view! { <p class="small warn-text" id="verify-extrude-pa">{t!("The board has K0: the extrusions run without pressure advance either way. Set it (Calibration tests, the pressure advance test) to compare.")}</p> }.into_any(),
                None => view! { <p class="small muted" id="verify-extrude-pa">{t!("With the factor of the board, read when homing.")}</p> }.into_any(),
            })}
            {speed_input}
            <p class="small"><strong>{t!("The filament must come out of the nozzle.")}</strong></p>
            <div class="row-actions">
                {extrude_button("3", 10.0, t!("Extrude 10 mm"), false, None)}
                {extrude_button("3", 50.0, t!("Extrude 50 mm"), false, None)}
            </div>
            <div class="row-actions">
                <span class="small">{t!("The filament:")}</span>
                {answer_button(Some("verify-filament-out".into()), direction, true, t!("comes out of the nozzle"))}
                {answer_button(Some("verify-filament-back".into()), direction, false, t!("goes back up, out of the extruder"))}
            </div>
            {move || match direction.get() {
                Some(true) => Some(view! { <p class="small ok">{t!("The extruder turns the right way \u{2713}")}</p> }.into_any()),
                Some(false) => {
                    let now = flag(studio, "INVERT_E_DIR");
                    Some(view! {
                        <p class="small warn-text">{t!("The extruder turns the other way: invert it in the configuration, build and flash, and purge again.")}</p>
                        <div class="row-actions">
                            <button class="btn btn-small btn-primary" on:click=move |_| set_flag(ctx, "INVERT_E_DIR", !now)>{t!("Invert the extruder in the configuration")}</button>
                        </div>
                    }.into_any())
                }
                None => None,
            }}
        })}
        {step("4", t!("The extruded filament: extrude 50 mm watching and listening as it comes out, then let it cool and measure it with a caliper at five points. Right, it comes out silent, smooth and glossy (some materials are matte), straight down and equally thick all along: a little thicker than the nozzle (about 0.45 mm from a 0.4 mm nozzle)."), view! {
            <div class="row-actions">
                {extrude_button("4", 50.0, t!("Extrude 50 mm"), false, None)}
                <span class="small muted">{move || t!("at {speed} mm/s ({flow} mm\u{b3}/s)", speed = trimmed(speed.get(), 2), flow = trimmed(flow(), 2))}</span>
            </div>
            <div class="row-actions">
                <span class="small">{t!("The strand:")}</span>
                {strand_choice("verify-strand-even", 0, t!("smooth and even"))}
                {strand_choice("verify-strand-bubbles", 1, t!("bubbles, pops or steam"))}
                {strand_choice("verify-strand-uneven", 2, t!("thick and thin parts"))}
            </div>
            {move || match strand.get() {
                Some(0) => Some(view! { <p class="small ok">{t!("The extrusion is even \u{2713}")}</p> }.into_any()),
                Some(1) => Some(view! {
                    <p class="small warn-text">{t!("Bubbles, crackles or hissing, and steam at the nozzle: something boils in the hot-end. In this order, extruding 50 mm again after each change (at the same speed and temperature, to compare):")}</p>
                    <ol class="verify-rules small">
                        <li>{t!("Water in the filament, the usual cause (PETG, nylon, TPU and an open spool of PLA take it from the air in days). Dry the spool in a filament dryer, or in an oven whose temperature you trust: PLA 45-50 \u{b0}C, TPU 50 \u{b0}C, PETG 65 \u{b0}C, ABS and ASA 80 \u{b0}C, 4 to 6 hours; nylon 70-80 \u{b0}C, 8 to 12 hours. Then keep it in a closed box with desiccant, or print from the dryer.")}</li>
                        <li>{t!("Too hot: lower the hot-end 5-10 \u{b0}C (Heat) and extrude again. Above its range the plastic decomposes and gives off gas; the temperature test (Calibration tests) finds the best one.")}</li>
                        <li>{t!("Only in the first centimetres after the hot-end waited hot: plastic cooked in the nozzle. Purge 50 mm more: the bubbles must go away. Keep it hot for less time without extruding.")}</li>
                        <li>{t!("Still there with dry filament at a normal temperature: the spool itself (a humid or poor batch). Try another one.")}</li>
                    </ol>
                }.into_any()),
                Some(2) => Some(view! {
                    <p class="small warn-text">{t!("The thickness varies (thin and thick parts, pulses, a strand that curls to one side): in this order, extruding 50 mm again after each check:")}</p>
                    <ol class="verify-rules small">
                        <li>
                            {move || t!("Too fast for the hot-end: at {flow} mm\u{b3}/s it may not melt the filament as fast as it is pushed. Halve the speed and extrude again: if it comes out even, that was its melting limit. Print below that flow, or 5-10 \u{b0}C hotter; the maximum flow test (Calibration tests) measures it.", flow = trimmed(flow(), 2))}
                            " "
                            <button class="btn btn-small" id="verify-extrude-halve" prop:disabled=move || speed.get() <= verify::MIN_EXTRUDE_SPEED title=move || (speed.get() <= verify::MIN_EXTRUDE_SPEED).then(|| t!("Already the slowest extrusion speed.")) on:click=move |_| {
                                set_speed(speed.get_untracked() / 2.0);
                                note.set(Some((true, t!("Extrusion speed {speed} mm/s ({flow} mm\u{b3}/s): extrude 50 mm again.", speed = trimmed(speed.get_untracked(), 2), flow = trimmed(verify::extrude_flow(speed.get_untracked(), filament), 2)))));
                            }>{t!("Halve the speed")}</button>
                        </li>
                        <li>{t!("The extruder slips: it clicks or knocks, leaves filament dust, or the bites of its gear on the filament are irregular or flattened. Clean the teeth of the gear (a brush), set the tension of the idler (clear bites, the filament not flattened) and check the current of the E driver (Parameters).")}</li>
                        <li>{t!("A partial clog: the strand curls to one side, or comes out thin or in pulses while the extruder pushes hard. Do a cold pull: at printing temperature push some filament by hand, let it cool to about 90 \u{b0}C (PLA; 130 \u{b0}C PETG and ABS) and pull it out firmly. Repeat until its tip comes out clean, with the shape of the inside of the nozzle.")}</li>
                        <li>{t!("Heat creep: the fan of the hot-end heat sink must blow whenever the hot-end is hot. Without it the filament softens above the melt zone and jams in pulses.")}</li>
                        <li>{t!("A Bowden tube that does not reach the nozzle: the gap fills with molten plastic that drags. With the hot-end hot, push the tube fully down and lock its coupling.")}</li>
                        <li>{t!("The filament itself: measure it every 10 cm over a metre. A good one stays within \u{b1}0.03 mm of {filament} mm; more spread prints the same variations: change the spool.", filament = trimmed(filament, 2))}</li>
                        <li>{t!("A variation that repeats at a fixed length of filament (one turn of the extruder gear): an eccentric gear, a loose grub screw on the motor shaft, or a worn gear.")}</li>
                    </ol>
                }.into_any()),
                _ => None,
            }}
        })}
        {step("5", t!("Oozing: clean the filament hanging from the nozzle (with tweezers: it is hot) and watch it for half a minute. After the retraction it must stop dripping. If it still drips, lengthen the retraction; if the extruder clicks, skips steps or sounds forced when it retracts, slow it down. Then extrude again, clean the nozzle and watch."), view! {
            {firmware_retraction.then(|| view! {
                <div class="row-actions">
                    <button class="btn" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| read_board()>{t!("Read the retraction of the board (M503)")}</button>
                </div>
            })}
            <div class="row-actions">
                {retraction_input("verify-retract-length", t!("Retraction length"), "mm", retract_length, verify::MAX_RETRACT_LENGTH, "0.1")}
                {retraction_input("verify-retract-speed", t!("Retraction speed"), "mm/s", retract_speed, verify::MAX_RETRACT_SPEED, "1")}
                {firmware_retraction.then(|| retraction_input("verify-recover-speed", t!("Recover speed"), "mm/s", recover_speed, verify::MAX_RETRACT_SPEED, "1"))}
            </div>
            // Faster than E may go: the board retracts at its top speed
            {move || e_max.get().filter(|max| firmware_retraction && shown().speed > *max).map(|max| view! {
                <p class="small warn-text">{t!("The top speed of E on the board is {max} mm/s (M203 E): it retracts at that. Raise it (M203 E{speed}), or run the speed test again and keep its limits: E follows the retraction.", max = trimmed(max, 2), speed = trimmed(shown().speed, 2))}</p>
            })}
            {move || e_max.get().filter(|max| firmware_retraction && shown().recover_speed > *max).map(|max| view! {
                <p class="small warn-text">{t!("The top speed of E on the board is {max} mm/s (M203 E): it recovers at that. Raise it (M203 E{speed}), or run the speed test again and keep its limits: E follows the recover.", max = trimmed(max, 2), speed = trimmed(shown().recover_speed, 2))}</p>
            })}
            <div class="row-actions">
                {extrude_button("5", 5.0, t!("Extrude 5 mm and retract"), false, None)}
            </div>
            <div class="row-actions">
                <span class="small">{t!("After cleaning it, the nozzle:")}</span>
                {answer_button(Some("verify-ooze-stopped".into()), dripping, false, t!("stopped dripping"))}
                {answer_button(Some("verify-ooze-drips".into()), dripping, true, t!("still drips"))}
            </div>
            {move || match dripping.get() {
                Some(true) => Some(view! {
                    <p class="small warn-text">{t!("Lengthen the retraction by about 0.5 mm (direct drive) or 1 mm (Bowden) and try again. A direct drive rarely needs more than 2 mm, a Bowden 6 mm: beyond that, lower the temperature or dry the filament.")}</p>
                }.into_any()),
                Some(false) => {
                    let r = shown();
                    Some(view! {
                        <p class="small ok">{t!("The retraction holds the filament: {length} mm at {speed} mm/s \u{2713}", length = trimmed(r.length, 2), speed = trimmed(r.speed, 2))}</p>
                    }.into_any())
                }
                None => None,
            }}
            <div class="row-actions">
                {match firmware_retraction {
                    true => view! {
                        <button class="btn btn-primary" id="verify-retract-save" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=save_retraction>
                            {if eeprom { t!("Save the retraction (M207, M208, M500)") } else { t!("Save the retraction (M207, M208)") }}
                        </button>
                    }.into_any(),
                    false => view! {
                        <button class="btn btn-primary" id="verify-retract-save" on:click=save_retraction>{t!("Save the retraction in the test settings")}</button>
                    }.into_any(),
                }}
            </div>
            <p class="small muted">{match firmware_retraction {
                true => t!("Saves the length and the speeds typed above, whenever you want: on the board (M207, M208, kept with M500) and in the configuration, for the next build. The slicer then retracts with G10/G11 (its \"use firmware retraction\")."),
                false => t!("This build has no firmware retraction: the retraction is the slicer's. Saves the length and the speed typed above in the settings of the Calibration tests (their retractions); set them in the slicer too."),
            }}</p>
            {note_view(retract_note)}
        })}
        {step("6", t!("Steps per mm: mark the filament 120 mm above where it enters the extruder, extrude 100 mm (slowly, about a minute) and measure what is left from the mark to the entrance. The retractions count: the extruder first gives back what the last one pulled back, and retracts again at the end."), view! {
            <div class="row-actions">
                <button class="btn" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| read_board()>{t!("Read the current steps (M503)")}</button>
                <span class="small">{move || steps_now.get().map(|s| t!("Now: {steps} steps/mm", steps = trimmed(s, 2))).unwrap_or_default()}</span>
            </div>
            // Too fast, the extruder slips and the steps come out too high
            {move || (flow() > verify::STEPS_TEST_MAX_FLOW).then(|| view! {
                <p class="small warn-text">{t!("At {flow} mm\u{b3}/s the hot-end may not melt all the filament: the extruder slips and the new steps come out too high. Extrude slower for this test.", flow = trimmed(flow(), 2))}</p>
                <div class="row-actions">
                    <button class="btn btn-small" id="verify-extrude-slow" on:click=move |_| set_speed(slow())>{move || t!("Extrusion speed {speed} mm/s", speed = trimmed(slow(), 2))}</button>
                </div>
            })}
            <p class="small">{move || {
                let before = retracted_now();
                let after = shown().length;
                let goes_in = before + 100.0 - after;
                t!("Now: {before} mm given back first (the last retraction), 100 mm extruded and {after} mm retracted at the end, so {fed} mm go in: with the right steps, {left} mm are left from the mark.", before = trimmed(before, 2), after = trimmed(after, 2), fed = trimmed(goes_in, 2), left = trimmed(STEPS_MARK_MM - goes_in, 2))
            }}</p>
            <div class="row-actions">
                {extrude_button("6", 100.0, t!("Extrude 100 mm"), true, Some(fed))}
                <label class="small" for="verify-remaining">{t!("Left from the mark:")}</label>
                <input class="verify-number" type="number" id="verify-remaining" name="verify-remaining" step="0.1" placeholder=move || fed.get().map(|f| trimmed(STEPS_MARK_MM - f, 2)).unwrap_or_default() prop:value=move || left.get().map(|v| trimmed(v, 2)).unwrap_or_default() on:change=move |ev| left.set(event_target_value(&ev).parse().ok()) />
                <span class="small">"mm"</span>
            </div>
            {move || fed.get().map(|f| view! {
                <p class="small">{t!("{fed} mm fed: measure what is left from the mark ({left} mm with the right steps).", fed = trimmed(f, 2), left = trimmed(STEPS_MARK_MM - f, 2))}</p>
            })}
            {move || new_steps().map(|s| view! {
                <p class="small">{t!("{fed} mm should have gone in and {measured} mm did: the new value is {steps} steps/mm.", fed = trimmed(fed.get().unwrap_or_default(), 2), measured = trimmed(STEPS_MARK_MM - left.get().unwrap_or_default(), 2), steps = trimmed(s, 2))}</p>
                <div class="row-actions">
                    <button class="btn btn-primary" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| act(ctx, at("extrusion", "6").doing(t!("Applying"), t!("the extruder steps per mm measured")), note, move || async move {
                        send_all(studio, &verify::e_steps_saved(s), SHORT_TIMEOUT_MS).await?;
                        steps_now.set(Some(s));
                        Ok(t!("Applied and saved on the board (M92, M500)."))
                    })>{t!("Use it now and save (M92, M500)")}</button>
                    {move || micro().map(|m| view! {
                        <button class="btn" on:click=move |_| set_axis(ctx, "DEFAULT_UNITS_PER_WU", "e", s / m)>{t!("Also in the configuration")}</button>
                    })}
                </div>
            })}
        })}
        {note_view(note)}
    };
    // Done: the hot-ends off, no more polling
    let on_done = move || {
        polling.set(false);
        ctx.quietly(verify::heaters_off(true, extruders, false, false));
    };
    section(ctx, "extrusion", t!("The extruder pushes the filament the right way, evenly and as much as asked, and its retraction stops the nozzle from oozing."), body, on_done)
}

/// The mark of the steps per mm test: this far above the entrance of the extruder (mm)
const STEPS_MARK_MM: f64 = 120.0;

/// Before the positioning and the leveling, on a machine that extrudes: the nozzle clean. The
/// extrusion comes later (homed, leveled and the PID tuned); a dirty nozzle is heated, cleaned
/// and turned off with the Heat and Off of its section, linked here
fn clean_nozzle_note(studio: Studio, text: String) -> Option<impl IntoView> {
    has_extrusion(studio).then(|| {
        view! {
            <p class="note small" role="note">
                {text}
                " "
                <RouteLink route=Route::section(Step::Verify, "extrusion")>{format!("{}. {}", number("extrusion"), t!("Extrusion"))}</RouteLink>
            </p>
        }
    })
}

/// The position read (`M114`): X, Y, Z (and E)
type Position = RwSignal<[Option<f64>; 4]>;

/// Homes every axis ([home_every_axis]: when not homed yet, unless `forced`; the head then parked
/// at the start of the X/Y travel) and reads the position into `pos`. `unlevel`: the bed mesh off
/// first (before the leveling). `then`: what follows a homing that succeeded. `here`: the step it
/// is in (see [Doing])
fn home_all(ctx: Ctx, here: At, note: Note, pos: Position, unlevel: bool, forced: bool, then: impl Fn() + 'static) {
    let studio = ctx.studio;
    let purpose = match forced {
        true => t!("Z0 from a fresh homing"),
        false => t!("the position known before moving"),
    };
    act(ctx, here.doing(t!("Homing"), purpose), note, move || async move {
        let homed = match unlevel {
            true => home_every_axis(ctx, forced, unleveled).await?,
            false => home_every_axis(ctx, forced, powered).await?,
        };
        then();
        pos.set(position(studio).await?);
        Ok(match homed {
            true => t!("Homed."),
            false => t!("Homed already: nothing moved (G28 O)."),
        })
    })
}

/// The label of a jog button: `X −10`, `Z +0.1`
fn jog_label(axis: char, mm: f64) -> String {
    let sign = if mm < 0.0 { '\u{2212}' } else { '+' };
    format!("{axis} {sign}{}", gcode_number(mm.abs()))
}

/// The jog buttons of the axes of `axes` (X, Y, Z), a row per axis, from the most negative step to
/// the most positive: [JOG_STEPS] and the `fine` ones. `button(axis, mm, label)` makes each
fn jog_rows<V: IntoView>(axes: [bool; 3], fine: &[f64], button: impl Fn(char, f64, String) -> V) -> impl IntoView {
    let mut steps: Vec<f64> = JOG_STEPS.iter().chain(fine).copied().collect();
    steps.sort_by(f64::total_cmp);
    (0..3)
        .filter(|i| axes[*i])
        .map(|i| {
            let axis = XYZ_LETTERS[i];
            let buttons = steps.iter().map(|mm| button(axis, *mm, jog_label(axis, *mm))).collect_view();
            view! { <div class="row-actions jog-row">{buttons}</div> }
        })
        .collect_view()
}

/// How a jog is sent: [unleveled] before the leveling (the bed mesh off), else [powered] (the mesh
/// left as it is)
type JogSend = fn(Studio, Vec<String>) -> Vec<String>;

/// A jog button: moves `axis` by `mm` (Z slower), then reads the position into `pos`. `blocked`:
/// why it cannot move now (its tooltip). `doing`: where it is and what for (see [Doing])
fn jog_button(
    ctx: Ctx,
    doing: impl Fn() -> Doing + Copy + 'static,
    note: Note,
    pos: Position,
    send: JogSend,
    blocked: impl Fn() -> Option<String> + Copy + Send + Sync + 'static,
    axis: char,
    mm: f64,
    label: String,
) -> impl IntoView {
    let studio = ctx.studio;
    let feed = if axis == 'Z' { JOG_FEED_Z } else { JOG_FEED * 3.0 };
    view! {
        <button class="btn btn-small" prop:disabled=move || blocked().is_some() title=blocked on:click=move |_| act(ctx, doing(), note, move || async move {
            send_all(studio, &send(studio, verify::jog_wait(axis, mm, feed)), LONG_MS).await?;
            pos.set(position(studio).await?);
            Ok(String::new())
        })>{label}</button>
    }
}

/// X, Y, Z values as `X.. Y.. Z..` (those known)
fn xyz_text(values: &[Option<f64>]) -> String {
    values.iter().take(3).enumerate().filter_map(|(i, v)| v.map(|v| format!("{}{}", XYZ_LETTERS[i], trimmed(v, 2)))).collect::<Vec<_>>().join(" ")
}

/// The position read, as `X.. Y.. Z..`
fn position_text(pos: Position) -> String {
    xyz_text(&pos.get())
}

/// The probe offset of the configuration (X, Y, Z; `None` for an axis the build lacks)
fn config_probe_offset(studio: Studio) -> [Option<f64>; 3] {
    XYZ.map(|axis| axis_value(studio, "DEFAULT_PROBE_OFFSET_FU", axis))
}

/// Where the full homing leaves Z with the offsets of the configuration and the probe Z offset
/// `probe_z` (see [verify::homing_z]). `None` without a Z axis, or on a robot (its homing ends at
/// its home pose)
fn expected_homing_z(studio: Studio, probe_z: Option<f64>) -> Option<f64> {
    if !studio.has_feature("with-z-axis") || studio.has_feature("with-motion-anthropomorphic-kinematics") {
        return None;
    }
    let after = scalar(studio, "Z_AFTER_HOMING_MM")?;
    let origin = axis_value(studio, "DEFAULT_WORLD_ORIGIN_WU", "z").unwrap_or(0.0);
    let home_offset = axis_value(studio, "DEFAULT_HOME_OFFSET_FU", "z").unwrap_or(0.0);
    Some(verify::homing_z(origin, home_offset, probe_z, after))
}

/// The probe offset of the board (`M851`, read: [Ctx::probe_offset]) and the one edited to apply
#[derive(Clone, Copy)]
struct ProbeOffset {
    board: RwSignal<Option<[Option<f64>; 3]>>,
    edited: RwSignal<[Option<f64>; 3]>,
}

impl ProbeOffset {
    /// Reads the probe offset of the board (`M851`): the values to edit become its own
    async fn read(self, studio: Studio) -> Result<[Option<f64>; 3], String> {
        let offset = board_probe_offset(studio).await?.ok_or_else(|| t!("The board reported no probe offset (M851)."))?;
        self.board.try_set(Some(offset));
        self.edited.try_set(offset);
        Ok(offset)
    }

    /// Puts `offset` on the board (`M851`, saved with `M500` when it has an EEPROM) and in the
    /// configuration, then reads it back. A new Z forgets the position: Z0 comes from the homing
    async fn apply(self, ctx: Ctx, offset: [Option<f64>; 3]) -> Result<String, String> {
        let studio = ctx.studio;
        let command = verify::probe_offset_command(&offset).ok_or_else(no_probe_offset)?;
        let before = self.board.get_untracked().and_then(|b| b[2]);
        let eeprom = studio.has_feature("with-eeprom");
        send_all(studio, &with_save(studio, vec![command.clone()]), SHORT_TIMEOUT_MS).await?;
        self.read(studio).await?;
        let config = config_probe_offset(studio);
        for m in verify::probe_offset_mismatch(&offset, &config) {
            set_axis(ctx, "DEFAULT_PROBE_OFFSET_FU", &m.axis.to_ascii_lowercase().to_string(), m.board);
        }
        let mut text = match eeprom {
            true => t!("{command}: applied, saved on the board (M500) and set in the configuration.", command = command),
            false => t!("{command}: applied and set in the configuration. This board has no EEPROM: build and flash to keep it.", command = command),
        };
        let z_changed = match (before, offset[2]) {
            (Some(b), Some(z)) => (b - z).abs() > verify::PROBE_OFFSET_TOLERANCE,
            (None, Some(_)) => true,
            _ => false,
        };
        if z_changed {
            ctx.rehome.set(true);
        }
        if z_changed && ctx.homed.get_untracked() {
            ctx.homed.set(false);
            text.push(' ');
            text.push_str(&t!("Z0 comes from the homing: home again."));
        }
        Ok(text)
    }
}

/// Why the probe offset cannot be applied: no axis given
fn no_probe_offset() -> String {
    t!("Give the offset of an axis at least.")
}

/// The probe offset of the board, read and settled before the homing: where the probe is from the
/// nozzle tip (`M851`), the values the board uses (an EEPROM may keep older ones than the
/// configuration) and the edit of them
fn probe_offset_step(ctx: Ctx, n: &'static str, offset: ProbeOffset, note: Note) -> impl IntoView {
    let studio = ctx.studio;
    let mismatch = Memo::new(move |_| match offset.board.get() {
        Some(board) => verify::probe_offset_mismatch(&board, &config_probe_offset(studio)),
        None => Vec::new(),
    });
    let read = move |_| {
        act(ctx, at("positioning", n).doing(t!("Reading the probe offset"), t!("the board's against the configuration")), note, move || async move {
            let board = offset.read(studio).await?;
            Ok(match verify::probe_offset_mismatch(&board, &config_probe_offset(studio)).is_empty() {
                true => t!("The board uses the probe offset of the configuration: {offset} \u{2713}", offset = xyz_text(&board)),
                // The mismatch says it, with its buttons
                false => String::new(),
            })
        })
    };
    let apply = move |_| {
        let values = offset.edited.get_untracked();
        act(ctx, at("positioning", n).doing(t!("Applying the probe offset"), t!("the one edited, to the board")), note, move || offset.apply(ctx, values));
    };
    let put_config = move |_| {
        let values = config_probe_offset(studio);
        act(ctx, at("positioning", n).doing(t!("Applying the probe offset"), t!("the configuration's, to the board")), note, move || offset.apply(ctx, values));
    };
    let keep_board = move |_| {
        for m in mismatch.get_untracked() {
            set_axis(ctx, "DEFAULT_PROBE_OFFSET_FU", &m.axis.to_ascii_lowercase().to_string(), m.board);
        }
        let board = offset.board.get_untracked().unwrap_or_default();
        note.set(Some((true, t!("{offset}: the probe offset of the board, set in the configuration.", offset = xyz_text(&board)))));
    };
    let apply_blocked = move || ctx.blocked().or_else(|| offset.edited.get().iter().all(Option::is_none).then(no_probe_offset));
    let mismatch_view = move || {
        let m = mismatch.get();
        (!m.is_empty()).then(|| {
            let list = m.iter().map(|x| format!("{} {} \u{2192} {}", x.axis, trimmed(x.board, 2), trimmed(x.config, 2))).collect::<Vec<_>>().join("; ");
            view! {
                <p class="small warn-text" id="verify-probe-offset-mismatch">{t!("The board does not use the probe offset of the configuration (board \u{2192} configuration, mm): {list}. It was built with another one, or its EEPROM keeps an older one (saved with M500, restored at every boot). The homing takes Z from it: settle it before homing.", list = list)}</p>
                <div class="row-actions">
                    <button class="btn btn-small btn-primary" id="verify-probe-offset-config" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=put_config>{t!("Put the configuration's on the board (M851)")}</button>
                    <button class="btn btn-small" id="verify-probe-offset-board" on:click=keep_board>{t!("Keep the board's in the configuration")}</button>
                </div>
            }
        })
    };
    let axes = studio.with_resolved(|r| r.xyz()).unwrap_or([true; 3]);
    let input = move |i: usize| {
        let axis = XYZ_LETTERS[i];
        let id = format!("verify-probe-offset-{}", axis.to_ascii_lowercase());
        view! {
            <label class="small" for=id.clone()>{axis.to_string()}</label>
            <input
                class="verify-number"
                type="number"
                step="any"
                id=id.clone()
                name=id
                aria-label=t!("{axis}: probe offset (mm)", axis = axis)
                prop:value=move || offset.edited.get()[i].map(|v| trimmed(v, 2)).unwrap_or_default()
                on:change=move |ev| {
                    let v = event_target_value(&ev).trim().parse::<f64>().ok();
                    offset.edited.update(|e| e[i] = v);
                }
            />
            <span class="small">"mm"</span>
        }
    };
    step(n, t!("The probe offset (M851): where the probe is from the nozzle tip. The homing takes Z from it, and the board may keep an older one in its EEPROM (saved with M500, restored at every boot): read it and settle it before homing. X and Y: measure them with a ruler, from the nozzle to the probe pin; Z: the paper test (Leveling) adjusts it."), view! {
        <div class="row-actions">
            <button class="btn" id="verify-probe-offset-read" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=read>{t!("Read the board's (M851)")}</button>
            <span class="small" id="verify-probe-offset-board-value">{move || offset.board.get().map(|b| t!("Board: {offset}", offset = xyz_text(&b)))}</span>
        </div>
        {mismatch_view}
        <div class="row-actions">
            {(0..3).filter(|i| axes[*i]).map(input).collect_view()}
            <button class="btn btn-small" id="verify-probe-offset-apply" prop:disabled=move || apply_blocked().is_some() title=apply_blocked on:click=apply>{t!("Apply (M851)")}</button>
        </div>
        {note_view(note)}
    })
}

#[component]
fn PositioningSection(ctx: Ctx) -> impl IntoView {
    let studio = ctx.studio;
    let note = RwSignal::new(None);
    let probe = studio.has_feature("with-probe");
    let pos: Position = RwSignal::new([None; 4]);
    let offset = ProbeOffset {
        board: ctx.probe_offset,
        edited: RwSignal::new(ctx.probe_offset.get_untracked().unwrap_or_else(|| config_probe_offset(studio))),
    };
    // The values to edit follow the board's, also when another test sets it (the paper test)
    Effect::new(move |_| {
        if let Some(board) = offset.board.get() {
            offset.edited.set(board);
        }
    });
    let offset_note = RwSignal::new(None);
    // The homing of this section left Z where the configuration puts it (with the probe offset of
    // the board, the configuration's): the origin can be looked for. Losing the position (STOP,
    // the motors released, a new probe Z offset) asks for a new homing here
    let checked = RwSignal::new(false);
    Effect::new(move |_| {
        if !ctx.homed.get() {
            checked.set(false);
        }
    });
    let home_n = if probe { "2" } else { "1" };
    let origin_n = if probe { "4" } else { "2" };
    let home = move |_| {
        act(ctx, at("positioning", home_n).doing(t!("Homing"), t!("checks the probe offset and where Z ends")), note, move || async move {
            // The homing takes Z from the probe offset of the board: the configuration's first
            let probe_z = match probe {
                true => {
                    let board = offset.read(studio).await?;
                    if !verify::probe_offset_mismatch(&board, &config_probe_offset(studio)).is_empty() {
                        return Err(t!("Not homed: the board does not use the probe offset of the configuration. Settle it first (step 1)."));
                    }
                    board[2]
                }
                false => None,
            };
            home_every_axis(ctx, true, unleveled).await?;
            let p = position(studio).await?;
            pos.set(p);
            match (p[2], expected_homing_z(studio, probe_z)) {
                (Some(z), Some(expected)) if (z - expected).abs() > verify::HOMING_Z_TOLERANCE => Err(t!(
                    "Homed, but at Z {z}: with the configuration the homing leaves the nozzle at Z {expected}. The board shifts Z by {shift} mm: its home offset (M206) or its probe offset (M851) is not the configuration's (M503 reports both). Going to the origin waits until the homing leaves Z where it must.",
                    z = trimmed(z, 2),
                    expected = trimmed(expected, 2),
                    shift = trimmed(z - expected, 2)
                )),
                (Some(z), Some(_)) => {
                    checked.set(true);
                    Ok(t!("Homed at Z {z}, where the configuration puts it \u{2713}", z = trimmed(z, 2)))
                }
                _ => {
                    checked.set(true);
                    Ok(t!("Homed."))
                }
            }
        })
    };
    // Probe repeatability: three G30 with the probe over the Z probe point
    let probe_note = RwSignal::new(None);
    let repeat = move |_| {
        act(ctx, at("positioning", "3").doing(t!("Probing 3 times"), t!("the probe must repeat itself")), probe_note, move || async move {
            let g30 = verify::probe_at(studio.with_resolved(|r| r.z_probe_point()).unwrap_or([0.0, 0.0]));
            let mut zs = Vec::new();
            for _ in 0..3 {
                let lines = send_all(studio, &unleveled(studio, vec![g30.clone()]), LONG_MS).await?;
                zs.push(parse_probe_z(&lines).ok_or_else(|| t!("G30 reported no Z"))?);
            }
            let s = spread(&zs).unwrap_or(f64::NAN);
            let list = zs.iter().map(|z| trimmed(*z, 2)).collect::<Vec<_>>().join(", ");
            if s <= PROBE_REPEATABILITY {
                Ok(t!("Z {list}: spread {spread} mm, a good probe \u{2713}", list = list, spread = trimmed(s, 2)))
            } else {
                Err(t!("Z {list}: spread {spread} mm (more than 0.02): check the probe mount and its pin.", list = list, spread = trimmed(s, 2)))
            }
        })
    };
    // The corner: where X0 Y0 really is. Only after the homing of this section: with the offsets
    // of the board not the configuration's, Z5 may be below the bed
    let origin_blocked = move || {
        ctx.home_blocked()
            .or_else(|| (!checked.get()).then(|| t!("Home here first (step {n}): it checks the probe offset of the board and where the homing leaves Z.", n = home_n)))
    };
    let corner_note = RwSignal::new(None);
    let to_corner = move |_| {
        act(ctx, at("positioning", origin_n).doing(t!("Going to X0 Y0"), t!("must be over the front left corner of the bed")), corner_note, move || async move {
            send_all(studio, &unleveled(studio, verify::to_origin()), LONG_MS).await?;
            pos.set(position(studio).await?);
            Ok(t!("Move the nozzle with the buttons right over where X0 Y0 must be (the G-code origin: the front left corner of the bed, as the slicers expect)."))
        })
    };
    let corner_here = move |_| {
        act(ctx, at("positioning", origin_n).doing(t!("Reading the position"), t!("the offset to the origin")), corner_note, move || async move {
            let p = position(studio).await?;
            let (x, y) = (p[0].unwrap_or(0.0), p[1].unwrap_or(0.0));
            let layout = layout(studio).ok_or_else(|| t!("No geometry"))?;
            set_layout(ctx, shift_origin(&shift_origin(&layout, 0, x), 1, y));
            Ok(t!("The origin is at X {x} Y {y}: the offset to origin of the geometry moved by it in the configuration (build and flash to use it).", x = trimmed(x, 2), y = trimmed(y, 2)))
        })
    };
    let jog_btn = move |axis: char, mm: f64, label: String| {
        let doing = move || at("positioning", origin_n).doing(t!("Moving"), t!("right over X0 Y0"));
        jog_button(ctx, doing, corner_note, pos, unleveled, move || ctx.move_blocked(), axis, mm, label)
    };
    let axes = move || studio.with_resolved(|r| r.xyz()).unwrap_or([true; 3]);
    let homed = move || ctx.homed.get();
    let body = view! {
        {clean_nozzle_note(studio, t!("Check that the nozzle is clean: no filament hanging from it nor stuck to its tip (it hides where the nozzle is and touches the bed first). If it is not, heat the hot-end, pull the filament off with tweezers, wipe the tip with a brass brush and turn it off again; its Heat and Off are in:"))}
        {probe.then(|| probe_offset_step(ctx, "1", offset, offset_note))}
        {step(home_n, t!("Home every axis. Only after the end-stops and the directions are right: each axis must head towards its end-stop. One that heads away has its motor inverted (Directions), not its end-stop on the other side."), view! {
            <div class="row-actions">
                <button class="btn btn-primary" id="verify-home" prop:disabled=move || !ctx.idle() title=move || home_tip(ctx, true) on:click=home>{home_label(true)}</button>
                <span class="small mono">{move || position_text(pos)}</span>
            </div>
            {note_view(note)}
        })}
        {probe.then(|| step("3", t!("The probe repeats itself: three probes at the same point must agree within 0.02 mm."), view! {
            <div class="row-actions">
                <button class="btn" prop:disabled=move || !ctx.idle() || !homed() title=move || ctx.home_blocked() on:click=repeat>{t!("Probe 3 times (G30)")}</button>
            </div>
            {note_view(probe_note)}
        }))}
        {step(origin_n, t!("The origin: the nozzle at X0 Y0 must be right over the G-code origin (the front left corner of the bed, as the slicers expect). Move it there with the buttons; the offset to origin follows."), view! {
            <div class="row-actions">
                <button class="btn" id="verify-to-origin" prop:disabled=move || origin_blocked().is_some() title=origin_blocked on:click=to_corner>{t!("Go to X0 Y0")}</button>
                <span class="small mono">{move || position_text(pos)}</span>
            </div>
            {move || jog_rows(axes(), &[], jog_btn)}
            <div class="row-actions">
                <button class="btn btn-primary" id="verify-origin-here" prop:disabled=move || origin_blocked().is_some() title=origin_blocked on:click=corner_here>{t!("It is over the corner")}</button>
            </div>
            {note_view(corner_note)}
        })}
    };
    section(ctx, "positioning", t!("The homing, the probe and the origin: X0 Y0 is the corner of the bed."), body, || {})
}

/// The leveling: Z0 at the bed (paper test), with `with-mesh-leveling` the bed mesh (probed with
/// `G29`, shown, applied with `M420` and saved), with a probe the tramming corners measured
/// (`G30`), and the bed trammed by its screws last
#[component]
fn LevelingSection(ctx: Ctx) -> impl IntoView {
    let studio = ctx.studio;
    let note = RwSignal::new(None);
    let probe = studio.has_feature("with-probe");
    let with_mesh = studio.has_feature("with-mesh-leveling");
    let pos: Position = RwSignal::new([None; 4]);
    let homed = move || ctx.homed.get();
    // Homed here (step 1, or again by the paper test): the bed mesh is probed from a fresh homing
    // (G29 homes first otherwise)
    let fresh = RwSignal::new(false);
    Effect::new(move |_| {
        if !ctx.homed.get() {
            fresh.set(false);
        }
    });
    let home_note = RwSignal::new(None);
    let home = move |_| home_all(ctx, at("leveling", "1"), home_note, pos, true, true, move || fresh.set(true));
    // Paper test: Z where the nozzle touches. Its own position (read after each button) and the
    // probe Z offset of the board (`M851`), shown as they change
    let paper_note = RwSignal::new(None);
    let paper_pos: Position = RwSignal::new([None; 4]);
    let board_z_offset = RwSignal::new(None::<f64>);
    // Where the paper drags at each tramming corner and at the home point (Z, and whether the mesh
    // was applied)
    let tram_z = RwSignal::new([None::<(f64, bool)>; TRAM_POINTS]);
    // What the last paper test set (shown with a tick until the next one)
    let paper_set = RwSignal::new(None::<String>);
    // Without a probe the paper test only moves the homing point of the configuration: until a
    // firmware built with it is flashed, the bed stays at this Z on the board, and the tramming
    // goes by it. Another connection may be another firmware
    let paper_z = RwSignal::new(None::<f64>);
    Effect::new(move |_| {
        if !studio.console.is_open() {
            paper_z.set(None);
        }
    });
    // The Z of the board where the paper dragged in the paper test: Z0 with a probe (homed again
    // with the new offset)
    let reference = move || paper_z.get().unwrap_or(0.0);
    let probe_point = move || studio.with_resolved(|r| r.z_probe_point()).unwrap_or([0.0, 0.0]);
    // Over the probe point at `z`, below Z0 allowed for the test (`M211 S0`: the soft end-stops
    // back on when the paper drags, or before the corners and the tramming)
    let over_probe_point = move |z: f64| verify::over_point(probe_point(), z);
    let to_probe_point = move |_| {
        act(ctx, at("leveling", "2").doing(t!("Going to the probe point"), t!("for the paper test")), paper_note, move || async move {
            send_all(studio, &unleveled(studio, over_probe_point(1.0)), LONG_MS).await?;
            paper_pos.set(position(studio).await?);
            if probe {
                board_z_offset.set(board_probe_offset(studio).await?.and_then(|o| o[2]));
            }
            Ok(t!("Slide a sheet of paper under the nozzle and lower it until the paper drags a little. Then take the paper out and press \u{201c}The paper drags now\u{201d}."))
        })
    };
    let touched = move |_| {
        let label = if probe { t!("Applying the offset and homing again") } else { t!("Reading Z") };
        act(ctx, at("leveling", "2").doing(label, t!("Z0 where the paper drags")), paper_note, move || async move {
            let p = position(studio).await?;
            let z = p[2].ok_or_else(|| t!("M114 reported no Z"))?;
            send_all(studio, &verify::off_the_paper(), LONG_MS).await?;
            if probe {
                // From the offset of the board, not the configuration's (its EEPROM may hold another)
                let old = match board_probe_offset(studio).await?.and_then(|o| o[2]) {
                    Some(z) => z,
                    None => axis_value(studio, "DEFAULT_PROBE_OFFSET_FU", "z").unwrap_or(0.0),
                };
                let new = probe_z_after_paper(old, z);
                console::comment(studio, t!("Probe Z offset {old} \u{2192} {new} mm", old = trimmed(old, 2), new = trimmed(new, 2)));
                send_all(studio, &verify::probe_offset_z_saved(new), SHORT_TIMEOUT_MS).await?;
                ctx.probe_offset.try_update(|o| {
                    if let Some(o) = o {
                        o[2] = Some(new);
                    }
                });
                set_axis(ctx, "DEFAULT_PROBE_OFFSET_FU", "z", new);
                board_z_offset.set(Some(new));
                paper_set.set(Some(t!("Probe Z offset {new} mm, applied and saved \u{2713}", new = trimmed(new, 2))));
                // Z0 comes from the homing: until the next one, every probing (G29, G30) would be
                // off by the change. Homed again (a real homing), then over the probe point at Z0
                // to check it
                ctx.rehome.set(true);
                home_every_axis(ctx, true, unleveled).await?;
                fresh.set(true);
                console::comment(studio, t!("Back over the probe point at Z0: the paper must drag the same"));
                send_all(studio, &unleveled(studio, over_probe_point(0.0)), LONG_MS).await?;
                paper_pos.set(position(studio).await?);
                Ok(t!("The nozzle touched at Z {z}: probe Z offset {old} \u{2192} {new} mm, applied, saved (M851, M500) and set in the configuration. Homed again with it, the nozzle is now at Z 0 over the probe point: slide the paper under it, it must drag the same. If it does not, adjust, take the paper out and press again.", z = trimmed(z, 2), old = trimmed(old, 2), new = trimmed(new, 2)))
            } else {
                let layout = layout(studio).ok_or_else(|| t!("No geometry"))?;
                // Pressed again: only what changed since the last time (the Z of the board is the same)
                set_layout(ctx, shift_origin(&layout, 2, z - paper_z.get_untracked().unwrap_or(0.0)));
                paper_z.set(Some(z));
                tram_z.set([None; TRAM_POINTS]);
                paper_set.set(Some(t!("Z homing point moved {z} mm in the configuration \u{2713}", z = trimmed(z, 2))));
                Ok(t!("The nozzle touched at Z {z}: the Z homing point moved by {z} mm in the configuration (build and flash to use it). Until then the bed is at that Z on this board, and the next steps go by it.", z = trimmed(z, 2)))
            }
        })
    };
    // What the paper test reads now: where the nozzle is and what it would set
    let paper_live = move || {
        let z = paper_pos.get()[2]?;
        let offset = match (probe, board_z_offset.get()) {
            (true, Some(now)) => t!("Probe Z offset on the board (M851): {now} mm. If the paper drags here, the bed is at Z {z} and the offset becomes {new} mm.", now = trimmed(now, 2), z = trimmed(z, 2), new = trimmed(probe_z_after_paper(now, z), 2)),
            (true, None) => t!("If the paper drags here, the bed is at Z {z}: the probe Z offset moves by {z} mm.", z = trimmed(z, 2)),
            (false, _) => t!("If the paper drags here, the bed is at Z {z}: the Z homing point moves by {z} mm.", z = trimmed(z, 2)),
        };
        Some(view! {
            <p class="small mono" id="verify-paper-position">{t!("Nozzle (M114): {position}", position = position_text(paper_pos))}</p>
            <p class="small" id="verify-paper-offset">{offset}</p>
        })
    };
    let jog_btn = move |axis: char, mm: f64, label: String| {
        let doing = || at("leveling", "2").doing(t!("Moving"), t!("until the paper drags a little"));
        jog_button(ctx, doing, paper_note, paper_pos, unleveled, move || ctx.move_blocked(), axis, mm, label)
    };
    let (corners_n, tram_n) = match (with_mesh, probe) {
        (true, _) => ("6", "7"),
        (false, true) => ("3", "4"),
        (false, false) => ("", "3"),
    };
    let screws = bed_screws(studio);
    let tram_note = RwSignal::new(None);
    // The point of the tramming the nozzle is at and its position
    let at_corner = RwSignal::new(None::<usize>);
    let tram_pos: Position = RwSignal::new([None; 4]);
    // A homing (or its loss) moves the nozzle off the corner
    Effect::new(move |_| {
        ctx.homed.track();
        at_corner.set(None);
    });
    // The tramming with the bed mesh applied (what is left after its correction) or not (the bed
    // itself)
    let tram_mesh = RwSignal::new(true);
    // Where the nozzle goes: the four corners, then the home point (the Z probe point: where the
    // homing measures Z and the paper test sets Z0, the reference of the bed mesh)
    let tram_points = move || -> Option<[[f64; 2]; TRAM_POINTS]> {
        let corners = tramming_corners(&layout(studio)?, TRAMMING_INSET);
        Some([corners[0], corners[1], corners[2], corners[3], probe_point()])
    };
    // The corners and the home point measured by the probe (G30): the bed there and the mesh, what
    // it leaves
    let tram_probed = RwSignal::new(Vec::<CornerReading>::new());
    let tram_probed_mesh = RwSignal::new(false);
    let probe_corners_run = move |_| {
        act(ctx, at("leveling", tram_n).doing(t!("Probing the corners"), t!("the real bed there, against the mesh")), tram_note, move || async move {
            let layout = layout(studio).ok_or_else(|| t!("No geometry"))?;
            let offset = probe_xy_offset(studio).await?;
            let mut points = verify::probe_corners(&layout, TRAMMING_INSET, offset).to_vec();
            points.push(probe_point());
            at_corner.set(None);
            tram_probed.set(Vec::new());
            let (out, report) = probe_bed_at(studio, &points, with_mesh, |r| tram_probed.set(r.to_vec())).await?;
            tram_probed_mesh.set(report.as_ref().is_some_and(|m| !m.grid.is_empty()));
            tram_probed.set(out.clone());
            tram_pos.set(position(studio).await?);
            let off_corner = out.iter().zip(tramming_corners(&layout, TRAMMING_INSET)).any(|(r, c)| (r.at[0] - c[0]).abs() > 0.05 || (r.at[1] - c[1]).abs() > 0.05);
            Ok(match off_corner {
                true => t!("The probe measured the four corners and the home point (G30); where it does not reach a corner it measured the nearest point it reaches (\u{2020})."),
                false => t!("The probe measured the four corners and the home point (G30)."),
            })
        })
    };
    // What the paper checks at a point (its comment in the console log), the mesh as it is now
    let tram_purpose = move |n: usize| {
        let side = tram_points().map(|p| bed_side(studio, p[n])).unwrap_or_default();
        match (n == TRAM_HOME, with_mesh && tram_mesh.get_untracked()) {
            (true, _) if !probe => t!("the home point, the reference"),
            (true, _) => t!("the home point at Z0, the reference"),
            (false, _) if !probe => t!("corner {n} ({side}) at the height of the paper test", n = n + 1, side = side),
            (false, true) => t!("corner {n} ({side}) at Z0, mesh on", n = n + 1, side = side),
            (false, false) => t!("corner {n} ({side}) at Z0, mesh off", n = n + 1, side = side),
        }
    };
    let corner_go = move |n: usize| {
        view! {
            <button class="btn btn-small" id=format!("verify-tram-go-{}", n + 1) prop:disabled=move || !ctx.can_move() || !ctx.homed.get() title=move || match n == TRAM_HOME {
                true if probe => Some(tip(&t!("Over the home point, at Z0: where the homing measures Z and the paper test set Z0, the reference of every height"), ctx.home_blocked())),
                true => Some(tip(&t!("Over the point of the paper test, at the Z where the paper dragged: the reference of every height"), ctx.home_blocked())),
                false => ctx.home_blocked(),
            } on:click=move |_| act(ctx, at("leveling", tram_n).doing(t!("Going to a corner"), tram_purpose(n)), tram_note, move || async move {
                let c = tram_points().ok_or_else(|| t!("No geometry"))?[n];
                // The soft end-stops back on (the paper test turns them off), then below Z0 allowed
                // there (`M211 S0`), as in the paper test: the paper may drag lower
                let commands = verify::to_tramming_corner(c, paper_z.get_untracked().unwrap_or(0.0), with_mesh.then(|| tram_mesh.get_untracked()));
                at_corner.set(None);
                send_all(studio, &powered(studio, commands), LONG_MS).await.map_err(|e| match e.contains(verify::MESH_ON) {
                    true => t!("No bed mesh to apply: probe it first (G29), or tram without it. {error}", error = e),
                    false => e,
                })?;
                at_corner.set(Some(n));
                tram_pos.set(position(studio).await?);
                let meshed = with_mesh && tram_mesh.get_untracked();
                // Where the probe expects the paper to drag there, when the corners were probed: the
                // bed it measured, less the correction of the mesh when applied (Z0 is where the
                // paper dragged at the probe point)
                let expected = tram_probed.get_untracked().get(n).map(|r| r.left(meshed));
                let what = match (n == TRAM_HOME, meshed) {
                    (true, _) if !probe => t!("At the home point, where the paper test was done, at the Z where the paper dragged: slide the paper under the nozzle, it should drag as then without touching Z. If it does not, lower or raise it until it does. Then press \u{201c}The paper drags here\u{201d} and take the paper out."),
                    (true, _) => mesh_reference(with_mesh, t!("At the home point, Z0: where the homing measures Z and the paper test set Z0. Slide the paper under the nozzle: it should drag as in the paper test without touching Z, about 0. If it does not, lower or raise it until it does. Then press \u{201c}The paper drags here\u{201d} and take the paper out.")),
                    (false, true) => t!("At corner {n}, Z0 with the mesh applied: slide the paper under the nozzle, it should drag as in the paper test without touching Z. If it does not, lower or raise it until it does. Then press \u{201c}The paper drags here\u{201d} and take the paper out.", n = n + 1),
                    (false, false) if !with_mesh => t!("At corner {n}, at the height of the paper test. By the knobs: leave Z alone and turn the knob here until the paper drags as in that test. By the numbers: lower or raise the nozzle until it drags, press \u{201c}The paper drags here\u{201d} and take the paper out.", n = n + 1),
                    (false, false) => t!("At corner {n}, Z0 without the mesh (the bed itself): slide the paper under the nozzle and lower or raise it until it drags as in the paper test. Then press \u{201c}The paper drags here\u{201d} and take the paper out.", n = n + 1),
                };
                Ok(match expected {
                    Some(z) => format!("{what} {}", t!("The probe expects it at Z {z}.", z = format!("{z:+.2}"))),
                    None => what,
                })
            })>{match n == TRAM_HOME {
                true => t!("Home point"),
                false => format!("{}", n + 1),
            }}</button>
        }
    };
    // Z jogs at the corner, the mesh kept as it is (applied or not)
    let tram_jog = move |axis: char, mm: f64, label: String| {
        let doing = move || at("leveling", tram_n).doing(t!("Moving"), t!("until the paper drags here"));
        let blocked = move || ctx.move_blocked().or_else(|| at_corner.get().is_none().then(not_at_corner));
        jog_button(ctx, doing, tram_note, tram_pos, powered, blocked, axis, mm, label)
    };
    // The Z where the paper drags at the corner the nozzle is at
    let paper_drags = move |_| {
        act(ctx, at("leveling", tram_n).doing(t!("Reading Z"), t!("where the paper drags here")), tram_note, move || async move {
            let n = at_corner.get_untracked().ok_or_else(not_at_corner)?;
            let p = position(studio).await?;
            let z = p[2].ok_or_else(|| t!("M114 reported no Z"))?;
            tram_pos.set(p);
            let meshed = with_mesh && tram_mesh.get_untracked();
            tram_z.update(|t| t[n] = Some((z, meshed)));
            Ok(match n == TRAM_HOME {
                true => t!("Home point: the paper drags at Z {z}. Take the paper out before the next point.", z = format!("{z:+.2}")),
                false => t!("Corner {n}: the paper drags at Z {z}. Take the paper out before the next corner.", n = n + 1, z = format!("{z:+.2}")),
            })
        })
    };
    // The corners measured with the paper: where it drags at each one and what it tells
    let tram_table = move || {
        let measured = tram_z.get();
        let probed = tram_probed.get();
        if measured.iter().all(Option::is_none) && probed.is_empty() {
            return None;
        }
        // The heights from the paper test: the bed of the board may not be at Z0 ([paper_z])
        let z0 = reference();
        let measured = measured.map(|m| m.map(|(z, meshed)| (z - z0, meshed)));
        let points = tram_points()?;
        let corners = [points[0], points[1], points[2], points[3]];
        let by_probe = !probed.is_empty();
        let probe_mesh = by_probe && tram_probed_mesh.get();
        let signed = |v: f64| format!("{v:+.3}");
        let high = |v: f64| if v.abs() > TRAMMING_TOLERANCE { "verify-mesh-high" } else { "" };
        // Probed elsewhere than the corner: the nearest point the probe reaches
        let elsewhere = |r: &CornerReading, c: [f64; 2]| (r.at[0] - c[0]).abs() > 0.05 || (r.at[1] - c[1]).abs() > 0.05;
        // The Z where the paper drags less the Z where the probe expects it (the bed it measured, less
        // the correction of the mesh when the paper was read with it applied): zero when they agree
        let gaps: Vec<Option<f64>> = measured
            .iter()
            .enumerate()
            .map(|(i, m)| match (m, probed.get(i)) {
                (Some((z, meshed)), Some(r)) => Some(z - r.left(*meshed)),
                _ => None,
            })
            .collect();
        // The home point first: the reference
        let rows = std::iter::once(TRAM_HOME)
            .chain(0..4)
            .map(|i| (i, &measured[i]))
            .map(|(i, m)| {
                let (z, mode) = match m {
                    Some((z, true)) => (format!("{z:+.2}"), t!("applied")),
                    Some((z, false)) => (format!("{z:+.2}"), t!("off")),
                    None => (String::new(), String::new()),
                };
                let class = if m.is_some_and(|(z, _)| z.abs() > TRAMMING_TOLERANCE) { "verify-mesh-high" } else { "" };
                let reading = probed.get(i).copied();
                let off = reading.is_some_and(|r| elsewhere(&r, points[i]));
                let at = reading.map(|r| format!("X{} Y{}", trimmed(r.at[0], 2), trimmed(r.at[1], 2))).unwrap_or_default();
                let label = match i == TRAM_HOME {
                    true if !probe => t!("Home point (X{x} Y{y}), the reference", x = trimmed(points[i][0], 2), y = trimmed(points[i][1], 2)),
                    true => t!("Home point (X{x} Y{y}): Z0, the reference", x = trimmed(points[i][0], 2), y = trimmed(points[i][1], 2)),
                    false => screw_label(studio, i, corners[i]),
                };
                view! {
                    <tr id=(i == TRAM_HOME).then_some("verify-tram-home-row")>
                        <th>{label}</th>
                        <td class=class>{z}</td>
                        {with_mesh.then(|| view! { <td>{mode}</td> })}
                        {by_probe.then(|| view! {
                            <td title=at>{reading.map(|r| signed(r.bed)).unwrap_or_default()}{off.then_some(" \u{2020}")}</td>
                        })}
                        {probe_mesh.then(|| view! {
                            <td>{reading.and_then(|r| r.mesh).map(signed).unwrap_or_default()}</td>
                            <td class=reading.map(|r| high(r.left(true))).unwrap_or("")>{reading.map(|r| signed(r.left(true))).unwrap_or_default()}</td>
                        })}
                        {by_probe.then(|| view! {
                            <td class=gaps[i].map(high).unwrap_or("")>{gaps[i].map(|g| format!("{g:+.2}")).unwrap_or_default()}</td>
                        })}
                    </tr>
                }
            })
            .collect_view();
        // The probe: the real height of the bed at the corners, what the mesh compensates there
        // and what it leaves
        let probe_summary = (probed.len() >= 4).then(|| {
            let beds: Vec<f64> = probed.iter().take(4).map(|r| r.bed).collect();
            let lefts: Vec<f64> = probed.iter().take(4).map(|r| r.left(true)).collect();
            let worst = |v: &[f64]| v.iter().fold(0.0f64, |m, v| m.max(v.abs()));
            let off = probed.iter().zip(corners).any(|(r, c)| elsewhere(r, c));
            view! {
                <p class="small" id="verify-tram-probe-summary">
                    {match probe_mesh {
                        true => t!("The probe: the bed {spread} mm between the corners, at most {worst} mm off Z0; the mesh compensates it there and leaves {left} mm between them, at most {left_worst} mm off Z0.", spread = trimmed(spread(&beds).unwrap_or(0.0), 2), worst = trimmed(worst(&beds), 2), left = trimmed(spread(&lefts).unwrap_or(0.0), 2), left_worst = trimmed(worst(&lefts), 2)),
                        false => t!("The probe: the bed {spread} mm between the corners, at most {worst} mm off Z0 (no mesh compensates it).", spread = trimmed(spread(&beds).unwrap_or(0.0), 2), worst = trimmed(worst(&beds), 2)),
                    }}
                    {probed.get(TRAM_HOME).map(|r| format!(" {}", t!("At the home point it reads {z} mm: the homing measured Z there, so about 0 (else the probe does not repeat itself).", z = signed(r.bed))))}
                </p>
                {off.then(|| view! { <p class="small muted">{t!("\u{2020} Out of the reach of the probe: measured at the nearest point it reaches (in the tooltip).")}</p> })}
            }
        });
        // Every corner measured the same way: its verdict
        let all: Option<Vec<(f64, bool)>> = measured[..4].iter().copied().collect();
        let meshed = all.as_ref().filter(|a| a.iter().all(|(_, m)| *m)).map(|a| a.iter().map(|(z, _)| *z).collect::<Vec<f64>>());
        let bare = all.as_ref().filter(|a| a.iter().all(|(_, m)| !*m)).map(|a| a.iter().map(|(z, _)| *z).collect::<Vec<f64>>());
        let verdict = meshed.and_then(|z| mesh_check(&z)).map(|check| match check {
            MeshCheck::Matches => ("small ok", format!("{} \u{2713}", t!("With the mesh applied the paper drags at Z0 at every corner: the mesh matches the bed. Nothing to turn."))),
            MeshCheck::ZOffset(m) => ("small warn-text", t!("Every corner off alike, {mm} mm: the Z offset, not the mesh. Redo the paper test (step 2), then probe the mesh again.", mm = format!("{m:+.2}"))),
            MeshCheck::Corners(list) => {
                let list = list.iter().map(|i| bed_side(studio, corners[*i])).collect::<Vec<_>>().join(", ");
                ("small field-error", match by_probe {
                    // The comparison with the probe follows
                    true => t!("The mesh does not match the bed at: {corners}. Below zero the nozzle stays high there (the paper loose at Z0), above zero it presses. If a knob was turned after the mesh was probed, probe it again (step 3).", corners = list),
                    false => t!("The mesh does not match the bed at: {corners}. Below zero the nozzle stays high there (the paper loose at Z0), above zero it presses. If a knob was turned after the mesh was probed, probe it again (step 3). If not, press \u{201c}Probe the corners (G30)\u{201d}: the last column of the table then tells whether the probe agrees with the paper there.", corners = list),
                })
            }
        });
        // The paper against the probe, corner by corner: where they differ the probe and the nozzle
        // disagree (a mesh only knows the probe); alike at every corner, Z0 itself
        let disagree = {
            let flagged: Vec<usize> = (0..gaps.len()).filter(|i| gaps[*i].is_some_and(|g| g.abs() > TRAMMING_TOLERANCE)).collect();
            // The four corners, and the home point when measured
            let every: Option<Vec<f64>> = gaps[..4].iter().copied().collect::<Option<Vec<f64>>>().map(|mut g| {
                g.extend(gaps[TRAM_HOME]);
                g
            });
            let alike = every.filter(|g| !flagged.is_empty() && spread(g).is_some_and(|s| s <= TRAMMING_TOLERANCE)).map(|g| g.iter().sum::<f64>() / g.len() as f64);
            match (alike, flagged.is_empty()) {
                (Some(mm), _) => Some(match with_mesh {
                    true => t!("The paper and the probe differ alike at every corner, {mm} mm: the probe reads the bed off the Z0 of the paper test (the bed or Z moved since the homing, or the Z offset is off). Home again (step 1) and probe the corners again; if it stays, redo the paper test (step 2) and probe the mesh again (step 3).", mm = format!("{mm:+.2}")),
                    false => t!("The paper and the probe differ alike at every corner, {mm} mm: the probe reads the bed off the Z0 of the paper test (the bed or Z moved since the homing, or the Z offset is off). Home again (step 1) and probe the corners again; if it stays, redo the paper test (step 2).", mm = format!("{mm:+.2}")),
                }),
                (None, false) => {
                    let list = flagged
                        .iter()
                        .map(|i| match *i == TRAM_HOME {
                            true => t!("the home point"),
                            false => bed_side(studio, corners[*i]),
                        })
                        .collect::<Vec<_>>()
                        .join(", ");
                    Some(match with_mesh {
                        true => t!("The paper and the probe disagree at: {corners} (the last column). The mesh knows only what the probe measures: it cannot correct this. In this order: repeat the paper there (its feel varies some 0.02 mm); probe the corners again (the probe must repeat its readings within 0.02 mm, else the probe or Z is at fault); check the probe offset (M851 X Y); then the mechanics: the carriage tilts as it moves (the probe is beside the nozzle) or the probe mount bends.", corners = list),
                        false => t!("The paper and the probe disagree at: {corners} (the last column). In this order: repeat the paper there (its feel varies some 0.02 mm); probe the corners again (the probe must repeat its readings within 0.02 mm, else the probe or Z is at fault); check the probe offset (M851 X Y); then the mechanics: the carriage tilts as it moves (the probe is beside the nozzle) or the probe mount bends. Trust the paper: it is the nozzle that prints.", corners = list),
                    })
                }
                (None, true) => None,
            }
        };
        // The home point: the paper test set Z0 there and the mesh corrects nothing there, so the
        // paper drags at about Z0. Off: Z0 itself moved since the paper test, every point with it
        let home = measured[TRAM_HOME].map(|(z, _)| match z.abs() <= TRAMMING_TOLERANCE {
            true if !probe => ("small ok", format!("{} \u{2713}", t!("At the home point, the reference, the paper drags {z} mm from where it did in the paper test: it holds there.", z = format!("{z:+.2}")))),
            false if !probe => ("small field-error", t!("At the home point, the reference, the paper drags {z} mm from where it did in the paper test: a knob turned since moved the bed there, or the homing does not repeat itself. Compare the corners with this one; when they are done, repeat the paper test (step 2).", z = format!("{z:+.2}"))),
            true => ("small ok", format!("{} \u{2713}", t!("At the home point, the reference, the paper drags at Z {z}: Z0 holds there.", z = format!("{z:+.2}")))),
            false => ("small field-error", match with_mesh {
                true => t!("At the home point, the reference of the mesh, the paper drags at Z {z}, not at Z0: Z0 moved since the paper test (the homing does not repeat itself, or the Z offset changed), and every corner moved with it: compare them with this one. Home again (step 1) and check it again; if it stays, redo the paper test (step 2) and probe the mesh again (step 3).", z = format!("{z:+.2}")),
                false => t!("At the home point, the reference, the paper drags at Z {z}, not at Z0: Z0 moved since the paper test (the homing does not repeat itself, or the Z offset changed), and every corner moved with it: compare them with this one. Home again (step 1) and check it again; if it stays, redo the paper test (step 2).", z = format!("{z:+.2}")),
            }),
        });
        // Without the mesh: the bed at each corner, the knobs to turn
        let plan = bare.and_then(|z| {
            let readings: Vec<CornerReading> = corners.iter().zip(z).map(|(c, z)| CornerReading { at: *c, bed: z, mesh: None }).collect();
            screws.with(|s| tramming_plan(&readings, s, &screw_positions(studio, screws)).map(|p| (p, s.pitch)))
        });
        Some(view! {
            {mesh_table(Some("verify-tram-corners"), view! {
                <tr>
                    <th>{t!("Corner")}</th>
                    {match z0 == 0.0 {
                        true => view! { <th>{t!("The paper drags at Z")}</th> }.into_any(),
                        false => view! { <th title=t!("The Z where the paper drags, less the one of the paper test (Z {z} on this board)", z = trimmed(z0, 2))>{t!("The paper drags at (mm from the paper test)")}</th> }.into_any(),
                    }}
                    {with_mesh.then(|| view! { <th>{t!("Mesh")}</th> })}
                    {by_probe.then(|| view! { <th>{t!("Bed (G30)")}</th> })}
                    {probe_mesh.then(|| view! { <th>{t!("Mesh there")}</th><th>{t!("With the mesh")}</th> })}
                    {by_probe.then(|| view! { <th title=t!("The Z where the paper drags, less the Z where the probe expects it (the bed it measured, less the mesh when applied): zero when the probe and the nozzle agree")>{t!("Paper \u{2212} probe")}</th> })}
                </tr>
            }, rows)}
            {probe_summary}
            {home.map(|(class, text)| view! { <p class=class id="verify-tram-home">{text}</p> })}
            {verdict.map(|(class, text)| view! { <p class=class id="verify-tram-verdict">{text}</p> })}
            {disagree.map(|text| view! { <p class="small field-error" id="verify-tram-disagree">{text}</p> })}
            {plan.map(|(p, pitch)| view! {
                <p class=if p.level() { "small ok" } else { "small" } id="verify-paper-verdict">{tram_verdict(p.level(), pitch)}</p>
                {plan_table(studio, &p)}
                {(!with_mesh && !p.level()).then(|| after_knobs(probe))}
            })}
        })
    };
    let body = view! {
        {clean_nozzle_note(studio, t!("Check that the nozzle is clean: no filament hanging from it nor stuck to its tip (the paper would drag on the filament, not on the nozzle, and every height measured here would be off). If it is not, heat the hot-end, pull the filament off with tweezers, wipe the tip with a brass brush and turn it off again; its Heat and Off are in:"))}
        {step("1", t!("Home every axis first: these steps need the position known."), view! {
            <div class="row-actions">
                <button class="btn btn-primary" id="verify-level-home" prop:disabled=move || !ctx.idle() title=move || home_tip(ctx, true) on:click=home>{home_label(true)}</button>
                <span class="small mono">{move || position_text(pos)}</span>
                {move || homed().then(|| view! { <span class="ok small" id="verify-level-homed">{t!("Homed \u{2713}")}</span> })}
            </div>
            {note_view(home_note)}
        })}
        {step("2", if probe {
            t!("Z offset (paper test): at the probe point, lower the nozzle until a sheet of paper drags a little under it. The probe offset follows, and the machine homes again with it.")
        } else {
            t!("Z zero (paper test): lower the nozzle until a sheet of paper drags a little under it. The Z homing point follows.")
        }, view! {
            <ol class="verify-rules small">
                <li>{match probe {
                    true => t!("\u{201c}Go there (Z 1)\u{201d}: the nozzle goes over the probe point (where the probe homes Z), 1 mm above the bed."),
                    false => t!("\u{201c}Go there (Z 1)\u{201d}: the nozzle goes 1 mm above the bed."),
                }}</li>
                <li>{t!("Slide a sheet of plain paper (80 g/m\u{b2}, about 0.1 mm) under the nozzle and lower it with the Z buttons, moving the paper back and forth, until it drags a little: it still slides, but you feel the nozzle rubbing it. Remember that feel: the other steps compare with it.")}</li>
                <li>{match probe {
                    true => t!("Take the paper out and press \u{201c}The paper drags now\u{201d}: the probe offset follows (applied, saved and set in the configuration) and the machine homes again with it. The probe touches the bed while homing: a sheet left there would be measured as the bed."),
                    false => t!("Take the paper out and press \u{201c}The paper drags now\u{201d}: the Z homing point moves in the configuration (build and flash to use it)."),
                }}</li>
                {probe.then(|| view! {
                    <li>{t!("The nozzle comes back over the probe point at Z 0: slide the paper again, it must drag the same. If it does not, adjust, take the paper out and press again.")}</li>
                })}
            </ol>
            <div class="row-actions">
                <button class="btn" id="verify-paper-go" prop:disabled=move || !ctx.idle() || !homed() title=move || ctx.home_blocked() on:click=to_probe_point>{t!("Go there (Z 1)")}</button>
            </div>
            {jog_rows([false, false, true], &JOG_PAPER_STEPS, jog_btn)}
            <div class="row-actions">
                <button class="btn btn-primary" id="verify-paper-drags" prop:disabled=move || !ctx.idle() || !homed() title=move || ctx.home_blocked() on:click=touched>{t!("The paper drags now")}</button>
                {move || paper_set.get().map(|text| view! { <span class="ok small" id="verify-paper-set">{text}</span> })}
            </div>
            {paper_live}
            {note_view(paper_note)}
        })}
        {with_mesh.then(|| view! { <MeshSteps ctx=ctx note=note fresh=fresh /> })}
        {probe.then(|| view! { <CornerProbeStep ctx=ctx n=corners_n screws=screws /> })}
        {step(tram_n, match (with_mesh, probe) {
            (true, _) => t!("The corners checked with the paper (bed tramming): the paper test set Z0 at one point, the probe point; here the same paper at four corners tells whether the rest of the bed agrees. The switch picks what is checked:"),
            (false, true) => t!("Bed tramming with the paper, the alternative to step {step} (the probe): the paper test set Z0 at the probe point; here the same paper at four corners measures the bed there, and the table tells which knob to turn and how much.", step = corners_n),
            (false, false) => t!("Bed tramming with the paper: the paper test set Z0; here the same paper at four corners measures the bed there, and the table tells which knob to turn and how much."),
        }, view! {
            {with_mesh.then(|| view! {
                <ul class="verify-rules small">
                    <li>{t!("Mesh applied (on, M420 S1): checks the mesh. The nozzle comes down to Z0 following the mesh, so the paper must drag as in the paper test without touching Z. Nothing is turned: a corner where it needs another Z is one where the mesh does not match what the nozzle finds, and the table tells why.")}</li>
                    <li>{t!("Mesh off (M420 S0): the bed itself, to tram it by its screws with the paper instead of the probe (step {step}): the table tells which knob to turn and how much. After turning any, home and probe the mesh again (step 3).", step = corners_n)}</li>
                </ul>
                <label class="switch-label small">
                    <input type="checkbox" id="verify-tram-mesh" prop:checked=move || tram_mesh.get() on:change=move |ev| tram_mesh.set(event_target_checked(&ev)) />
                    {t!("Bed mesh applied (M420 S1)")}
                </label>
            })}
            {(!with_mesh).then(|| view! {
                <ul class="verify-rules small" id="verify-tram-ways">
                    <li>{t!("By the knobs, directly: at each corner leave Z alone and turn the knob there until the paper drags as in the paper test (loose: the bed up; pinched: the bed down). Go round the four corners until none needs turning, two or three rounds: each knob moves the bed a little at the others.")}</li>
                    <li>{t!("By the numbers: at each corner move the nozzle, not the knob, until the paper drags, and record its Z. With the four corners, the table tells how much to turn each knob.")}</li>
                </ul>
            })}
            <ol class="verify-rules small">
                <li>{if !probe { t!("Start at the home point, where the paper test was done: the reference of every height. The paper must drag there as it did in that test.") } else { mesh_reference(with_mesh, t!("Start at the home point: where the homing measures Z and the paper test set Z0, the reference of every height. The paper must drag at about Z0 there; off there, every corner is off by as much.")) }}</li>
                <li>{if probe { t!("With no paper under the nozzle, press the home point or a corner (1 to 4): the nozzle rises 5 mm, goes there and comes down to Z0.") } else { t!("With no paper under the nozzle, press the home point or a corner (1 to 4): the nozzle rises 5 mm, goes there and comes down to the height of the paper test.") }}</li>
                <li>{match with_mesh {
                    true => t!("Slide the paper under the nozzle. Loose: lower it with the Z \u{2212} buttons; pinched: raise it with Z +; until it drags as in the paper test."),
                    false => t!("Slide the paper under the nozzle. By the knobs: turn the one there until it drags as in the paper test. By the numbers: loose, lower the nozzle with the Z \u{2212} buttons; pinched, raise it with Z +; until it drags."),
                }}</li>
                <li>{t!("Press \u{201c}The paper drags here\u{201d}: the Z of the nozzle goes to the table. Only read: nothing changes on the board.")}</li>
                <li>{t!("Take the paper out and go to the next corner. With the four, the verdict appears under the table; the home point has its own.")}</li>
                {probe.then(|| view! {
                    <li>{t!("To compare, \u{201c}Probe the corners (G30)\u{201d}, with no paper on the bed: the probe measures the same corners and the home point, and the last column tells how far the paper is from where the probe expects it. Where they differ, the probe and the nozzle disagree there.")}</li>
                })}
            </ol>
            <div class="row-actions">
                {corner_go(TRAM_HOME)}
                <span class="small">{t!("Corner")}</span>
                {corner_go(0)}{corner_go(1)}{corner_go(2)}{corner_go(3)}
                {probe.then(|| view! {
                    <button class="btn btn-small" id="verify-tram-probe" title=move || tip(&t!("The probe measures the bed at the four corners and the home point: its real height there and, with a bed mesh, what the mesh compensates and what it leaves"), ctx.home_blocked()) prop:disabled=move || !ctx.idle() || !ctx.homed.get() on:click=probe_corners_run>{t!("Probe the corners (G30)")}</button>
                })}
                <button class="btn btn-small" id="verify-tram-lift" title=move || tip(&t!("The tool presses the bed too hard: move it 10 mm up before turning the knob"), ctx.move_blocked()) prop:disabled=move || !ctx.can_move() on:click=move |_| act(ctx, at("leveling", tram_n).doing(t!("Raising Z"), t!("room to turn a knob")), tram_note, move || async move {
                    let commands = verify::jog_wait('Z', 10.0, JOG_FEED_Z);
                    // Off the point: its Z is not where the paper drags (pressing the point again
                    // brings the nozzle back down to Z0 there)
                    at_corner.set(None);
                    send_all(studio, &powered(studio, commands), LONG_MS).await?;
                    tram_pos.set(position(studio).await?);
                    Ok(t!("Z raised 10 mm. To measure again, press the point: the nozzle comes back down to Z0 there."))
                })>{t!("Raise Z 10 mm")}</button>
            </div>
            {jog_rows([false, false, true], &JOG_PAPER_STEPS, tram_jog)}
            <div class="row-actions">
                <button class="btn btn-primary" id="verify-tram-drags" prop:disabled=move || !ctx.idle() || at_corner.get().is_none() title=move || tip(&t!("Reads where the nozzle is (M114) into the table: nothing changes on the board"), ctx.blocked().or_else(|| at_corner.get().is_none().then(not_at_corner))) on:click=paper_drags>{t!("The paper drags here")}</button>
                <span class="small mono">{move || position_text(tram_pos)}</span>
            </div>
            {tram_table}
            {(!probe).then(|| screw_settings(ctx, screws, false))}
            {note_view(tram_note)}
        })}
        {note_view(note)}
    };
    let intro = match with_mesh {
        true => t!("Z0 at the bed (paper test), the bed mesh (the probe measures the bed on a grid of points and every move follows it) and the bed trammed by its screws, with the mesh applied or not: the first layer at the same height everywhere."),
        false => t!("Z0 at the bed (paper test) and the bed trammed by its screws: the first layer at the same height everywhere."),
    };
    section(ctx, "leveling", intro, body, || {})
}

/// The points of the tramming with the paper: the four corners, then the home point
const TRAM_POINTS: usize = 5;

/// A text about the home point, and with a bed mesh that it is its reference too
fn mesh_reference(with_mesh: bool, text: String) -> String {
    match with_mesh {
        true => format!("{text} {}", t!("The bed mesh corrects nothing there: it is its reference too, applied or not.")),
        false => text,
    }
}

/// The home point among the points of the tramming ([TRAM_POINTS]): the Z probe point, where the
/// homing measures Z and the paper test sets Z0 (the reference of the bed mesh)
const TRAM_HOME: usize = 4;

/// The leveling screws of the machine (kept by machine, see [storage::load_bed_screws]): the
/// thread, the way the knobs turn and where they are
fn bed_screws(studio: Studio) -> RwSignal<BedScrews> {
    let machine = StoredValue::new(machine_key(studio));
    let screws = RwSignal::new(storage::load_bed_screws(&machine.get_value()));
    Effect::new(move |_| screws.with(|s| storage::store_bed_screws(&machine.get_value(), s)));
    screws
}

/// Where the leveling screws are: the ones given, else the tramming corners
fn screw_positions(studio: Studio, screws: RwSignal<BedScrews>) -> Vec<[f64; 2]> {
    layout(studio).map(|l| screws.with(|s| s.positions(&l))).unwrap_or_default()
}

/// The side of the bed of a point (its center: the world center), as seen from the front (X0 Y0
/// at the front left, as Marlin)
fn bed_side(studio: Studio, at: [f64; 2]) -> String {
    let center = layout(studio).map(|l| l.world_center).unwrap_or([0.0; 3]);
    match (at[1] < center[1], at[0] < center[0]) {
        (true, true) => t!("front left"),
        (true, false) => t!("front right"),
        (false, false) => t!("back right"),
        (false, true) => t!("back left"),
    }
}

/// `1 front left (X30 Y30)`
fn screw_label(studio: Studio, i: usize, at: [f64; 2]) -> String {
    format!("{} {} (X{} Y{})", i + 1, bed_side(studio, at), trimmed(at[0], 2), trimmed(at[1], 2))
}

/// What to do with a knob: which way, how much (turns, degrees) and what it does to the bed, and
/// the class of its cell
fn turn_text(s: &ScrewTurn, reference: bool) -> (&'static str, String) {
    if reference {
        return ("ok", t!("reference: leave it as it is"));
    }
    if s.level() {
        return ("ok", "\u{2713}".to_string());
    }
    // Coloured as the bed there: low (to go up) or high
    let class = if s.change > 0.0 { "verify-mesh-low" } else { "verify-mesh-high" };
    let way = if s.turns > 0.0 { t!("\u{21bb} clockwise") } else { t!("\u{21ba} counter-clockwise") };
    let degrees = ((s.turns.abs() * 360.0 / 5.0).round() * 5.0) as i64;
    let bed = if s.change > 0.0 { t!("the bed up {mm} mm", mm = trimmed(s.change, 2)) } else { t!("the bed down {mm} mm", mm = trimmed(-s.change, 2)) };
    (class, t!("{way} {turns} turn ({degrees}\u{b0}): {bed}", way = way, turns = format!("{:.2}", s.turns.abs()), degrees = degrees, bed = bed))
}

/// The screws of a [TrammingPlan], one row each: which, and what to do with its knob
fn plan_table(studio: Studio, plan: &TrammingPlan) -> impl IntoView + use<> {
    let rows = plan
        .screws
        .iter()
        .enumerate()
        .map(|(i, s)| {
            let (class, action) = turn_text(s, plan.reference == i);
            // No "-0.000" for what rounds to zero
            let height = if s.height.abs() < 0.0005 { 0.0 } else { s.height };
            view! { <tr><th>{screw_label(studio, i, s.at)}</th><td>{signed(height)}</td><td class=class>{action}</td></tr> }
        })
        .collect_view();
    mesh_table(Some("verify-paper-screws"), view! { <tr><th>{t!("Screw")}</th><th>{t!("Bed")}</th><th>{t!("Knob")}</th></tr> }, rows)
}

/// A table of heights of the bed (`verify-mesh`, scrolled when wide): `id`, its head and its rows
fn mesh_table(id: Option<&'static str>, head: impl IntoView, rows: impl IntoView) -> impl IntoView {
    view! {
        <div class="verify-dyn-wrap">
            <table class="verify-table verify-dyn-table verify-mesh" id=id>
                <thead>{head}</thead>
                <tbody>{rows}</tbody>
            </table>
        </div>
    }
}

/// A height of the bed, signed, to the micron
fn signed(v: f64) -> String {
    format!("{v:+.3}")
}

/// What a tramming plan says: the bed trammed (`level`), else turn the knobs (`pitch` of the
/// screws: the mm of a turn)
fn tram_verdict(level: bool, pitch: f64) -> String {
    match level {
        true => format!("{} \u{2713}", t!("Every screw within {tol} mm of the reference: the bed is trammed.", tol = trimmed(TRAMMING_TOLERANCE, 2))),
        false => t!("Turn each knob as the table says, then measure again: turning one moves the bed a little at the others, two or three rounds. Seen from above; a full turn moves the bed {pitch} mm.", pitch = trimmed(pitch, 2)),
    }
}

/// What to do once the knobs are turned, without a bed mesh: they move the bed where Z0 is set too
fn after_knobs(probe: bool) -> impl IntoView {
    view! {
        <p class="small" id="verify-after-knobs">{match probe {
            true => t!("After turning the knobs, home again (step 1) before measuring: the bed moved where the probe homes Z too."),
            false => t!("When the corners are done, check the home point with the paper: if the knobs moved the bed there, repeat the paper test (step 2)."),
        }}</p>
    }
}

/// The thread of the leveling screws, the way their knobs turn and where they are
fn screw_settings(ctx: Ctx, screws: RwSignal<BedScrews>, probe: bool) -> impl IntoView {
    let studio = ctx.studio;
    let positions = move || screw_positions(studio, screws);
        let pitch = move || screws.with(|s| s.pitch);
        let raises = move || screws.with(|s| s.clockwise_raises);
        let count = positions().len();
        view! {
            <div class="row-actions">
                <label for="verify-screw-thread" class="small">{t!("Screws")}</label>
                <select id="verify-screw-thread" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:change=move |ev| {
                    if let Ok(p) = event_target_value(&ev).parse::<f64>() {
                        screws.update(|s| s.pitch = p);
                    }
                }>
                    {SCREW_PITCHES.iter().map(|(thread, p)| view! {
                        <option value=p.to_string() prop:selected=move || (pitch() - p).abs() < 1e-9>{t!("{thread} ({pitch} mm per turn)", thread = *thread, pitch = trimmed(*p, 2))}</option>
                    }).collect_view()}
                </select>
                <select id="verify-screw-way" aria-label=t!("Which way the screws turn") prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:change=move |ev| {
                    let raises = event_target_value(&ev) == "raises";
                    screws.update(|s| s.clockwise_raises = raises);
                }>
                    <option value="raises" prop:selected=raises>{t!("Clockwise from above raises the bed")}</option>
                    <option value="lowers" prop:selected=move || !raises()>{t!("Clockwise from above lowers the bed")}</option>
                </select>
            </div>
            <details class="small">
                <summary>{t!("Where the screws are (X, Y)")}</summary>
                <div class="row-actions">
                    {(0..count).map(|i| {
                        let set = move |k: usize, v: f64| {
                            let current = positions();
                            screws.update(|s| {
                                let mut list = current.clone();
                                if let Some(point) = list.get_mut(i) {
                                    point[k] = v;
                                }
                                s.at = Some(list);
                            });
                        };
                        let coord = move |k: usize| positions().get(i).map(|p| trimmed(p[k], 2)).unwrap_or_default();
                        view! {
                            <span class="small">{move || positions().get(i).map(|p| format!("{} {}", i + 1, bed_side(studio, *p))).unwrap_or_default()}</span>
                            <input class="verify-number" type="number" name=format!("verify-screw-{i}-x") aria-label=t!("Screw {n}, {axis} (mm)", n = i + 1, axis = "X") step="0.1" prop:value=move || coord(0) on:change=move |ev| if let Ok(v) = event_target_value(&ev).parse() { set(0, v) } />
                            <input class="verify-number" type="number" name=format!("verify-screw-{i}-y") aria-label=t!("Screw {n}, {axis} (mm)", n = i + 1, axis = "Y") step="0.1" prop:value=move || coord(1) on:change=move |ev| if let Ok(v) = event_target_value(&ev).parse() { set(1, v) } />
                        }
                    }).collect_view()}
                    <button class="btn btn-small" prop:disabled=move || screws.with(|s| s.at.is_none()) title=move || screws.with(|s| s.at.is_none()).then(|| t!("The screws are at the tramming corners already.")) on:click=move |_| screws.update(|s| s.at = None)>{t!("At the tramming corners")}</button>
                </div>
                <p class="small muted">{match probe {
                    true => t!("The probe measures as near each screw as it reaches, and the height of the bed at the screw follows from the four points. The tramming corners by default."),
                    false => t!("The height of the bed at each screw follows from the four corners measured with the paper. The tramming corners by default."),
                }}</p>
            </details>
        }
}

/// The tool to probe offset X and Y the board uses (`M851`), else the one of the configuration:
/// where `G30 X Y` puts the nozzle for the probe to be there
async fn probe_xy_offset(studio: Studio) -> Result<[f64; 2], String> {
    let offset = board_probe_offset(studio).await?.unwrap_or_default();
    let config = |axis: &str| axis_value(studio, "DEFAULT_PROBE_OFFSET_FU", axis).unwrap_or(0.0);
    Ok([offset[0].unwrap_or_else(|| config("x")), offset[1].unwrap_or_else(|| config("y"))])
}

/// Probes the bed at each point (`G30 X Y`, the probe there, the soft end-stops on) and reads the
/// bed mesh there (`M420 V`, `with_mesh`): the readings, as each one comes (`progress`), and the
/// mesh report
async fn probe_bed_at(
    studio: Studio,
    points: &[[f64; 2]],
    with_mesh: bool,
    progress: impl Fn(&[CornerReading]),
) -> Result<(Vec<CornerReading>, Option<MeshReport>), String> {
    send_all(studio, &powered(studio, verify::probing_start()), SHORT_TIMEOUT_MS).await?;
    let mut out = Vec::new();
    for p in points {
        let lines = send_all(studio, &[verify::probe_at(*p)], LONG_MS).await?;
        let [x, y, z] = parse_probe(&lines).ok_or_else(|| t!("G30 reported no Z"))?;
        out.push(CornerReading { at: [x, y], bed: z, mesh: None });
        progress(&out);
    }
    let mut report = None;
    if with_mesh {
        let mesh = parse_mesh(&send_all(studio, &[verify::MESH_REPORT.into()], SHORT_TIMEOUT_MS).await?);
        for r in out.iter_mut() {
            r.mesh = mesh.height(r.at[0], r.at[1]);
        }
        report = Some(mesh);
    }
    Ok((out, report))
}

/// The leveling screws of the bed, the bed measured by the probe by each one (`G30`), before the
/// tramming: the height of the bed at each screw above the bed plane of the homing (where the paper
/// test set Z0) and which way to turn its knob and how much, to bring it as high as the reference
/// screw (left as it is). With a bed mesh, also its correction there and what is left at Z0 with it
/// applied. The probe measures the bed itself (printhor turns the mesh off while it probes): the
/// correction is the mesh's at that point (`M420 V`). The thread of the screws, the way the knobs
/// turn and where the screws are (the tramming corners unless given) are kept by machine; a second
/// measurement tells when the knobs moved the bed the other way
#[component]
fn CornerProbeStep(ctx: Ctx, n: &'static str, screws: RwSignal<BedScrews>) -> impl IntoView {
    let studio = ctx.studio;
    let with_mesh = studio.has_feature("with-mesh-leveling");
    let note = RwSignal::new(None);
    let readings = RwSignal::new(Vec::<CornerReading>::new());
    let mesh = RwSignal::new(None::<MeshReport>);
    let positions = move || screw_positions(studio, screws);
    let plan = Memo::new(move |_| tramming_plan(&readings.get(), &screws.get(), &positions()));
    // The bed moved the other way than the last plan asked at the screws turned since: the way of
    // the knobs switched
    let switched = RwSignal::new(false);
    // The bed at the probe point (Z0) before and after the screws: drift, steps lost in Z or a
    // probe that does not repeat itself
    let zero = RwSignal::new(None::<(f64, Option<f64>)>);
    let run = move |_| {
        act(ctx, at("leveling", n).doing(t!("Probing by the screws"), t!("which knob to turn and how much")), note, move || async move {
            let layout = layout(studio).ok_or_else(|| t!("No geometry"))?;
            let probe = probe_xy_offset(studio).await?;
            // The plan just followed, to compare the next one with (the same screws)
            let at = positions();
            let before = plan.get_untracked().filter(|p| p.screws.iter().map(|s| s.at).eq(at.iter().copied()));
            switched.set(false);
            readings.set(Vec::new());
            mesh.set(None);
            zero.set(None);
            // The soft end-stops back on (the paper test turns them off)
            send_all(studio, &powered(studio, verify::probing_start()), SHORT_TIMEOUT_MS).await?;
            let center = studio.with_resolved(|r| r.z_probe_point()).unwrap_or([0.0, 0.0]);
            let at_center = verify::probe_at(center);
            let first = parse_probe(&send_all(studio, std::slice::from_ref(&at_center), LONG_MS).await?).ok_or_else(|| t!("G30 reported no Z"))?[2];
            zero.set(Some((first, None)));
            let (out, report) = probe_bed_at(studio, &probe_points(&layout, &at, probe), with_mesh, |r| readings.set(r.to_vec())).await?;
            readings.set(out.clone());
            mesh.set(report);
            let last = parse_probe(&send_all(studio, &[at_center], LONG_MS).await?).ok_or_else(|| t!("G30 reported no Z"))?[2];
            zero.set(Some((first, Some(last))));
            let now = tramming_plan(&out, &screws.get_untracked(), &at);
            if let (Some(before), Some(now)) = (before, now)
                && turned_the_other_way(&before, &now) == Some(true)
            {
                screws.update(|s| s.clockwise_raises = !s.clockwise_raises);
                switched.set(true);
            }
            Ok(String::new())
        })
    };
    let table = move || {
        let rows = readings.get();
        if rows.is_empty() {
            return None;
        }
        let report = mesh.get();
        let has_mesh = report.as_ref().is_some_and(|m| !m.grid.is_empty());
        let plan = plan.get();
        let lefts: Vec<f64> = rows.iter().map(|r| r.left(true)).collect();
        let outside = report.as_ref().is_some_and(|m| has_mesh && rows.iter().any(|r| !m.covers(r.at[0], r.at[1])));
        let mesh_off = report.as_ref().is_some_and(|m| has_mesh && !m.enabled);
        let left_too_much = has_mesh && lefts.iter().any(|v| v.abs() > TRAMMING_TOLERANCE);
        let complete = rows.len() == positions().len();
        Some(view! {
            {mesh_table(Some("verify-corners"), view! {
                <tr>
                    <th>{t!("Screw")}</th>
                    <th>{t!("Probed at")}</th>
                    <th>{t!("Bed (G30)")}</th>
                    {has_mesh.then(|| view! { <th>{t!("Mesh")}</th><th>{t!("With the mesh")}</th> })}
                    <th>{t!("Knob")}</th>
                </tr>
            }, view! {
                {rows.iter().enumerate().map(|(i, r)| {
                    let screw = plan.as_ref().filter(|_| complete).and_then(|p| p.screws.get(i).map(|s| (*s, p.reference == i)));
                    let (class, action) = screw.map(|(s, reference)| turn_text(&s, reference)).unwrap_or(("", String::new()));
                    let label = screw.map(|(s, _)| screw_label(studio, i, s.at)).unwrap_or_else(|| (i + 1).to_string());
                    let covered = report.as_ref().is_none_or(|m| m.covers(r.at[0], r.at[1]));
                    let left_class = if r.left(true).abs() > TRAMMING_TOLERANCE { "verify-mesh-high" } else { "" };
                    view! {
                        <tr>
                            <th>{label}</th>
                            <td class="mono">{format!("X{} Y{}", trimmed(r.at[0], 2), trimmed(r.at[1], 2))}</td>
                            <td>{signed(r.bed)}</td>
                            {has_mesh.then(|| view! {
                                <td>{r.mesh.map(signed).unwrap_or_default()}{(!covered).then_some(" *")}</td>
                                <td class=left_class>{signed(r.left(true))}</td>
                            })}
                            <td class=class>{action}</td>
                        </tr>
                    }
                }).collect_view()}
            })}
            {has_mesh.then(|| view! {
                <p class="small">{t!("With the mesh: {spread} mm between the screws, at most {worst} mm off Z0.", spread = trimmed(spread(&lefts).unwrap_or(0.0), 2), worst = trimmed(lefts.iter().fold(0.0f64, |m, v| m.max(v.abs())), 2))}</p>
            })}
            {plan.filter(|_| complete).map(|p| {
                let level = p.level();
                view! {
                    <p class=if level { "small ok" } else { "small" } id="verify-screws-verdict">
                        {tram_verdict(level, screws.with_untracked(|s| s.pitch))}
                    </p>
                    {(p.twist > 2.0 * TRAMMING_TOLERANCE).then(|| view! {
                        <p class="small warn-text">{match with_mesh {
                            true => t!("The bed is twisted: the fourth screw is {twist} mm off the plane of the other three (the bed or the frame). The knobs take it out only by bending the bed; the mesh corrects what is left.", twist = trimmed(p.twist, 2)),
                            false => t!("The bed is twisted: the fourth screw is {twist} mm off the plane of the other three (the bed or the frame). The knobs take it out only by bending the bed.", twist = trimmed(p.twist, 2)),
                        }}</p>
                    })}
                    {(!with_mesh && !level).then(|| after_knobs(true))}
                    {(with_mesh && !level).then(|| view! {
                        <p class="small">{t!("After turning the knobs the bed mesh no longer matches the bed: home (step 1) and probe the mesh again (step 3) once the screws are done.")}</p>
                    })}
                }
            })}
            {zero.get().and_then(|(first, last)| last.map(|last| (first, last))).map(|(first, last)| {
                let drift = (last - first).abs();
                view! {
                    <p class="small" id="verify-screws-zero">{t!("At the probe point, where the paper test set Z 0: {first} mm before the screws, {last} mm after.", first = signed(first), last = signed(last))}</p>
                    {(drift > PROBE_REPEATABILITY).then(|| view! {
                        <p class="small field-error">{t!("It moved {drift} mm while probing: the probe does not repeat itself or Z loses steps. The table is not reliable: check the probe (three probes at one point) and the Z motion before turning anything.", drift = trimmed(drift, 2))}</p>
                    })}
                    {(drift <= PROBE_REPEATABILITY && first.abs() > TRAMMING_TOLERANCE).then(|| view! {
                        <p class="small warn-text">{t!("The bed at the probe point is not where the homing found it (a knob turned since, or the Z offset changed): home again before the check with the paper.")}</p>
                    })}
                }
            })}
            {switched.get().then(|| view! {
                <p class="small field-error" id="verify-screws-other-way">
                    {t!("The bed moved the other way than asked at the screws turned: the knobs of this bed turn the other way. The direction is switched; turn them back and as the table says now.")}
                </p>
            })}
            {outside.then(|| view! { <p class="small muted">{t!("* Outside the probed area of the mesh: extrapolated there (the cells at its edge go on in a straight line).")}</p> })}
            {mesh_off.then(|| view! { <p class="small muted">{t!("The mesh is not applied now: the column with the mesh is what it would leave.")}</p> })}
            {left_too_much.then(|| view! { <p class="small field-error">{t!("The mesh leaves more than {tol} mm at a screw: it does not match the bed (probed before a change of the Z offset or of the knobs, or the screw outside its area). Probe it again (G29).", tol = trimmed(TRAMMING_TOLERANCE, 2))}</p> })}
        })
    };
    // The tramming with the paper, the step after this one
    let paper_step = if with_mesh { "7" } else { "4" };
    let text = match with_mesh {
        true => t!("Optional: the leveling screws measured by the probe, instead of the paper of step {step} with the mesh off; one of the two is enough. With a bed mesh it is worth it when the mesh spreads more than 0.5 mm (step 3): the mesh corrects the rest. With no paper on the bed, the probe measures the bed by each screw (G30), against the probe point where the paper test set Z 0, and the table tells which way to turn each knob and how much to bring it as high as the reference screw, left as it is. After turning any, home and probe the mesh again (step 3). The table also shows the mesh there and what is left with it applied.", step = paper_step),
        false => t!("Optional: the leveling screws measured by the probe, instead of the paper of step {step}; one of the two is enough. With no paper on the bed, the probe measures the bed by each screw (G30), against the probe point where the paper test set Z 0, and the table tells which way to turn each knob and how much to bring it as high as the reference screw, left as it is.", step = paper_step),
    };
    step(n, text, view! {
        {screw_settings(ctx, screws, true)}
        <div class="row-actions">
            <button class="btn btn-primary" id="verify-corners-probe" prop:disabled=move || !ctx.idle() || !ctx.homed.get() title=move || ctx.home_blocked() on:click=run>{t!("Probe by the screws (G30)")}</button>
        </div>
        {table}
        {note_view(note)}
    })
}

/// The steps of the bed mesh (`with-mesh-leveling`): probed (`G29`), shown, applied (`M420`) and
/// saved
#[component]
fn MeshSteps(ctx: Ctx, note: Note, fresh: RwSignal<bool>) -> impl IntoView {
    let studio = ctx.studio;
    let mesh = RwSignal::new(None::<MeshReport>);
    let fade = RwSignal::new(10.0);
    // The input of the fade height follows what the board reports (any M420, G29)
    Effect::new(move |_| {
        if let Some(f) = studio.console.fade.get() {
            fade.set(f);
        }
    });
    // Probed here (G29), and saved (M500) since the mesh, its state or its fade last changed
    let probed = RwSignal::new(false);
    let saved = RwSignal::new(false);
    Effect::new(move |_| {
        studio.console.leveling.track();
        studio.console.fade.track();
        probed.track();
        saved.set(false);
    });
    // Reads the state of the leveling after a command (each one reports it)
    let leveling = move |commands: Vec<String>, timeout: u32, done: String| {
        async move {
            let lines = send_all(studio, &commands, timeout).await?;
            let report = parse_mesh(&lines);
            // A short report (M420 S/Z) keeps the grid shown
            mesh.update(|m| match m {
                Some(m) if report.grid.is_empty() => {
                    m.enabled = report.enabled;
                    m.fade = report.fade;
                }
                _ => *m = Some(report),
            });
            Ok(done)
        }
    };
    // From a homing of this section: else homed first (a real homing, the bed mesh off)
    let probe = move |_| {
        act(ctx, at("leveling", "3").doing(t!("Probing the mesh"), t!("the bed on the grid")), note, move || async move {
            if !fresh.get_untracked() {
                home_every_axis(ctx, true, unleveled).await?;
                fresh.set(true);
            }
            let done = leveling(powered(studio, vec![verify::SOFT_ENDSTOPS_ON.into(), "G29".into()]), LONG_MS, t!("Probed and applied.")).await?;
            probed.set(true);
            Ok(done)
        })
    };
    let probe_what = move || match fresh.get() {
        true => t!("Probes the bed on the grid (G29), from the homing done here"),
        false => t!("Homes every axis (G28), then probes the bed on the grid (G29)"),
    };
    let grid = move || {
        mesh.get().filter(|m| !m.grid.is_empty()).map(|m| {
            let (lo, hi) = m.range().unwrap_or((0.0, 0.0));
            let spread = hi - lo;
            let columns = m.grid.first().map(Vec::len).unwrap_or(0);
            view! {
                {mesh_table(None, view! {
                    <tr>
                        <th>{t!("Back")}</th>
                        {(0..columns).map(|i| view! { <th>{i}</th> }).collect_view()}
                    </tr>
                }, view! {
                    // The back row on top: as the bed is seen from the front
                    {m.grid.iter().enumerate().rev().map(|(j, row)| view! {
                        <tr>
                            <th>{j}</th>
                            {row.iter().map(|h| {
                                let class = if spread <= 0.0 {
                                    ""
                                } else if *h >= hi - 1e-9 {
                                    "verify-mesh-high"
                                } else if *h <= lo + 1e-9 {
                                    "verify-mesh-low"
                                } else {
                                    ""
                                };
                                view! { <td class=class>{signed(*h)}</td> }
                            }).collect_view()}
                        </tr>
                    }).collect_view()}
                })}
                <p class="small">
                    {t!("From {lo} to {hi} mm: {spread} mm across the bed.", lo = signed(lo), hi = signed(hi), spread = trimmed(spread, 2))}
                    {(spread > 0.5).then(|| view! { " "<span class="warn-text">{t!("More than 0.5 mm: the mesh corrects it, but the first layers carry the correction. Tramming the bed keeps it small: the probing by the screws (step {step}) tells which knob to turn and how much; then home and probe the mesh again.", step = "6")}</span> })}
                </p>
            }
        })
    };
    // The state the board reported last (whatever sent it): the tick of the step
    let state = move || {
        let applied = studio.console.leveling.get()?;
        Some(match (applied, studio.console.fade.get()) {
            (true, Some(f)) if f > 0.0 => t!("The mesh is applied, fading out up to {fade} mm \u{2713}", fade = trimmed(f, 2)),
            (true, Some(_)) => t!("The mesh is applied, it never fades \u{2713}"),
            (true, None) => t!("The mesh is applied \u{2713}"),
            (false, _) => t!("The mesh is off \u{2713}"),
        })
    };
    view! {
        {step("3", t!("Probe the bed on the grid, with no paper on it: the probe goes to every point (a minute or two), then the head parks at the start of the X and Y travel. The mesh is measured from a fresh homing: not homed here yet (step 1, or the paper test), it homes first."), view! {
            <div class="row-actions">
                <button class="btn btn-primary" id="verify-mesh-probe" prop:disabled=move || !ctx.idle() title=move || tip(&probe_what(), ctx.blocked()) on:click=probe>{t!("Probe the mesh (G29)")}</button>
                <button class="btn" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| {
                    act(ctx, at("leveling", "3").doing(t!("Reading the mesh"), t!("the one stored")), note, move || leveling(vec![verify::MESH_REPORT.into()], SHORT_TIMEOUT_MS, String::new()))
                }>{t!("Show the stored mesh (M420 V)")}</button>
                {move || probed.get().then(|| view! { <span class="ok small" id="verify-mesh-probed">{t!("Probed \u{2713}")}</span> })}
            </div>
            {grid}
        })}
        {step("4", t!("Apply it or not: the motors do not move, the logical Z changes. The correction fades out up to the fade height (0: it never fades)."), view! {
            <div class="row-actions">
                <button class="btn" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| {
                    act(ctx, at("leveling", "4").doing(t!("Applying the mesh"), t!("the moves follow the bed")), note, move || leveling(vec![verify::MESH_ON.into()], SHORT_TIMEOUT_MS, String::new()))
                }>{t!("Apply (M420 S1)")}</button>
                <button class="btn" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| {
                    act(ctx, at("leveling", "4").doing(t!("Turning the mesh off"), t!("the moves ignore the mesh")), note, move || leveling(vec![verify::MESH_OFF.into()], SHORT_TIMEOUT_MS, String::new()))
                }>{t!("Off (M420 S0)")}</button>
                <input class="verify-number" type="number" name="verify-fade-height" aria-label=t!("Fade height (mm)") min="0" step="1" prop:value=move || fade.get().to_string() on:change=move |ev| fade.set(event_target_value(&ev).parse().unwrap_or(10.0)) />
                <span class="small">"mm"</span>
                <button class="btn" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| {
                    let command = verify::fade_height(fade.get_untracked());
                    act(ctx, at("leveling", "4").doing(t!("Setting the fade height"), t!("where the correction ends")), note, move || leveling(vec![command], SHORT_TIMEOUT_MS, String::new()))
                }>{t!("Fade height (M420 Z)")}</button>
            </div>
            {move || state().map(|text| view! { <p class="small ok" id="verify-mesh-state">{text}</p> })}
        })}
        {step("5", t!("Save it on the board: the mesh, whether it is applied and the fade height survive the reboot. In the start G-code of the slicer, after G28: M420 S1 (the stored mesh) or G29 (a new one every print)."), view! {
            <div class="row-actions">
                <button class="btn btn-primary" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| act(ctx, at("leveling", "5").doing(t!("Saving"), t!("the mesh kept after a reboot")), note, move || async move {
                    let text = save(studio).await?;
                    saved.set(true);
                    Ok(text)
                })>{t!("Save (M500)")}</button>
                {move || saved.get().then(|| view! { <span class="ok small" id="verify-mesh-saved">{t!("Saved \u{2713}")}</span> })}
            </div>
        })}
    }
}

/// The laser/spindle of an FDM machine: its offset from the probe (the nozzle without one, `M218`),
/// measured on a mark the
/// nozzle leaves on a sheet of paper. The laser aims with a test fire at 1 % of its power (at most
/// [verify::LASER_TEST_FIRE_S] s, the tip up and back down with it on; off at once with Off (`M410`
/// while it fires), Cancel or STOP); the spindle is never turned on
#[component]
fn LaserSpindleSection(ctx: Ctx) -> impl IntoView {
    let studio = ctx.studio;
    let tool = verify::laser_spindle_tool(extruders(studio));
    let note = RwSignal::new(None);
    let pos: Position = RwSignal::new([None; 4]);
    let laser = RwSignal::new(true);
    let with_z = RwSignal::new(true);
    // The test fire is on; its number (a later fire, or Off, cancels the end of an earlier one)
    let firing = RwSignal::new(false);
    let fires = StoredValue::new(0u32);
    // The offset of the board when the tool went to the mark (M218), and the tool is selected
    let board_offset = RwSignal::new(None::<[f64; 3]>);
    let selected = RwSignal::new(false);
    let mark = move || layout(studio).map(|l| {
        let c = middle_of_travel(&l);
        [c[0], c[1]]
    });
    let fire_off = move || {
        fires.update_value(|n| *n += 1);
        firing.set(false);
        ctx.quietly(vec![verify::LASER_OFF.into()]);
    };
    // Off at once: M5 is queued with the motion, it would wait for the rise of the test fire. During
    // a test fire, a quick stop (M410) instead: the laser off at once, the rise (or a jog) stopped
    // where it is, the position kept
    let off_now = move || {
        if firing.get_untracked() {
            fires.update_value(|n| *n += 1);
            firing.set(false);
            if ctx.busy.get_untracked().is_some() {
                ctx.cancel();
            } else if !ctx.stopped.get_untracked() {
                spawn_local(async move {
                    let _ = console::quick_stop(studio, &[]).await;
                    if let Ok(p) = position(studio).await {
                        pos.try_set(p);
                    }
                });
            }
        } else {
            fire_off();
        }
    };
    // Leaving the page: the laser off (at once), and the nozzle selected again (a print after it
    // would run in the frame of the laser/spindle)
    on_cleanup(move || {
        let (on, tool_selected) = (firing.try_get_untracked() == Some(true), selected.try_get_untracked() == Some(true));
        if (on || tool_selected) && studio.console.is_open() {
            spawn_local(async move {
                if on {
                    let _ = console::quick_stop(studio, &[]).await;
                }
                if tool_selected {
                    let _ = send(studio, "T0", SHORT_TIMEOUT_MS).await;
                }
            });
        }
    });
    let fire = move |_| {
        fires.update_value(|n| *n += 1);
        let this = fires.get_value();
        // On from here (the button disabled, Off stops it at once), while the commands go out
        firing.set(true);
        console::comment(studio, at("laser-spindle", "4").doing(t!("Test fire 1 %"), t!("the dot shows where the tip is")).comment(studio));
        spawn_local(async move {
            // The tip goes up and back down to where it is now (M114)
            let fired = async {
                let z = position(studio).await?[2].ok_or_else(|| t!("M114 reported no position"))?;
                send_all(studio, &powered(studio, verify::laser_test_fire(z)), SHORT_TIMEOUT_MS).await
            }
            .await;
            if let Err(e) = fired {
                // M3 may have gone out before the failure: off
                if fires.try_get_value() == Some(this) {
                    firing.try_set(false);
                    let _ = send(studio, verify::LASER_OFF, SHORT_TIMEOUT_MS).await;
                }
                note.try_set(Some((false, explain(&e))));
                return;
            }
            glue::sleep(verify::LASER_TEST_FIRE_S as i32 * 1000).await;
            // Still the same fire, and the page shown: off by itself
            if ctx.alive() && fires.try_get_value() == Some(this) && firing.try_get_untracked() == Some(true) {
                let _ = send(studio, verify::LASER_OFF, SHORT_TIMEOUT_MS).await;
                firing.try_set(false);
            }
        });
    };
    let to_mark = move |_| {
        act(ctx, at("laser-spindle", "2").doing(t!("Nozzle to the mark"), t!("the nozzle marks the paper there")), note, move || async move {
            let at = mark().ok_or_else(|| t!("No geometry"))?;
            fire_off();
            send_all(studio, &powered(studio, verify::nozzle_to_mark(at)), LONG_MS).await?;
            selected.set(false);
            pos.set(position(studio).await?);
            Ok(t!("Mark the paper right under the nozzle tip (a fine pen dot), then take the tool there."))
        })
    };
    let tool_to_mark = move |_| {
        act(ctx, at("laser-spindle", "3").doing(t!("Laser/spindle to the mark"), t!("where its offset puts the tip")), note, move || async move {
            let at = mark().ok_or_else(|| t!("No geometry"))?;
            let lines = send(studio, verify::LASER_SPINDLE_OFFSET_QUERY, SHORT_TIMEOUT_MS).await?;
            let o = verify::parse_laser_spindle_offset(&lines).ok_or_else(|| t!("The board did not report its laser/spindle tool offset (M218): flash a build with it"))?;
            let current = [o[0].unwrap_or(0.0), o[1].unwrap_or(0.0), o[2].unwrap_or(0.0)];
            board_offset.set(Some(current));
            send_all(studio, &powered(studio, verify::laser_spindle_to_mark(tool, at)), LONG_MS).await?;
            selected.set(true);
            pos.set(position(studio).await?);
            Ok(t!(
                "T{tool} selected (offset X {x} Y {y} Z {z} on the board): its tip should be over the mark. Lower it with Z to the focus (the laser: the smallest dot) or until the bit just touches the paper (the spindle, stopped).",
                tool = tool,
                x = trimmed(current[0], 2),
                y = trimmed(current[1], 2),
                z = trimmed(current[2], 2)
            ))
        })
    };
    let over_mark = move |_| {
        act(ctx, at("laser-spindle", "5").doing(t!("Measuring the offset"), t!("the tip over the mark")), note, move || async move {
            let at = mark().ok_or_else(|| t!("No geometry"))?;
            let current = board_offset.get_untracked().ok_or_else(|| t!("Take the laser/spindle to the mark first"))?;
            let p = position(studio).await?;
            let (Some(x), Some(y), Some(z)) = (p[0], p[1], p[2]) else { return Err(t!("M114 reported no position")) };
            let offset = verify::laser_spindle_offset_from_mark(current, [x, y, z], [at[0], at[1], 0.0], with_z.get_untracked());
            let command = verify::tool_offset(tool, offset);
            send_all(studio, &with_save(studio, vec![command]), SHORT_TIMEOUT_MS).await?;
            for (i, axis) in XYZ.into_iter().enumerate() {
                set_axis(ctx, studio_core::machine::targets::LASER_SPINDLE_OFFSET, axis, offset[i]);
            }
            board_offset.set(Some(offset));
            pos.set(position(studio).await?);
            Ok(t!(
                "Laser/spindle tool offset X {x} Y {y} Z {z} (it was X {ox} Y {oy} Z {oz}): on the board (M218, saved with M500) and in the configuration. Check it: away and back, the tip must end over the mark.",
                x = trimmed(offset[0], 2),
                y = trimmed(offset[1], 2),
                z = trimmed(offset[2], 2),
                ox = trimmed(current[0], 2),
                oy = trimmed(current[1], 2),
                oz = trimmed(current[2], 2)
            ))
        })
    };
    let check = move |_| {
        act(ctx, at("laser-spindle", "5").doing(t!("Away and back"), t!("the tip must come back over the mark")), note, move || async move {
            let at = mark().ok_or_else(|| t!("No geometry"))?;
            send_all(studio, &powered(studio, verify::away_and_back(at, 10.0)), LONG_MS).await?;
            pos.set(position(studio).await?);
            Ok(t!("Back over the mark: the tip must be right over it."))
        })
    };
    let to_nozzle = move |_| {
        act(ctx, at("laser-spindle", "5").doing(t!("Back to the nozzle"), t!("the nozzle selected again")), note, move || async move {
            fire_off();
            send_all(studio, &verify::nozzle_selected(), LONG_MS).await?;
            selected.set(false);
            pos.set(position(studio).await?);
            Ok(t!("T0: the nozzle selected again (the laser/spindle off)."))
        })
    };
    // The bed mesh left as it is: the tool works on the leveled bed
    let jog_btn = move |axis: char, mm: f64, label: String| {
        let doing = || at("laser-spindle", "4").doing(t!("Moving"), t!("the tip right over the mark"));
        jog_button(ctx, doing, note, pos, powered, move || ctx.home_blocked(), axis, mm, label)
    };
    let axes = move || studio.with_resolved(|r| r.xyz()).unwrap_or([true; 3]);
    let homed = move || ctx.homed.get();
    let body = view! {
        <div class="row-actions">
            <label class="verify-check">
                <input type="radio" name="verify-tool-kind" prop:checked=move || laser.get() on:change=move |_| laser.set(true) />
                {t!("A laser")}
            </label>
            <label class="verify-check">
                <input type="radio" name="verify-tool-kind" prop:checked=move || !laser.get() on:change=move |_| { fire_off(); laser.set(false) } />
                {t!("A spindle")}
            </label>
        </div>
        <p class="note small" role="note">
            {move || if laser.get() {
                t!("A laser burns and blinds, also at 1 %: everyone in the room wears the goggles for its wavelength, nothing flammable on the bed but the test sheet, and never look at the dot without them. The test fire lasts {s} s at most; Off, Cancel and STOP (Esc) turn it off at once.", s = verify::LASER_TEST_FIRE_S)
            } else {
                t!("The spindle is never turned on here: keep the hands away from the bit while it moves.")
            }}
        </p>
        {step("1", t!("Home every axis (the bed leveled: the mesh as it is)."), view! {
            <div class="row-actions">
                <button class="btn" prop:disabled=move || !ctx.idle() title=move || home_tip(ctx, false) on:click=move |_| home_all(ctx, at("laser-spindle", "1"), note, pos, false, false, || ())>{home_label(false)}</button>
                <span class="small mono">{move || position_text(pos)}</span>
            </div>
        })}
        {step("2", t!("Lay a sheet of paper on the middle of the bed (taped). The nozzle goes {z} mm above its middle: mark the paper right under the nozzle tip with a fine pen.", z = trimmed(verify::MARK_Z, 2)), view! {
            <div class="row-actions">
                <button class="btn" prop:disabled=move || !ctx.idle() || !homed() title=move || ctx.home_blocked() on:click=to_mark>{t!("Nozzle to the mark (T0)")}</button>
            </div>
        })}
        {step("3", t!("The laser/spindle goes to the same point with the offset of the board (T{tool}): 5 mm up first, the head does not move at the tool change.", tool = tool), view! {
            <div class="row-actions">
                <button class="btn" prop:disabled=move || !ctx.idle() || !homed() title=move || ctx.home_blocked() on:click=tool_to_mark>{move || t!("Laser/spindle to the mark (T{tool})", tool = tool)}</button>
            </div>
        })}
        {step("4", t!("Bring its tip right over the mark: X and Y, and Z to the focus (the laser) or to touch the paper (the spindle). The laser shows where it hits with a test fire at 1 %: the tip goes {mm} mm up and back down with it on.", mm = trimmed(verify::LASER_TEST_FIRE_RISE, 2)), view! {
            <div class="row-actions">
                <Show when=move || laser.get()>
                    <button class="btn btn-danger" id="verify-laser-fire" prop:disabled=move || !ctx.idle() || !selected.get() || firing.get() title=move || ctx.blocked().or_else(|| (!selected.get()).then(tool_not_selected)).or_else(|| firing.get().then(|| t!("The laser is firing: wait until it is off."))) on:click=fire>{t!("Test fire 1 %")}</button>
                </Show>
                <button class="btn" id="verify-laser-off" prop:disabled=move || !studio.console.is_open() title=move || studio.console.closed_reason() on:click=move |_| off_now()>{t!("Off")}</button>
                {move || firing.get().then(|| view! { <span class="field-error small">{t!("Laser on (1 %)")}</span> })}
            </div>
            {move || jog_rows(axes(), &[], jog_btn)}
            <div class="row-actions">
                <span class="small mono">{move || position_text(pos)}</span>
            </div>
        })}
        {step("5", t!("Over the mark: the new offset goes to the board (M218, M500) and to the configuration. Z too when the tip is at the focus (or touching); else Z is kept."), view! {
            <div class="row-actions">
                <label class="switch-label small">
                    <input type="checkbox" id="verify-laser-z" prop:checked=move || with_z.get() on:change=move |ev| with_z.set(event_target_checked(&ev)) />
                    {t!("Z too")}
                </label>
                <button class="btn btn-primary" prop:disabled=move || !ctx.idle() || !selected.get() title=move || ctx.blocked().or_else(|| (!selected.get()).then(tool_not_selected)) on:click=over_mark>{t!("It is over the mark")}</button>
                <button class="btn" prop:disabled=move || !ctx.idle() || !selected.get() title=move || ctx.blocked().or_else(|| (!selected.get()).then(tool_not_selected)) on:click=check>{t!("Check: away and back")}</button>
                <button class="btn" prop:disabled=move || !ctx.idle() || !homed() title=move || ctx.home_blocked() on:click=to_nozzle>{t!("Back to the nozzle (T0)")}</button>
            </div>
        })}
        {note_view(note)}
    };
    section(
        ctx,
        "laser-spindle",
        match studio.has_feature("with-probe") {
            true => t!("The laser or spindle of the printer is the tool T{tool}: selected, the G-code positions are those of its tip. Its offset from the probe is measured here on a mark the nozzle leaves, once the probe offset is right (Positioning, and the paper test): the probe offset counts in the measure.", tool = tool),
            false => t!("The laser or spindle of the printer is the tool T{tool}: selected, the G-code positions are those of its tip. Its offset from the nozzle tip is measured here on a mark the nozzle leaves.", tool = tool),
        },
        body,
        move || {
            fire_off();
            ctx.quietly(vec!["T0".into()]);
        },
    )
}

#[component]
fn HeatersSection(ctx: Ctx) -> impl IntoView {
    let studio = ctx.studio;
    let note = RwSignal::new(None);
    let hot_end = studio.has_feature("with-hot-end");
    let bed = studio.has_feature("with-hot-bed");
    let chamber = studio.has_feature("with-chamber");
    let extruders = extruders(studio);
    let thermistors = RwSignal::new(Vec::<verify::Thermistor>::new());
    let polling = RwSignal::new(false);
    poll_temperatures(ctx, polling);
    let read = move || {
        act(ctx, at("heaters", "1").doing(t!("Reading the thermistors"), t!("cold, each must read the room temperature")), note, move || async move {
            let lines = send(studio, "M802", SHORT_TIMEOUT_MS).await?;
            thermistors.set(parse_m802(&lines));
            let _ = send(studio, "M105", SHORT_TIMEOUT_MS).await;
            Ok(String::new())
        })
    };
    // The calibration assistant of the thermistors (its ⓘ)
    let assistant = RwSignal::new(false);
    let table = move || {
        let list = thermistors.get();
        (!list.is_empty()).then(|| {
            let rows = list
                .into_iter()
                .map(|t| {
                    let name = match t.heater {
                        'B' => t!("Bed"),
                        'C' => t!("Chamber"),
                        _ => t!("Hot-end"),
                    };
                    let (class, verdict) = match t.state() {
                        ThermistorState::Open => ("field-error", t!("open: unplugged or a broken wire")),
                        ThermistorState::Short => ("field-error", t!("short: the wires touch, or a wrong connector")),
                        ThermistorState::RoomOk if plausible_room_temp(t.celsius) => ("ok", t!("right at room temperature \u{2713}")),
                        ThermistorState::RoomOk => ("warn-text", t!("right resistance, wrong temperature: check beta and the pull-up")),
                        ThermistorState::Other => ("warn-text", t!("not room temperature: warm, or another thermistor type (check beta and the nominal resistance)")),
                    };
                    view! {
                        <tr>
                            <td>{name}</td>
                            <td class="mono">{format!("{:.0} \u{3a9}", t.resistance)}</td>
                            <td class="mono">{format!("{} \u{b0}C", trimmed(t.celsius, 2))}</td>
                            <td class="mono small" title=t.sample.map(|s| t!("ADC sample {sample} of 4095", sample = s))>{adc_text(&t).unwrap_or_else(|| "\u{2014}".into())}</td>
                            <td class="mono small">{format!("{:.0} \u{3a9} @25 \u{b0}C, \u{3b2} {:.0}, pull-up {:.0} \u{3a9}", t.r25, t.beta, t.pull_up)}</td>
                            <td class=class>{verdict}</td>
                        </tr>
                    }
                })
                .collect_view();
            view! {
                <table class="verify-table small">
                    <thead><tr><th>{t!("Heater")}</th><th>{t!("Resistance")}</th><th>{t!("Temperature")}</th><th>{t!("ADC pin")}</th><th>{t!("Model")}</th><th><span class="visually-hidden">{t!("Check")}</span></th></tr></thead>
                    <tbody>{rows}</tbody>
                </table>
            }
        })
    };
    let temps_text = move || {
        let t = temps(studio);
        let part = |name: String, h: Option<verify::HeaterTemp>| h.map(|h| t!("{name} {current} \u{b0}C / {target}", name = name, current = trimmed(h.current, 2), target = trimmed(h.target, 2)));
        // Every hot-end with more than one extruder (`T0:`...), else the one of `T:`
        let hot_ends: Vec<Option<String>> = match t.hot_ends.is_empty() {
            true => vec![part(t!("Hot-end"), t.hot_end)],
            false => t.hot_ends.iter().enumerate().map(|(n, h)| part(t!("Hot-end T{n}", n = n), Some(*h))).collect(),
        };
        hot_ends.into_iter().chain([part(t!("Bed"), t.bed), part(t!("Chamber"), t.chamber)]).flatten().collect::<Vec<_>>().join(" \u{b7} ")
    };
    let fan = studio.has_feature("with-fan-layer");
    // The layer fan during the autotune of a hot-end (%, 0: off): tuned with the fan of the prints
    // (PETG, bridges), the PID holds the temperature while it blows on the nozzle
    let autotune_fan = RwSignal::new(0.0f64);
    let he_target = RwSignal::new(200.0f64);
    let bed_target = RwSignal::new(60.0f64);
    let chamber_target = RwSignal::new(40.0f64);
    // The hot-end autotuned (`M303 E<n>`), with more than one extruder
    let hot_end_index = RwSignal::new(0usize);
    // `heater`: the hot-end of an extruder (0...), the bed (-1) or the chamber (-2), as M303 E
    let autotune = move |heater: i32| {
        let limits = limits(studio);
        let (target, max) = match heater {
            -2 => (chamber_target.get_untracked(), limits.chamber),
            -1 => (bed_target.get_untracked(), limits.bed),
            _ => (he_target.get_untracked(), limits.hot_end),
        };
        let target = target.clamp(30.0, max);
        let fan_percent = match fan && heater >= 0 {
            true => autotune_fan.get_untracked().clamp(0.0, 100.0),
            false => 0.0,
        };
        let fan_on = verify::fan_at(fan_percent) != verify::FAN_OFF;
        ctx.heated.set_value(true);
        polling.set(false);
        // The Cancel turns the heater off: a new target ends the autotune. The fan too
        let mut undo = vec![verify::heater_off(heater, extruders)];
        if fan_on {
            undo.push(verify::FAN_OFF.into());
        }
        let step = match heater {
            -2 => "4",
            -1 => "3",
            _ => "2",
        };
        act_undoing(ctx, at("heaters", step).doing(t!("PID autotune (several minutes)"), t!("the PID that holds the temperature")), note, undo, move || async move {
            // The fan blows from the start: the autotune measures the heater against it
            let mut commands = Vec::new();
            if fan_on {
                commands.push(verify::fan_at(fan_percent));
            }
            commands.push(verify::autotune(heater, target));
            let tuned = send_all(studio, &powered(studio, commands), LONG_MS).await;
            // Off however it ended
            if fan_on {
                let _ = send_all(studio, &[verify::FAN_OFF.into()], SHORT_TIMEOUT_MS).await;
            }
            let lines = tuned?;
            let [p, i, d] = parse_pid(&lines).ok_or_else(|| t!("The autotune failed: see the console."))?;
            send_all(studio, &["M500".into()], SHORT_TIMEOUT_MS).await?;
            // In the configuration too, so that the next firmware has it (Heaters and thermistors)
            let result = match pid_params(heater) {
                Some(names) => {
                    for (name, v) in names.iter().zip([p, i, d]) {
                        set_number(ctx, name, v);
                    }
                    t!("Kp {p} Ki {i} Kd {d}: applied (U1), saved (M500) and set in the configuration (Heaters and thermistors).", p = trimmed(p, 2), i = trimmed(i, 2), d = trimmed(d, 2))
                }
                None => t!("Kp {p} Ki {i} Kd {d}: applied (U1) and saved (M500).", p = trimmed(p, 2), i = trimmed(i, 2), d = trimmed(d, 2)),
            };
            Ok(match fan_on {
                true => format!("{result} {}", t!("Tuned with the layer fan at {fan}%.", fan = trimmed(fan_percent, 0))),
                false => result,
            })
        })
    };
    let fan_note = RwSignal::new(None);
    let body = view! {
        {step("1", t!("With the heaters cold, read the thermistors: each must read about the room temperature. M802 also gives the resistance it measures, to tell an open or shorted thermistor from a wrong model."), view! {
            <div class="row-actions">
                <button class="btn btn-primary" id="verify-thermistors" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| read()>{t!("Read the thermistors (M802)")}</button>
                <button
                    class="btn"
                    id="verify-thermistor-help"
                    title=t!("Adjust the pull-up resistances with a multimeter measurement")
                    aria-haspopup="dialog"
                    on:click=move |_| assistant.set(true)
                >
                    <span class="info-glyph" aria-hidden="true">"i"</span>
                    {t!("Adjust the resistances")}
                </button>
                <span class="small">{temps_text}</span>
            </div>
            {table}
            {move || assistant.get().then(|| thermistor_assistant(ctx, thermistors, assistant, read))}
        })}
        {hot_end.then(|| step("2", t!("Hot-end PID autotune: it heats and cools around the target a few times (several minutes) and sets the PID constants. Stay by the machine."), view! {
            <div class="row-actions">
                {temperature_input("verify-pid-hot-end", t!("Hot-end temperature (\u{b0}C)"), "30", move || limits(studio).hot_end, he_target, 200.0)}
                {(extruders > 1).then(|| view! {
                    <select id="verify-autotune-extruder" aria-label=t!("Extruder") on:change=move |ev| hot_end_index.set(event_target_value(&ev).parse().unwrap_or(0))>
                        {(0..extruders).map(|n| view! { <option value=n.to_string() prop:selected=move || hot_end_index.get() == n>{format!("T{n}")}</option> }).collect_view()}
                    </select>
                })}
                {fan.then(|| view! {
                    <label class="small" for="verify-pid-fan" title=t!("The layer fan blows during the autotune, at this speed: tuned with the fan of your prints (PETG, bridges), the PID holds the temperature while it blows on the nozzle. 0: off.")>{t!("Layer fan")}</label>
                    <input
                        class="verify-number"
                        type="number"
                        id="verify-pid-fan"
                        name="verify-pid-fan"
                        min="0"
                        max="100"
                        step="5"
                        prop:value=move || trimmed(autotune_fan.get(), 0)
                        on:change=move |ev| autotune_fan.set(event_target_value(&ev).parse::<f64>().map(|v| v.clamp(0.0, 100.0)).unwrap_or(0.0))
                    />
                    <span class="small">"%"</span>
                })}
                <button class="btn" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| autotune(hot_end_index.get_untracked() as i32)>{t!("Autotune the hot-end (M303)")}</button>
            </div>
            {fan.then(|| view! {
                <p class="small">{t!("With a layer fan speed above 0 the fan blows during the autotune and stops at its end (or at Cancel).")}</p>
            })}
        }))}
        {bed.then(|| step("3", t!("Bed PID autotune, the same at the bed temperature (slower: the bed is big)."), view! {
            <div class="row-actions">
                {temperature_input("verify-pid-bed", t!("Bed temperature (\u{b0}C)"), "30", move || limits(studio).bed, bed_target, 60.0)}
                <button class="btn" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| autotune(-1)>{t!("Autotune the bed (M303)")}</button>
            </div>
        }))}
        {chamber.then(|| step("4", t!("Chamber PID autotune, at the temperature of the enclosure for the material (ABS about 40 \u{b0}C). The air warms slowly: it can take an hour. Close the enclosure."), view! {
            <div class="row-actions">
                {temperature_input("verify-pid-chamber", t!("Chamber temperature (\u{b0}C)"), "30", move || limits(studio).chamber, chamber_target, 40.0)}
                <button class="btn" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| autotune(-2)>{t!("Autotune the chamber (M303 E-2)")}</button>
            </div>
        }))}
        {fan.then(|| step("5", t!("The layer fan must spin and stop."), view! {
            <div class="row-actions">
                <button class="btn" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| act(ctx, at("heaters", "5").doing(t!("Fan on"), t!("it must spin")), fan_note, move || async move {
                    send_all(studio, &powered(studio, vec![verify::FAN_HALF.into()]), SHORT_TIMEOUT_MS).await.map(|_| t!("Fan at half speed: does it spin?"))
                })>{t!("Fan 50% (M106)")}</button>
                <button class="btn" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| act(ctx, at("heaters", "5").doing(t!("Fan off"), t!("it must stop")), fan_note, move || async move {
                    send_all(studio, &[verify::FAN_OFF.into()], SHORT_TIMEOUT_MS).await.map(|_| t!("Fan off."))
                })>{t!("Off (M107)")}</button>
            </div>
            {note_view(fan_note)}
        }))}
        <div class="row-actions">
            <button class="btn" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| act(ctx, at("heaters", "").doing(t!("Heaters off"), t!("every heater off")), note, move || async move {
                send_all(studio, &heaters_off(studio), SHORT_TIMEOUT_MS).await.map(|_| t!("Heaters off."))
            })>{t!("All heaters off")}</button>
        </div>
        {note_view(note)}
    };
    // Done: the heaters and the fan off, no more polling
    let on_done = move || {
        polling.set(false);
        let mut commands = verify::heaters_off(hot_end, extruders, bed, chamber);
        if fan {
            commands.push(verify::FAN_OFF.into());
        }
        ctx.quietly(commands);
    };
    section(ctx, "heaters", t!("The thermistors read right, and the heaters hold their temperature (PID)."), body, on_done)
}

/// The voltage of the ADC pin of a thermistor and the reference of its ADC (`M802`, printhor 0.1.0
/// on): `3.141 V / 3.273 V (measured)`
fn adc_text(t: &verify::Thermistor) -> Option<String> {
    let (pin, reference) = (t.adc_mv?, t.reference_mv?);
    let (pin, reference) = (format!("{:.3}", pin / 1000.0), format!("{:.3}", reference / 1000.0));
    Some(match t.reference_measured {
        true => t!("{pin} V / {reference} V (measured)", pin = pin, reference = reference),
        false => t!("{pin} V / {reference} V (nominal)", pin = pin, reference = reference),
    })
}

/// The name of a heater of `M802` (`T`, `B`, `C`)
fn heater_name(heater: char) -> String {
    match heater {
        'B' => t!("Bed"),
        'C' => t!("Chamber"),
        _ => t!("Hot-end"),
    }
}

/// The calibration assistant of the thermistors (the ⓘ of Heaters): what the user measures with
/// a multimeter gives the pull-up resistance that makes printhor read it (see
/// `studio_core::thermistor`). The pull-up is a build setting: it is set in the configuration, for
/// the next build. Shown while `open`; `read` reads the thermistors again (`M802`)
fn thermistor_assistant(ctx: Ctx, thermistors: RwSignal<Vec<verify::Thermistor>>, open: RwSignal<bool>, read: impl Fn() + Copy + Send + Sync + 'static) -> impl IntoView {
    let studio = ctx.studio;
    // The heater (its `M802` letter), what was measured and its values as typed
    let heater = RwSignal::new(thermistors.with_untracked(|l| l.first().map_or('T', |t| t.heater)));
    let measurement = RwSignal::new(Measurement::Resistance);
    let value = RwSignal::new(String::new());
    let supply = RwSignal::new(String::new());
    let applied: Note = RwSignal::new(None);
    let close = move || open.set(false);
    let current = move || thermistors.with(|l| l.iter().find(|t| t.heater == heater.get()).or(l.first()).copied());
    // What the measurement says, once a value is typed
    let result = Memo::new(move |_| -> Option<(verify::Thermistor, Result<Calibration, Refusal>)> {
        let t = current()?;
        let v = parse_value(&value.get())?;
        let s = match measurement.get() {
            Measurement::AdcVoltage => parse_value(&supply.get()),
            _ => None,
        };
        Some((t, calibrate(&t, measurement.get(), v, s)))
    });
    // A new choice clears the note of what was set
    Effect::new(move |_| {
        heater.track();
        measurement.track();
        value.track();
        supply.track();
        applied.set(None);
    });

    let heaters = move || {
        let list = thermistors.get();
        (list.len() > 1).then(|| {
            view! {
                <label class="assistant-field">
                    <span>{t!("Heater")}</span>
                    <select id="thermistor-heater" on:change=move |ev| heater.set(event_target_value(&ev).chars().next().unwrap_or('T'))>
                        {list
                            .iter()
                            .map(|t| {
                                let h = t.heater;
                                view! { <option value=h.to_string() prop:selected=move || heater.get() == h>{heater_name(h)}</option> }
                            })
                            .collect_view()}
                    </select>
                </label>
            }
        })
    };
    let reading = move || {
        current().map(|t| {
            let adc = adc_text(&t).map(|a| t!("; at the ADC pin {adc}", adc = a)).unwrap_or_default();
            let text = t!(
                "{heater}: printhor reads {resistance} \u{3a9} ({celsius} \u{b0}C) with a {pull_up} \u{3a9} pull-up{adc}.",
                heater = heater_name(t.heater),
                resistance = format!("{:.0}", t.resistance),
                celsius = trimmed(t.celsius, 2),
                pull_up = format!("{:.0}", t.pull_up),
                adc = adc,
            );
            view! { <p class="small" id="thermistor-reading">{text}</p> }
        })
    };
    let choice = move |m: Measurement, id: &'static str, label: String| {
        view! {
            <label class="assistant-choice">
                <input type="radio" name="thermistor-measurement" id=id prop:checked=move || measurement.get() == m on:change=move |_| measurement.set(m) />
                <span>{label}</span>
            </label>
        }
    };
    let how_to = move || match measurement.get() {
        Measurement::Resistance => t!(
            "Read the thermistors with the heaters cold, then turn the board off, unplug the thermistor and measure across its two wires (the 200 k\u{3a9} range). Do it at once, holding the plug, not the bead: the warmth of the fingers changes it. The most precise: no voltage is involved."
        ),
        Measurement::AdcVoltage => t!(
            "The board on, the heaters cold and the thermistor plugged in: measure from a GND pin of the board to the signal pin of the thermistor connector. Then measure the 3.3 V (from GND to a 3.3 V pin) with the same multimeter and enter it too: its error cancels out. Without it, the reference of the board is used, much less precise (at room temperature, 10 mV are about 1.5 \u{b0}C)."
        ),
        Measurement::Supply => t!(
            "The board on: measure from a GND pin to a 3.3 V pin. The reading is ratiometric (the supply cancels out), so this only checks the reference the board measured (STM32G0, L4, F4: vref in M802) against the multimeter. To adjust the pull-up, measure the resistance or the voltage at the thermistor."
        ),
    };
    let value_label = move || match measurement.get() {
        Measurement::Resistance => t!("Resistance (\u{3a9}, or 105k)"),
        Measurement::AdcVoltage => t!("Voltage at the thermistor (V)"),
        Measurement::Supply => t!("3.3 V supply (V)"),
    };

    // Sets the pull-up of the result in the configuration: for its heater, or for every heater
    // with the same pull-up now (the same resistor on the board)
    let set = move |every: bool| {
        let Some((t, Ok(c))) = result.get_untracked() else { return };
        let heaters: Vec<char> = match every {
            true => thermistors.with_untracked(|l| l.iter().filter(|o| o.pull_up == t.pull_up).map(|o| o.heater).collect()),
            false => vec![t.heater],
        };
        let known = |name: &str| studio.with_resolved(|r| r.params().iter().any(|p| p.name == name)).unwrap_or(false);
        let params: Vec<&'static str> = heaters.into_iter().map(pull_up_param).filter(|p| known(p)).collect::<BTreeSet<_>>().into_iter().collect();
        if params.is_empty() {
            applied.set(Some((false, t!("The configuration has no pull-up parameter for this heater."))));
            return;
        }
        let value = gcode_number(c.pull_up);
        ctx.studio.update_spec_with_catalog(|s, catalog| {
            for p in &params {
                s.set_value(catalog, p, None, &value);
            }
        });
        ctx.changed.set(true);
        applied.set(Some((
            true,
            t!("{params} = {value} set in the configuration: build and flash it, then read the thermistors again.", params = params.join(", "), value = value),
        )));
    };
    let outcome = move || {
        let (t, r) = result.get()?;
        let c = match r {
            Err(refusal) => {
                let text = match refusal {
                    Refusal::NoReading => t!("There is no resistance to compare with: the thermistor reads open or shorted. Fix the wiring and read it again."),
                    Refusal::NoAdcReport => t!("This firmware does not report the voltages of its ADC: update it, or measure the resistance or the voltage at the thermistor."),
                    Refusal::Ratiometric => t!("This board does not measure the reference of its ADC: the supply cannot be compared, nor does it change the reading (it is ratiometric). Measure the resistance or the voltage at the thermistor."),
                    Refusal::Impossible => t!("That cannot be right: a voltage is above zero and below the supply, a resistance above zero."),
                };
                return Some(view! { <p class="field-error small" id="thermistor-result">{text}</p> }.into_any());
            }
            Ok(c) => c,
        };
        let accuracy = match c.uncertainty.is_finite() {
            true => format!("\u{b1} {:.1} \u{b0}C", c.uncertainty),
            false => t!("(no accuracy at all)"),
        };
        let (class, advice) = match c.advice() {
            Advice::Keep => ("ok", t!("Keep the pull-up: the difference is within the accuracy of the measurement, or the tolerance of the resistor (1 %).")),
            Advice::Change => ("warn-text", t!("Use a {pull_up} \u{3a9} pull-up: printhor will read what you measured.", pull_up = format!("{:.0}", c.pull_up))),
            Advice::Implausible => (
                "field-error",
                t!("Too far from the pull-up in use to be the resistor: check the measurement, and that the thermistor is the model configured (nominal resistance, beta)."),
            ),
        };
        let shared = thermistors.with_untracked(|l| l.iter().any(|o| o.heater != t.heater && o.pull_up == t.pull_up));
        let change = c.advice() == Advice::Change;
        let param = pull_up_param(t.heater);
        let value = gcode_number(c.pull_up);
        Some(
            view! {
                <div id="thermistor-result">
                    <dl class="facts thermistor-facts">
                        <dt>{t!("Thermistor")}</dt>
                        <dd class="mono">{format!("{:.0} \u{3a9} \u{b7} {} \u{b0}C {accuracy}", c.resistance, trimmed(c.celsius, 2))}</dd>
                        <dt>{t!("printhor reads")}</dt>
                        <dd class="mono">{format!("{} \u{b0}C", trimmed(c.celsius_now, 2))}</dd>
                        <dt>{t!("Pull-up")}</dt>
                        <dd class="mono">{format!("{:.0} \u{3a9} ({:+.1} %)", c.pull_up, c.change() * 100.0)}</dd>
                        <dt>{t!("At 200 \u{b0}C")}</dt>
                        <dd>{t!("what reads 200 \u{b0}C now is {real} \u{b0}C", real = format!("{:.1}", c.real_at_200))}</dd>
                    </dl>
                    <p class=format!("{class} small") id="thermistor-advice">{advice}</p>
                    {change.then(|| view! {
                        <div class="row-actions">
                            <button class="btn btn-primary" id="thermistor-set" on:click=move |_| set(false)>{t!("Set in the configuration ({param} = {value})", param = param, value = value.clone())}</button>
                            {shared.then(|| view! {
                                <button class="btn" id="thermistor-set-all" on:click=move |_| set(true)>{t!("For every heater with a {pull_up} \u{3a9} pull-up", pull_up = format!("{:.0}", t.pull_up))}</button>
                            })}
                        </div>
                    })}
                </div>
            }
            .into_any(),
        )
    };

    view! {
        <Modal
            name="thermistor"
            title=t!("Adjust the thermistor resistances")
            class="modal panel thermistor-assistant"
            backdrop="modal-backdrop modal-backdrop-top"
            on_close=move |_| close()
        >
            <p class="muted small">
                {t!("printhor reads each thermistor through a divider: a pull-up resistor from the 3.3 V of the ADC to its pin, the thermistor from the pin to ground. The pull-up must be the one on the board: a wrong one shifts every temperature, more when hot. Measure one of these with a multimeter and the assistant works out the pull-up.")}
            </p>
            {move || match thermistors.with(|l| l.is_empty()) {
                true => view! {
                    <div class="row-actions">
                        <span class="small">{t!("Read the thermistors first, with the heaters cold.")}</span>
                        <button class="btn btn-primary" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| read()>{t!("Read the thermistors (M802)")}</button>
                    </div>
                }
                .into_any(),
                false => view! { {heaters} {reading} }.into_any(),
            }}
            <fieldset class="assistant-choices">
                <legend class="small">{t!("What did you measure?")}</legend>
                {choice(Measurement::Resistance, "thermistor-by-resistance", t!("The resistance of the thermistor, unplugged (the most precise)"))}
                {choice(Measurement::AdcVoltage, "thermistor-by-voltage", t!("The voltage at the thermistor, plugged in"))}
                {choice(Measurement::Supply, "thermistor-by-supply", t!("The 3.3 V supply of the board"))}
            </fieldset>
            <p class="small assistant-how-to">{how_to}</p>
            <div class="assistant-inputs">
                <label class="assistant-field">
                    <span>{value_label}</span>
                    <input class="verify-number" id="thermistor-value" type="text" inputmode="decimal" autocomplete="off" prop:value=move || value.get() on:input=move |ev| value.set(event_target_value(&ev)) />
                </label>
                {move || (measurement.get() == Measurement::AdcVoltage).then(|| view! {
                    <label class="assistant-field">
                        <span>{t!("3.3 V supply, same multimeter (V, optional)")}</span>
                        <input class="verify-number" id="thermistor-supply" type="text" inputmode="decimal" autocomplete="off" prop:value=move || supply.get() on:input=move |ev| supply.set(event_target_value(&ev)) />
                    </label>
                })}
            </div>
            {outcome}
            {note_view(applied)}
            <p class="muted small">
                {t!("Only the pull-up is adjusted: it is the part of the circuit that belongs to the board. If the temperature is still wrong when hot, the thermistor model is (nominal resistance, beta: Parameters > Heaters).")}
            </p>
            <div class="row-actions modal-actions">
                <button class="btn" on:click=move |_| close()>{t!("Close")}</button>
            </div>
        </Modal>
    }
}

/// The parameters of the speed, the acceleration and the jerk of each axis (set at runtime by
/// [Dynamics::CODES])
const DYNAMICS: [&str; 3] = ["DEFAULT_MAX_SPEED_PS", "DEFAULT_MAX_ACCEL_PS", "DEFAULT_MAX_JERK_PS"];
/// The axes of the table of the speed test: X, Y and Z (those the build has) are tried, E is
/// computed (see [extruder_dynamics])
const DYN_AXES: [char; 4] = ['X', 'Y', 'Z', 'E'];

/// The dynamics of an axis in the configuration
fn config_dynamics(studio: Studio, axis: char) -> Option<Dynamics> {
    let axis = axis.to_ascii_lowercase().to_string();
    let value = |i: usize| axis_value(studio, DYNAMICS[i], &axis);
    Some(Dynamics::new(value(0)?, value(1)?, value(2)?))
}

/// The steps per second the board keeps up with, all its motors together: its `MAX_STEP_RATE`, at
/// most one step per tick of the step clock (`0`: no cap, the clock alone)
fn step_rate(studio: Studio) -> Option<f64> {
    let clock = scalar(studio, "STEP_PLANNER_CLOCK_FREQUENCY").filter(|c| *c > 0.0);
    match (scalar(studio, "MAX_STEP_RATE").filter(|r| *r > 0.0), clock) {
        (Some(rate), Some(clock)) => Some(rate.min(clock)),
        (rate, clock) => rate.or(clock),
    }
}

/// Reads the limits of the board (`M503`): the dynamics of X, Y, Z and E (what M203, M201 and
/// M800 set since its firmware was built; the others are kept) and its retraction
async fn read_limits(studio: Studio, board: RwSignal<[Option<Dynamics>; 4]>, extrusion: RwSignal<Extrusion>) -> Result<(), String> {
    let report = read_report(studio).await?;
    board.try_update(|b| {
        for (i, axis) in DYN_AXES.iter().enumerate() {
            if let Some(d) = Dynamics::of_report(&report, *axis) {
                b[i] = Some(d);
            }
        }
    });
    extrusion.try_update(|e| *e = e.with_report(&report));
    Ok(())
}

fn profile_label(p: SpeedProfile) -> String {
    match p {
        SpeedProfile::Config => t!("The limits of the configuration"),
        SpeedProfile::Board => t!("The limits of the board"),
        SpeedProfile::Low => t!("Low speed: quality"),
        SpeedProfile::Medium => t!("Medium speed: everyday printing"),
        SpeedProfile::High => t!("High speed: fast drafts"),
        SpeedProfile::Custom => t!("Custom"),
    }
}

fn profile_hint(p: SpeedProfile) -> String {
    match p {
        SpeedProfile::Config => t!("Your configuration (Parameters): the maximum speed, acceleration and jerk the next build boots with."),
        SpeedProfile::Board => t!("What the board runs at now (M203, M201, M800)."),
        SpeedProfile::Low => t!("Fine details and overhangs, at low acceleration."),
        SpeedProfile::Medium => t!("The usual speed and acceleration of a well built printer."),
        SpeedProfile::High => t!("The frame and the motors near their limits."),
        SpeedProfile::Custom => t!("Your values: edit any of them."),
    }
}

/// The speed (0), the acceleration (1) or the jerk (2), with its unit
fn dynamics_label(i: usize) -> (String, &'static str) {
    match i {
        0 => (t!("Speed"), "mm/s"),
        1 => (t!("Acceleration"), "mm/s\u{b2}"),
        _ => (t!("Jerk"), "mm/s\u{b3}"),
    }
}

/// A run of the speed test: the table, its speeds by a factor (0.5, 1), or X and Y at the travel
/// speed (the park after G28 and G29)
#[derive(Clone, Copy, Debug, PartialEq)]
enum SpeedRun {
    Table(f64),
    Travel(f64),
}

#[component]
fn SpeedSection(ctx: Ctx) -> impl IntoView {
    let studio = ctx.studio;
    let note = RwSignal::new(None);
    let answer = RwSignal::new(None::<u8>);
    // The last run: the table (its speeds by a factor) or the travel speed
    let last_run = RwSignal::new(None::<SpeedRun>);
    let has_e = studio.has_feature("with-e-axis");
    // The rows tried: X, Y and Z
    let rows = if studio.has_feature("with-z-axis") { 3 } else { 2 };
    // The limits of the configuration, and those of the board: the configuration's until it
    // reports its own (M503)
    let config = Memo::new(move |_| DYN_AXES.map(|axis| config_dynamics(studio, axis)));
    let board = RwSignal::new(config.get_untracked());
    let board_read = RwSignal::new(false);
    // The axes compared: the ones tried, and E
    let compared = move || (0..rows).chain(has_e.then_some(3)).collect::<Vec<usize>>();
    let filament = scalar(studio, "DEFAULT_FILAMENT_DIAMETER_MM").filter(|d| *d > 0.0);
    // The pressure advance and the steps of E of the build until the board reports its own (`M900`,
    // `M92`): the motor of E leads the filament (see `extruder_dynamics`)
    let pressure_advance = match studio.has_feature("with-pressure-advance") {
        true => scalar(studio, "DEFAULT_PRESSURE_ADVANCE_K").filter(|k| k.is_finite() && *k >= 0.0).unwrap_or(0.5),
        false => 0.0,
    };
    let steps_per_mm = axis_value(studio, "DEFAULT_UNITS_PER_WU", "e").zip(axis_value(studio, "DEFAULT_MICRO_STEPS_PER_AXIS", "e")).map_or(0.0, |(u, m)| u * m);
    let extrusion = RwSignal::new(Extrusion {
        filament: filament.unwrap_or(Extrusion::default().filament),
        pressure_advance,
        steps_per_mm,
        ..Extrusion::default()
    });
    let rate = step_rate(studio);
    let nozzle = RwSignal::new(Extrusion::default().nozzle);
    let profile = RwSignal::new(SpeedProfile::Config);
    // What the test tries: the limits of the configuration at first
    let fallback = |i: usize| match i {
        2 => Dynamics::new(10.0, 200.0, 2500.0),
        _ => Dynamics::new(100.0, 1000.0, 10_000.0),
    };
    let table: [RwSignal<Dynamics>; 3] = std::array::from_fn(|i| RwSignal::new(config.get_untracked()[i].unwrap_or(fallback(i))));
    // X and Y edited together (the usual), unless the board has different limits for them
    let linked = RwSignal::new(table[0].get_untracked() == table[1].get_untracked());
    let keep_speeds = RwSignal::new(false);
    // The extruder: computed from X and Y, never edited
    let e_limits = Memo::new(move |_| extruder_dynamics(table[0].get().max(table[1].get()), &Extrusion { nozzle: nozzle.get(), ..extrusion.get() }, rate));
    let cap = move |i: usize| board.with(|b| b[i].map(|d| d.speed));
    let cap_untracked = move |i: usize| board.with_untracked(|b| b[i].map(|d| d.speed));
    // The target speed of the profile is above the maximum of the board: the speed is capped
    let capped_preset = move |i: usize| profile.get().preset(DYN_AXES[i]).zip(cap(i)).is_some_and(|(p, max)| p.speed > max);

    // The table with the values of a profile: the presets, with their speeds capped by the maxima
    // of the board
    let show_profile = move |p: SpeedProfile| {
        profile.set(p);
        let limits = board.get_untracked();
        for i in 0..rows {
            let values = match p {
                SpeedProfile::Config => config.get_untracked()[i],
                SpeedProfile::Board => limits[i],
                SpeedProfile::Custom => Some(table[i].get_untracked()),
                _ => p.preset(DYN_AXES[i]),
            };
            if let Some(v) = values {
                table[i].set(v.capped(limits[i].map(|d| d.speed)));
            }
        }
        // A target speed is the same for X and Y (each one capped by its own maximum); the board
        // may have different limits for them
        match p {
            SpeedProfile::Config | SpeedProfile::Board => linked.set(table[0].get_untracked() == table[1].get_untracked()),
            SpeedProfile::Custom => {}
            _ => linked.set(true),
        }
    };
    // The limits of the board as soon as it is connected: the maxima of the speeds
    let read = StoredValue::new(false);
    Effect::new(move |_| {
        if !studio.console.is_open() {
            read.set_value(false);
        } else if !read.get_value() && !ctx.stopped.get_untracked() {
            read.set_value(true);
            spawn_local(async move {
                if read_limits(studio, board, extrusion).await.is_ok() && ctx.alive() {
                    board_read.set(true);
                    show_profile(profile.get_untracked());
                }
            });
        }
    });
    // A value typed in the table: the speeds never above the maximum of the board; X and Y
    // together when linked. Any edit makes the profile custom
    let edit = move |row: usize, col: usize, text: String| {
        let Some(value) = text.trim().parse::<f64>().ok().filter(|v| v.is_finite() && *v > 0.0) else {
            note.set(Some((false, t!("The value must be above 0."))));
            // The input shows the value again
            table[row].update(|_| {});
            return;
        };
        note.set(None);
        let edited = match linked.get_untracked() && row < 2 {
            true => vec![0, 1],
            false => vec![row],
        };
        for i in edited {
            let wanted = table[i].get_untracked().with(col, value);
            let capped = wanted.capped(cap_untracked(i));
            if capped.speed < wanted.speed {
                note.set(Some((false, t!("{axis}: {speed} mm/s is above the maximum speed of the board, {max} mm/s: capped.", axis = DYN_AXES[i], speed = trimmed(value, 2), max = trimmed(capped.speed, 2)))));
            }
            table[i].set(capped);
        }
        profile.set(SpeedProfile::Custom);
    };
    let link = move |on: bool| {
        linked.set(on);
        let x = table[0].get_untracked().capped(cap_untracked(1));
        if on && x != table[1].get_untracked() {
            table[1].set(x);
            profile.set(SpeedProfile::Custom);
        }
    };
    // Homed (a real homing: it may be the first one, and the test starts from it), then over the
    // center (where the test starts and ends): the homing parks the head at the start of the X/Y
    // travel
    let homed_here = RwSignal::new(false);
    Effect::new(move |_| {
        if !ctx.homed.get() {
            homed_here.set(false);
        }
    });
    let home = move |_| {
        act(ctx, at("speed", "1").doing(t!("Homing"), t!("the test starts from a homing")), note, move || async move {
            let layout = layout(studio).ok_or_else(|| t!("No geometry"))?;
            send_all(studio, &powered(studio, speed_test_home(&layout)), LONG_MS).await?;
            ctx.rehome.set(false);
            ctx.homed.set(true);
            ctx.middle.set(false);
            homed_here.set(true);
            Ok(t!("Homed and over the center."))
        })
    };
    // The test runs from the homing of step 1 (over the mark)
    let run_blocked = move || {
        ctx.move_blocked()
            .or_else(|| (!homed_here.get()).then(|| t!("Home here first (step 1): the test starts from a homing, over the center (the mark).")))
    };
    let run = move |run: SpeedRun| {
        answer.set(None);
        last_run.set(Some(run));
        act(ctx, at("speed", "2").doing(t!("Speed test"), t!("back on the mark: no steps lost")), note, move || async move {
            let layout = layout(studio).ok_or_else(|| t!("No geometry"))?;
            // The limits of the board now: the maxima of the speeds, and what it gets back after
            // the test
            read_limits(studio, board, extrusion).await?;
            board_read.set(true);
            show_profile(profile.get_untracked());
            let tried: Vec<(char, Dynamics)> = (0..rows).map(|i| (DYN_AXES[i], table[i].get_untracked())).collect();
            if tried.iter().any(|(_, d)| !d.is_valid()) {
                return Err(t!("The value must be above 0."));
            }
            let limits = board.get_untracked();
            let now: Option<Vec<(char, Dynamics)>> = (0..rows).map(|i| limits[i].map(|d| (DYN_AXES[i], d))).collect();
            let restore: Vec<String> = now.map(|now| vec![dynamics_command(1, &now), dynamics_command(2, &now)]).unwrap_or_default();
            // The acceleration and the jerk tried (the speeds are the feed rates of the moves)
            send_all(studio, &[dynamics_command(1, &tried), dynamics_command(2, &tried)], SHORT_TIMEOUT_MS).await?;
            let half = (layout.world_size[0].min(layout.world_size[1]) / 4.0).max(10.0);
            let moves = match run {
                SpeedRun::Table(factor) => {
                    let z = tried.get(2).zip(speed_test_z_stroke(&layout)).map(|((_, z), stroke)| (z.speed * factor, stroke));
                    speed_test_moves(&layout, half, [tried[0].1.speed * factor, tried[1].1.speed * factor], z)
                }
                // As the park: X and Y alone, at the travel speed (never above their maxima)
                SpeedRun::Travel(v) => {
                    let xy = [0, 1].map(|i| Dynamics::new(v, 1.0, 1.0).capped(cap_untracked(i)).speed);
                    speed_test_moves(&layout, half, xy, None)
                }
            };
            let result = send_all(studio, &powered(studio, moves), LONG_MS).await;
            // The limits of the board back, whatever happened (not after a STOP: nothing runs then)
            if !restore.is_empty() && !ctx.stopped.get_untracked() {
                let _ = send_all(studio, &restore, SHORT_TIMEOUT_MS).await;
            }
            result?;
            Ok(t!("Back at the center: is the nozzle exactly over the mark you made?"))
        })
    };
    // Lower the acceleration (1) or the jerk (2) of every axis tried, to run the test again
    let reduce = move |col: usize, factor: f64| {
        for row in table.iter().take(rows) {
            row.update(|d| *d = d.with(col, (d.get(col) * factor).round().max(1.0)));
        }
        profile.set(SpeedProfile::Custom);
        answer.set(None);
        note.set(Some((true, t!("Lowered in the table: run the test again."))));
    };
    // The values tried, as the limits of the machine: on the board (saved) and in the
    // configuration. The acceleration and the jerk of X, Y, Z; E all of its own; the speeds of X,
    // Y, Z when asked (they are never above the maxima: they can only lower them)
    let keep = move |_| {
        let with_speeds = keep_speeds.get_untracked();
        act(ctx, at("speed", "3").doing(t!("Keeping the limits"), t!("the ones tried, on the board and in the configuration")), note, move || async move {
            let mut axes: Vec<(char, Dynamics)> = (0..rows).map(|i| (DYN_AXES[i], table[i].get_untracked().capped(cap_untracked(i)))).collect();
            if has_e {
                axes.push(('E', e_limits.get_untracked()));
            }
            if axes.iter().any(|(_, d)| !d.is_valid()) {
                return Err(t!("The value must be above 0."));
            }
            let speeds: Vec<(char, Dynamics)> = axes.iter().filter(|(axis, _)| with_speeds || *axis == 'E').copied().collect();
            let mut commands = vec![dynamics_command(1, &axes), dynamics_command(2, &axes)];
            if !speeds.is_empty() {
                commands.push(dynamics_command(0, &speeds));
            }
            send_all(studio, &[commands.clone(), vec!["M500".to_string()]].concat(), SHORT_TIMEOUT_MS).await?;
            for (axis, d) in &axes {
                let name = axis.to_ascii_lowercase().to_string();
                set_axis(ctx, DYNAMICS[1], &name, d.accel);
                set_axis(ctx, DYNAMICS[2], &name, d.jerk);
                if speeds.iter().any(|(s, _)| s == axis) {
                    set_axis(ctx, DYNAMICS[0], &name, d.speed);
                }
            }
            // What the board has now
            board.update(|b| {
                for (axis, d) in &axes {
                    if let Some(i) = DYN_AXES.iter().position(|a| a == axis) {
                        let kept_speed = speeds.iter().any(|(s, _)| s == axis);
                        let speed = b[i].filter(|_| !kept_speed).map_or(d.speed, |old| old.speed);
                        b[i] = Some(Dynamics { speed, ..*d });
                    }
                }
            });
            Ok(t!("{commands}: applied, saved (M500) and set in the configuration.", commands = commands.join(", ")))
        })
    };
    // The speed of X and Y tried, as the default travel speed: a build setting (no runtime command)
    let set_travel = move |_| {
        let v = table[0].get_untracked().speed.min(table[1].get_untracked().speed);
        set_number(ctx, "DEFAULT_TRAVEL_SPEED_PS", v);
        note.set(Some((true, t!("Travel speed {v} mm/s set in the configuration: build and flash to use it.", v = gcode_number(v)))));
    };
    let has_travel = studio.with_resolved(|r| r.params().iter().any(|p| p.name == "DEFAULT_TRAVEL_SPEED_PS")).unwrap_or(false);
    let travel = move || has_travel.then(|| scalar(studio, "DEFAULT_TRAVEL_SPEED_PS")).flatten().filter(|v| *v > 0.0);
    // The travel speed lowered after it lost steps: a build setting
    let lower_travel = move |_| {
        if let Some(v) = travel() {
            let lower = (v * 0.75).round().max(1.0);
            set_number(ctx, "DEFAULT_TRAVEL_SPEED_PS", lower);
            answer.set(None);
            note.set(Some((true, t!("Travel speed {v} mm/s set in the configuration: build and flash to use it.", v = gcode_number(lower)))));
        }
    };
    // The limits of the configuration on the board, where they differ (an older build, or an
    // EEPROM that keeps older ones)
    let mismatch = Memo::new(move |_| {
        if !board_read.get() {
            return Vec::new();
        }
        let (b, c) = (board.get(), config.get());
        let idx = compared();
        let axes: Vec<char> = idx.iter().map(|i| DYN_AXES[*i]).collect();
        let pick = |all: &[Option<Dynamics>; 4]| idx.iter().map(|i| all[*i]).collect::<Vec<_>>();
        limits_mismatch(&axes, &pick(&b), &pick(&c))
    });
    let apply_config = move |_| {
        act(ctx, at("speed", "").doing(t!("Applying the limits of the configuration"), t!("the board's differ")), note, move || async move {
            let limits = config.get_untracked();
            let axes: Vec<(char, Dynamics)> = compared().into_iter().filter_map(|i| limits[i].map(|d| (DYN_AXES[i], d))).collect();
            if axes.is_empty() || axes.iter().any(|(_, d)| !d.is_valid()) {
                return Err(t!("The value must be above 0."));
            }
            let commands: Vec<String> = (0..3).map(|i| dynamics_command(i, &axes)).collect();
            send_all(studio, &[commands.clone(), vec!["M500".to_string()]].concat(), SHORT_TIMEOUT_MS).await?;
            read_limits(studio, board, extrusion).await?;
            show_profile(profile.get_untracked());
            Ok(t!("{commands}: applied and saved (M500).", commands = commands.join(", ")))
        })
    };
    let mismatch_view = move || {
        let m = mismatch.get();
        (!m.is_empty()).then(|| {
            let list = m
                .iter()
                .map(|x| {
                    let (label, unit) = dynamics_label(x.i);
                    format!("{} {}: {} \u{2192} {} {}", x.axis, label, trimmed(x.board, 2), trimmed(x.config, 2), unit)
                })
                .collect::<Vec<_>>()
                .join("; ");
            view! {
                <p class="small warn-text">{t!("The board does not run the limits of the configuration (board \u{2192} configuration): {list}. It was built with others, or its EEPROM keeps older ones (saved with M500, restored at every boot).", list = list)}</p>
                <div class="row-actions">
                    <button class="btn btn-small btn-primary" id="verify-dyn-apply-config" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=apply_config>{t!("Put the limits of the configuration on the board (M203, M201, M800, M500)")}</button>
                </div>
            }
        })
    };
    let cell = move |row: usize, col: usize| {
        let axis = DYN_AXES[row];
        let (label, unit) = dynamics_label(col);
        view! {
            <td>
                <input
                    class="verify-number"
                    type="number"
                    min="0"
                    step="any"
                    id=format!("verify-dyn-{}-{}", axis.to_ascii_lowercase(), ["speed", "accel", "jerk"][col])
                    aria-label=format!("{axis} {label} ({unit})")
                    prop:value=move || trimmed(table[row].get().get(col), 2)
                    on:change=move |ev| edit(row, col, event_target_value(&ev))
                />
                {(col == 0).then(|| view! {
                    <span
                        class="small verify-dyn-cap"
                        class:warn-text=move || capped_preset(row)
                        title=t!("The maximum speed of the board (M203): the test never goes above it")
                    >
                        {move || cap(row).map(|max| format!("\u{2264} {}", trimmed(max, 2)))}
                    </span>
                })}
            </td>
        }
    };
    let table_view = view! {
        <div class="verify-axis">
            <label class="small verify-dyn-label" for="verify-speed-profile">{t!("Target speed")}</label>
            <select id="verify-speed-profile" on:change=move |ev| {
                if let Some(p) = SpeedProfile::from_id(&event_target_value(&ev)) {
                    note.set(None);
                    show_profile(p);
                }
            }>
                {SpeedProfile::ALL
                    .into_iter()
                    .map(|p| view! { <option value=p.id() prop:selected=move || profile.get() == p>{profile_label(p)}</option> })
                    .collect_view()}
            </select>
            <span class="small muted">{move || profile_hint(profile.get())}</span>
        </div>
        {mismatch_view}
        <div class="verify-dyn-wrap">
            <table class="verify-table verify-dyn-table">
                <thead>
                    <tr>
                        <th scope="col">{t!("Axis")}</th>
                        {(0..3)
                            .map(|col| {
                                let (label, unit) = dynamics_label(col);
                                view! { <th>{label}" "<span class="small muted">{unit}</span></th> }
                            })
                            .collect_view()}
                    </tr>
                </thead>
                <tbody>
                    {(0..rows)
                        .map(|row| view! {
                            <tr>
                                <th scope="row">{DYN_AXES[row].to_string()}</th>
                                {cell(row, 0)}
                                {cell(row, 1)}
                                {cell(row, 2)}
                            </tr>
                        })
                        .collect_view()}
                    {has_e.then(|| view! {
                        <tr class="verify-dyn-auto" title=t!("Computed by the studio from X and Y: see below")>
                            <th scope="row">"E"<span class="verify-dyn-badge">{t!("auto")}</span></th>
                            {(0..3)
                                .map(|col| view! {
                                    <td>
                                        <span class="verify-dyn-value" id=format!("verify-dyn-e-{}", ["speed", "accel", "jerk"][col])>
                                            {move || trimmed(e_limits.get().get(col), 2)}
                                        </span>
                                    </td>
                                })
                                .collect_view()}
                        </tr>
                    })}
                </tbody>
            </table>
        </div>
        <label class="verify-check small">
            <input type="checkbox" id="verify-dyn-linked" prop:checked=move || linked.get() on:change=move |ev| link(event_target_checked(&ev)) />
            {t!("X and Y together (editing one sets both)")}
        </label>
        {has_e.then(|| view! {
            <div class="verify-dyn-e small">
                <label>
                    {t!("Nozzle")}" "
                    <select id="verify-dyn-nozzle" on:change=move |ev| {
                        if let Ok(n) = event_target_value(&ev).parse::<f64>() {
                            nozzle.set(n);
                        }
                    }>
                        {NOZZLES
                            .into_iter()
                            .map(|n| view! { <option value=n.to_string() prop:selected=move || nozzle.get() == n>{format!("{} mm", trimmed(n, 2))}</option> })
                            .collect_view()}
                    </select>
                </label>
                <span class="muted">
                    {move || {
                        let e = Extrusion { nozzle: nozzle.get(), ..extrusion.get() };
                        let base = t!(
                            "E follows X and Y: never slower than the largest line of the nozzle ({ratio} mm of {filament} mm filament per mm), nor than the retraction ({length} mm at {speed} mm/s).",
                            ratio = format!("{:.2}", e.max_ratio()),
                            filament = trimmed(e.filament, 2),
                            length = trimmed(e.retract_length, 2),
                            speed = trimmed(e.retract_speed, 2)
                        );
                        // The pressure advance: what its motor needs, and what its steps keep up with
                        let lead = e.lead_speed(table[0].get().max(table[1].get()));
                        if lead <= 0.0 {
                            return base;
                        }
                        let advance = t!(
                            "With the pressure advance (K{k}) the motor of E leads the filament by K times its speed: it runs at the speed plus K times the acceleration (up to {lead} mm/s here), and accelerates K times the jerk faster.",
                            k = trimmed(e.pressure_advance, 2),
                            lead = format!("{lead:.0}")
                        );
                        match e.top_speed(rate).filter(|top| lead > *top) {
                            Some(top) => format!(
                                "{base} {advance} {}",
                                t!(
                                    "Its steps keep up with {top} mm/s ({steps} steps/mm, {rate} steps/s): the speed stays there, and the firmware lowers the acceleration of the moves that need more.",
                                    top = format!("{top:.0}"),
                                    steps = trimmed(e.steps_per_mm, 2),
                                    rate = format!("{:.0}", rate.unwrap_or_default())
                                )
                            ),
                            None => format!("{base} {advance}"),
                        }
                    }}
                </span>
            </div>
        })}
        <p class="small muted">{t!("The speeds never go above the maximum of the board; the acceleration and the jerk can take any value. Only for the test: the board gets its limits back after it, unless you keep them.")}</p>
    };
    let body = view! {
        {step("1", t!("Home (the nozzle then goes over the center), then put a small mark (a piece of tape) on the bed right under it. It may be the first homing: each axis must head towards its end-stop. One that heads away has its motor inverted (Directions): press STOP."), view! {
            <div class="row-actions">
                <button class="btn btn-primary" id="verify-speed-home" prop:disabled=move || !ctx.idle() title=move || home_tip(ctx, true) on:click=home>{home_label(true)}</button>
                {move || homed_here.get().then(|| view! { <span class="ok small">{t!("Homed \u{2713}")}</span> })}
            </div>
        })}
        {step("2", match rows {
            3 => t!("Pick the target speed and run the test: three squares and their diagonals around the center, then Z up and down, at half and then at full speed. Watch and listen."),
            _ => t!("Pick the target speed and run the test: three squares and their diagonals around the center, at half and then at full speed. Watch and listen."),
        }, view! {
            {table_view}
            <div class="row-actions">
                <button class="btn" id="verify-speed-50" prop:disabled=move || run_blocked().is_some() title=run_blocked on:click=move |_| run(SpeedRun::Table(0.5))>{t!("Run at 50%")}</button>
                <button class="btn btn-primary" id="verify-speed-100" prop:disabled=move || run_blocked().is_some() title=run_blocked on:click=move |_| run(SpeedRun::Table(1.0))>{t!("Run at 100%")}</button>
            </div>
            {move || travel().map(|v| view! {
                <p class="small">{t!("The travel speed, {v} mm/s, is the speed of every move without F: the park after G28 and G29 among them, with the maximum acceleration and jerk. The slicers give an F to their travels: this may be the fastest move of the machine. Test it too.", v = trimmed(v, 2))}</p>
                <div class="row-actions">
                    <button class="btn" id="verify-speed-travel" prop:disabled=move || run_blocked().is_some() title=run_blocked on:click=move |_| run(SpeedRun::Travel(v))>{t!("Run at the travel speed ({v} mm/s)", v = trimmed(v, 2))}</button>
                </div>
            })}
        })}
        {step("3", t!("How did it go?"), view! {
            <div class="row-actions">
                {answer_button(None, answer, 0, t!("Smooth, back on the mark"))}
                {answer_button(None, answer, 1, t!("Back off the mark (lost steps)"))}
                {answer_button(None, answer, 2, t!("Shaking, knocks at the corners"))}
            </div>
            {move || match answer.get() {
                Some(0) => view! {
                    <p class="ok small">{t!("The motion is fine \u{2713}")}</p>
                    <div class="row-actions">
                        <button class="btn btn-small btn-primary" id="verify-speed-keep" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=keep>{t!("Keep these limits")}</button>
                        <label class="verify-check small">
                            <input type="checkbox" id="verify-speed-keep-speeds" prop:checked=move || keep_speeds.get() on:change=move |ev| keep_speeds.set(event_target_checked(&ev)) />
                            {t!("The speeds too, as the maximum (M203)")}
                        </label>
                        {has_travel.then(|| view! {
                            <button class="btn btn-small" on:click=set_travel>{t!("Set as the travel speed")}</button>
                        })}
                    </div>
                    <p class="small muted">{t!("Keeps the acceleration and the jerk tried, and the limits of E, on the board (M201, M800, M203 E, then M500) and in the configuration.")}</p>
                }.into_any(),
                Some(1) => view! {
                    <p class="small">{t!("Lost steps: the acceleration is too high for the motors (or their current too low), or the speed: the faster a motor turns, the less torque it has.")}</p>
                    <div class="row-actions">
                        <button class="btn btn-small btn-primary" on:click=move |_| reduce(1, 0.75)>{t!("Acceleration \u{2212}25%")}</button>
                        {move || match last_run.get() {
                            Some(SpeedRun::Travel(_)) => view! {
                                <button class="btn btn-small" on:click=lower_travel>{t!("Travel speed \u{2212}25% (configuration)")}</button>
                            }.into_any(),
                            _ => view! {
                                <button class="btn btn-small" on:click=move |_| reduce(0, 0.75)>{t!("Speed \u{2212}25%")}</button>
                            }.into_any(),
                        }}
                    </div>
                }.into_any(),
                Some(2) => view! {
                    <p class="small">{t!("Vibrations: the jerk of the S-curve is too high for the frame.")}</p>
                    <button class="btn btn-small btn-primary" on:click=move |_| reduce(2, 0.7)>{t!("Jerk \u{2212}30%")}</button>
                }.into_any(),
                _ => view! { <span></span> }.into_any(),
            }}
        })}
        {note_view(note)}
    };
    section(ctx, "speed", t!("The machine moves smoothly at its top speed and acceleration, without losing steps."), body, || {})
}

/// What the MCU bench ran against and what it found
#[derive(Clone)]
struct McuResult {
    timing: mcu::Timing,
    axes: Vec<mcu::Axis>,
    report: mcu::Report,
    metrics: Option<mcu::Metrics>,
    benches: Vec<mcu::Bench>,
}

/// The axes as the board runs them (`M503`: `M92`, `M203`, `M201`, `M800`), else as configured
fn mcu_axes(studio: Studio, report: &studio_core::console::Report) -> Vec<mcu::Axis> {
    let rows = if studio.has_feature("with-z-axis") { 3 } else { 2 };
    DYN_AXES[..rows]
        .iter()
        .filter_map(|&name| {
            let lower = name.to_ascii_lowercase().to_string();
            let steps = report.get("M92").and_then(|w| w.get(&name).copied()).or_else(|| {
                Some(axis_value(studio, "DEFAULT_UNITS_PER_WU", &lower)? * axis_value(studio, "DEFAULT_MICRO_STEPS_PER_AXIS", &lower)?)
            })?;
            let d = Dynamics::of_report(report, name).or_else(|| config_dynamics(studio, name))?;
            Some(mcu::Axis { name, steps_per_mm: steps, speed: d.speed, accel: d.accel, jerk: d.jerk })
        })
        .collect()
}

/// The timing of the build as configured (the board reports its own with `M800`/`M801`)
fn config_timing(studio: Studio) -> Option<mcu::Timing> {
    let t = mcu::Timing {
        clock: scalar(studio, "STEP_PLANNER_CLOCK_FREQUENCY")?,
        sampling: scalar(studio, "MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY")?,
        queue: scalar(studio, "SEGMENT_QUEUE_SIZE"),
        windows: scalar(studio, "U_SEGMENT_QUEUE_SIZE"),
    };
    t.is_valid().then_some(t)
}

fn level_mark(level: mcu::Level) -> (&'static str, &'static str) {
    match level {
        mcu::Level::Ok => ("\u{2713}", "ok"),
        mcu::Level::Warn => ("!", "warn-text"),
        mcu::Level::Bad => ("\u{2717}", "error-text"),
    }
}

/// The MCU bench (advanced view, with `motion-metrics` or `mcu-bench`): the usual moves without
/// extruding at the limits of the board, then what the MCU measured on itself (`M800`, `M801`)
/// against them and the timing of the build
#[component]
fn McuSection(ctx: Ctx) -> impl IntoView {
    let studio = ctx.studio;
    let note = RwSignal::new(None);
    let pos: Position = RwSignal::new([None; 4]);
    let result = RwSignal::new(None::<McuResult>);
    let home = move |_| home_all(ctx, at("mcu", "1"), note, pos, false, false, || ());
    let run = move |_| {
        result.set(None);
        act_undoing(ctx, at("mcu", "2").doing(t!("MCU bench"), t!("what the MCU can do at these limits")), note, Vec::new(), move || async move {
            let (with_metrics, with_bench) = (studio.has_feature("motion-metrics"), studio.has_feature("mcu-bench"));
            let layout = layout(studio).ok_or_else(|| t!("No geometry"))?;
            let report = read_report(studio).await?;
            let axes = mcu_axes(studio, &report);
            let speed = |name: char| axes.iter().find(|a| a.name == name).map(|a| a.speed);
            let (Some(x), Some(y)) = (speed('X'), speed('Y')) else {
                return Err(t!("The board reported no top speed for X and Y (M203)."));
            };
            let z = speed('Z').zip(mcu::bench_z_stroke(&layout));
            // Arcs only when the board says it has them (M115 reports its capabilities: its build
            // may not be the configuration; older ones only do with marlin-compat), else the curve
            // as lines
            let arcs = mcu::capability(&send(studio, "M115", SHORT_TIMEOUT_MS).await?, "ARCS").unwrap_or(false);
            let moves = mcu::bench_moves(&layout, mcu::bench_half(&layout), [x, y], z, arcs);
            // The metrics of these moves only
            if with_metrics {
                send_all(studio, &[verify::METRICS_RESET.into()], SHORT_TIMEOUT_MS).await?;
            }
            send_all(studio, &powered(studio, moves), LONG_MS).await?;
            let metrics = match with_metrics {
                true => mcu::parse_m800(&send(studio, "M800", SHORT_TIMEOUT_MS).await?),
                false => None,
            };
            // With the machine still: they hold the board while they run. A board whose build left
            // too little stack for them skips them (they would overflow it): the rest is kept
            let (benches, skipped) = match with_bench {
                true => {
                    let lines = send(studio, "M801", LONG_MS).await?;
                    (mcu::parse_m801(&lines), mcu::m801_skipped(&lines))
                }
                false => (Vec::new(), None),
            };
            let timing = metrics
                .as_ref()
                .and_then(mcu::Metrics::timing)
                .or_else(|| mcu::bench_timing(&benches))
                .or_else(|| config_timing(studio))
                .ok_or_else(|| t!("The timing of the build is unknown."))?;
            let report = mcu::analyze(&timing, &axes, studio.has_feature("with-motion-core-xy-kinematics"), metrics.as_ref(), &benches);
            result.set(Some(McuResult { timing, axes, report, metrics, benches }));
            Ok(skipped.map(|why| t!("The board skipped its micro-benchmarks (M801): {why}. Its build leaves too little stack for them.", why = why)).unwrap_or_default())
        })
    };
    let report = move || {
        result.get().map(|r| {
            let (mark, class) = level_mark(r.report.level);
            let t = r.timing;
            let queues = [
                t.queue.map(|q| t!("Move queue {n}", n = q)),
                t.windows.map(|w| t!("{n} step windows ahead ({ms} ms)", n = w, ms = trimmed(w * t.window_us() / 1000.0, 2))),
            ]
            .into_iter()
            .flatten()
            .collect::<Vec<_>>()
            .join(" \u{b7} ");
            let advice: Vec<(mcu::Level, String, String)> =
                r.report.rows.iter().filter(|row| row.level != mcu::Level::Ok).map(|row| (row.level, row.what.clone(), row.advice.clone())).collect();
            view! {
                <p class=format!("verify-mcu-verdict {class}") id="verify-mcu-verdict"><strong>{mark}" "</strong>{r.report.verdict()}</p>
                <p class="small">
                    {t!("Measured at the limits of the board and the timing of the build: step clock {clock} Hz (a tick every {tick} µs), sampling {sampling} Hz (a window every {window} ms).", clock = trimmed(t.clock, 2), tick = trimmed(t.tick_us(), 2), sampling = trimmed(t.sampling, 2), window = trimmed(t.window_us() / 1000.0, 2))}
                    {(!queues.is_empty()).then(|| format!(" {queues}."))}
                </p>
                <div class="verify-dyn-wrap">
                    <table class="verify-table verify-mcu-axes">
                        <thead>
                            <tr>
                                <th>{t!("Axis")}</th>
                                <th>{t!("Steps/mm")}</th>
                                <th>{t!("Speed")}" (mm/s)"</th>
                                <th>{t!("Acceleration")}" (mm/s\u{b2})"</th>
                                <th>{t!("Jerk")}" (mm/s\u{b3})"</th>
                            </tr>
                        </thead>
                        <tbody>
                            {r.axes.iter().map(|a| view! {
                                <tr>
                                    <th>{a.name.to_string()}</th>
                                    <td>{trimmed(a.steps_per_mm, 2)}</td>
                                    <td>{trimmed(a.speed, 2)}</td>
                                    <td>{trimmed(a.accel, 2)}</td>
                                    <td>{trimmed(a.jerk, 2)}</td>
                                </tr>
                            }).collect_view()}
                        </tbody>
                    </table>
                </div>
                <div class="verify-dyn-wrap">
                    <table class="verify-table verify-mcu-report" id="verify-mcu-report">
                        <tbody>
                            {r.report.rows.iter().map(|row| {
                                let (mark, class) = level_mark(row.level);
                                view! {
                                    <tr>
                                        <td class=class>{mark}</td>
                                        <th>{row.what.clone()}</th>
                                        <td class="mono">{row.measured.clone()}</td>
                                        <td class="small">{row.against.clone()}</td>
                                    </tr>
                                }
                            }).collect_view()}
                        </tbody>
                    </table>
                </div>
                {(!advice.is_empty()).then(|| view! {
                    <ul class="verify-rules small">
                        {advice.into_iter().map(|(level, what, text)| {
                            let (mark, class) = level_mark(level);
                            view! { <li><span class=class>{mark}</span>" "<strong>{what}</strong>": "{text}</li> }
                        }).collect_view()}
                    </ul>
                })}
                <details class="small">
                    <summary>{t!("What the board reported")}</summary>
                    <pre class="mono">
                        {r.metrics.as_ref().map(|m| m.0.iter().map(|(k, v)| format!("M800 {k} = {v}\n")).collect::<String>())}
                        {r.benches.iter().map(|b| format!("M801 {}: {} {}\n", b.name, b.value, b.unit)).collect::<String>()}
                    </pre>
                </details>
            }
        })
    };
    let body = view! {
        {step("1", t!("Home every axis: the bench moves the head over the bed (without extruding)."), view! {
            <div class="row-actions">
                <button class="btn" id="verify-mcu-home" prop:disabled=move || !ctx.idle() title=move || home_tip(ctx, false) on:click=home>{home_label(false)}</button>
                <span class="small mono">{move || position_text(pos)}</span>
            </div>
        })}
        {step("2", t!("Run the bench at the limits of the board (M203, M201, M800: the configuration, or what the speed test kept): squares and diagonals at the top speeds (the step rate), a curve of short segments (the planner) and Z strokes, then the micro-benchmarks (M801) with the machine still. A minute or less."), view! {
            <div class="row-actions">
                <button class="btn btn-primary" id="verify-mcu-run" prop:disabled=move || !ctx.can_move() || !ctx.homed.get() title=move || ctx.home_blocked() on:click=run>{t!("Run the MCU bench")}</button>
            </div>
            {report}
        })}
        {note_view(note)}
    };
    section(ctx, "mcu", t!("What the microcontroller can do at the speed, acceleration and jerk selected, and the timing of the build: the step rate, the step interrupt, the windows and the planner, measured on the board."), body, || {})
}

#[component]
fn FinishSection(ctx: Ctx) -> impl IntoView {
    let studio = ctx.studio;
    let note = RwSignal::new(None);
    // The parameters as they are now: the configuration (every value, see
    // BuildSpec::to_json_with_all_values), its runtime settings script, and what the board has
    let spec_json = move || {
        let catalog = studio.catalog.get_untracked();
        studio.spec.with_untracked(|s| s.as_ref().map(|s| s.export_json(catalog.as_deref())).unwrap_or_default())
    };
    let settings = move || studio.with_resolved(|r| studio_core::settings::settings_gcode(r, studio_core::settings::SettingsScope::All)).unwrap_or_default();
    let stem = move || studio.spec.with_untracked(|s| s.as_ref().map(BuildSpec::file_stem).unwrap_or_default());
    // The settings of the board (`M503`): the ones found at runtime (the PID) are only there
    let board_settings = move |download: bool| {
        act(ctx, at("finish", "").doing(t!("Reading the settings of the board"), t!("to copy or download them")), note, move || async move {
            let lines = send(studio, "M503", SHORT_TIMEOUT_MS).await?;
            let text = lines.iter().filter(|l| !l.trim().eq_ignore_ascii_case("ok")).cloned().collect::<Vec<_>>().join("\n") + "\n";
            if download {
                glue::download_text(&format!("{}.board.gcode", stem()), &text);
            } else {
                glue::copy(&text).await?;
            }
            Ok(if download { t!("Downloaded.") } else { t!("Copied to the clipboard") })
        })
    };
    let body = view! {
        <div class="row-actions">
            <button class="btn btn-primary" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| act(ctx, at("finish", "").doing(t!("Saving"), t!("the settings found here kept after a reboot")), note, move || async move {
                save(studio).await
            })>{t!("Save on the board (M500)")}</button>
            <button class="btn" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| act(ctx, at("finish", "").doing(t!("Releasing the motors"), t!("done: the motors off")), note, move || async move {
                ctx.forget_position();
                let mut commands = heaters_off(studio);
                commands.push(verify::MOTORS_OFF.into());
                send_all(studio, &commands, SHORT_TIMEOUT_MS).await.map(|_| t!("Heaters off, motors released."))
            })>{t!("Finish: heaters off, motors released")}</button>
        </div>
        <p class="small muted">{t!("Keep the parameters as they are now:")}</p>
        <div class="verify-export">
            <span class="small">{t!("Configuration (.printhor.json, every parameter)")}</span>
            <button class="btn btn-small" id="verify-copy-config" on:click=move |_| studio.copy_and_notify(spec_json())>{t!("Copy")}</button>
            <button class="btn btn-small" id="verify-download-config" on:click=move |_| glue::download_text(&format!("{}.printhor.json", stem()), &spec_json())>{t!("Download")}</button>
            <span class="small">{t!("Runtime settings of the configuration (settings.gcode)")}</span>
            <button class="btn btn-small" on:click=move |_| studio.copy_and_notify(settings())>{t!("Copy")}</button>
            <button class="btn btn-small" on:click=move |_| glue::download_text(&format!("{}.settings.gcode", stem()), &settings())>{t!("Download")}</button>
            <span class="small">{t!("Settings of the board now (M503, with the PID found)")}</span>
            <button class="btn btn-small" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| board_settings(false)>{t!("Copy")}</button>
            <button class="btn btn-small" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| board_settings(true)>{t!("Download")}</button>
        </div>
        {move || ctx.changed.get().then(|| view! {
            <p class="warn-text small">
                {t!("The calibration changed the configuration: build and flash it again for the changes that need a new firmware.")}
                " "
                <RouteLink route=Route::section(Step::Review, "build")>{t!("Review & build")}</RouteLink>
            </p>
        })}
        {note_view(note)}
    };
    section(ctx, "finish", t!("The settings found at runtime are saved on the board (M500); the build settings are in the configuration."), body, || {})
}
