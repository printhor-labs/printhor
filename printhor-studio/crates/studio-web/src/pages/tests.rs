//! Step 9: calibration tests. Short calibration prints (about five minutes each, a few millimeters tall)
//! generated for the machine of the configuration (`studio_core::print_tests`): parametrized here,
//! streamed to the board over the console (or saved as a `.gcode` file), and what the best
//! result says applied at once (`M900`, `M207`... then `M500`), to the configuration (the next
//! build) or to the slicer.
//!
//! First the test profile: the features of the firmware the tests take into account (pressure
//! advance, volumetric extrusion, firmware retraction, input shaping), with what the configuration
//! and the board have of each. Each test prints its calibration (a row of results) or its
//! validation (a single result at the current setting: the board's, the configuration's or the
//! test settings'). Before a print the board's settings (`M503`) are read and checked: a test the
//! firmware of the board cannot print as the profile says is not printed.
//!
//! The print goes on while other pages are shown (its state is the console's); STOP (or Esc) is
//! the emergency stop, Cancel stops it before its next line and turns the heaters off. The test
//! printing shows a spinner in its title and in the index; each test can be marked done (kept
//! with the settings of the tests of the machine).
//!
//! The ringing test is measured, not picked: the ripples counted on its walls give the shapers of X
//! and Y (`M593`), applied on the board or, when its firmware has no input shaping yet, set in the
//! configuration with the feature (the measurement is kept with the settings of the tests).
//!
//! With a laser (`with-laser-or-spindle`), the laser focus test (`studio_core::laser_tests`): a row
//! of cuts at Z offsets from the surface of the material, at the origin or at the center of the
//! bed; the best one corrects the height of the tool (`M218 Z` of the laser of an FDM printer,
//! `M851 Z` or `M206 Z` of a laser engraver). The laser power test: a row of squares, each at a
//! power. On a 3D printer with a laser, the laser cut test on a print (`studio_core::print_cut`):
//! rectangles printed a few layers high, a circle and two diameters cut on each at a power, to find
//! the power that cuts only the layers wanted.
//!
//! Beside the title of each test, its eyes draw what it makes in the 3D schematic: one eye its
//! single result (the validation), two its row of results (toggles).

use leptos::prelude::*;
use leptos::task::spawn_local;
use std::future::Future;
use studio_core::console::Report;
use studio_core::laser_tests::{self, LASER_FOCUS_ID, LASER_POWER_ID, LaserMachine, LaserOffsets, LaserPlan, LaserPowerSetup, LaserSetup, LaserZone};
use studio_core::print_cut::{self, CutSetup, PRINT_CUT_ID};
use studio_core::print_tests::{
    self, BoardCheck, Common, ConfigChange, Current, Feature, Machine, Material, MeshStart, Outcome, Part, Plan, Profile, Restore,
    RingingMeasure, Source, TestKind, TestSetup, Variable,
};
use studio_core::settings::gcode_number;
use studio_core::verify::Limits;

use crate::app::{Studio, use_studio};
use crate::console::{self, PrintJob, SHORT_TIMEOUT_MS, send_all};
use crate::glue;
use crate::machine::SafetyBar;
use crate::pages::{tip, IndexEntry, PageHead, SectionIndex};
use crate::route::Step;
use crate::schematic::TestPreview;
use crate::storage::{self, PrintTests, machine_key};
use crate::ui::{Note, note_view};

/// The state of the page, shared by the sections
#[derive(Clone, Copy)]
struct Ctx {
    studio: Studio,
    /// The settings of the tests (kept in the browser, by machine)
    saved: RwSignal<PrintTests>,
    machine: StoredValue<String>,
    /// The settings of the board (`M503`), read before a print: what a test restores, and what
    /// its outcome is computed from
    report: RwSignal<Option<Report>>,
    /// A result is being applied, or a print prepared
    busy: RwSignal<bool>,
    /// The test whose print is being prepared (its board's settings read), by its id: then it
    /// streams (see [Ctx::running])
    preparing: RwSignal<Option<&'static str>>,
    /// The configuration changed: build and flash again
    changed: RwSignal<bool>,
}

impl Ctx {
    fn common(&self) -> Common {
        self.saved.with(|s| s.common.clone().unwrap_or_default())
    }

    fn update_common(&self, f: impl FnOnce(&mut Common)) {
        self.saved.update(|s| {
            let mut common = s.common.clone().unwrap_or_default();
            f(&mut common);
            s.common = Some(common);
        });
        self.store();
    }

    /// The settings of a test: changed by the user, else its defaults for the common settings
    fn setup(&self, kind: TestKind) -> TestSetup {
        self.saved.with(|s| s.setups.get(kind.id()).cloned().unwrap_or_else(|| kind.default_setup(&s.common.clone().unwrap_or_default())))
    }

    fn update_setup(&self, kind: TestKind, f: impl FnOnce(&mut TestSetup, &Common)) {
        let (mut setup, common) = (self.setup(kind), self.common());
        f(&mut setup, &common);
        self.saved.update(|s| {
            s.setups.insert(kind.id().to_string(), setup);
        });
        self.store();
    }

    fn reset_setup(&self, kind: TestKind) {
        self.saved.update(|s| {
            s.setups.remove(kind.id());
        });
        self.store();
    }

    fn store(&self) {
        self.saved.with_untracked(|s| storage::store_print_tests(&self.machine.get_value(), s));
    }

    fn printing(&self) -> bool {
        self.studio.console.printing.with(Option::is_some)
    }

    fn idle(&self) -> bool {
        self.blocked().is_none()
    }

    /// Why a print, or anything sent to the board, cannot start now, if it cannot (the tooltip of
    /// the controls that wait)
    fn blocked(&self) -> Option<String> {
        let console = self.studio.console;
        console
            .printing_reason()
            .or_else(|| self.busy.get().then(|| t!("Wait: the board's settings are being read, or a result applied.")))
            .or_else(|| console.closed_reason())
            .or_else(|| console.halted_reason())
            // A task of the console: the head bar (park, home, Z), the settings applied
            .or_else(|| console.busy_reason())
    }

    /// The test is being printed (or prepared): it goes on while other pages are shown
    fn running(&self, kind: TestKind) -> bool {
        self.running_id(kind.id())
    }

    /// The test of that id ([TestKind::id], [LASER_FOCUS_ID]) is being printed (or prepared)
    fn running_id(&self, id: &str) -> bool {
        self.preparing.get() == Some(id) || self.printing_id(id)
    }

    /// The test of that id is being printed
    fn printing_id(&self, id: &str) -> bool {
        self.studio.console.printing.with(|p| p.as_ref().is_some_and(|p| p.tag == id))
    }

    fn is_done(&self, kind: TestKind) -> bool {
        self.is_done_id(kind.id())
    }

    fn is_done_id(&self, id: &str) -> bool {
        self.saved.with(|s| s.done.contains(id))
    }

    /// Marks a test done (or not, by its id), kept in the browser
    fn set_done_id(&self, id: &str, on: bool) {
        self.saved.update(|s| {
            match on {
                true => s.done.insert(id.to_string()),
                false => s.done.remove(id),
            };
        });
        self.store();
    }

    fn machine(&self) -> Option<Machine> {
        self.studio.with_resolved(Machine::of)
    }

    /// The settings a test restores: the board's (when read), else the build defaults
    fn restore(&self) -> Restore {
        let defaults = self.config();
        self.report.with(|r| match r {
            Some(report) => defaults.with_report(report),
            None => defaults,
        })
    }

    /// The configuration's settings: the build defaults
    fn config(&self) -> Restore {
        self.studio.with_resolved(Restore::of).unwrap_or_default()
    }

    /// The board's own settings, when read
    fn board(&self) -> Option<Restore> {
        self.report.with(|r| r.as_ref().map(Restore::board))
    }

    fn update_profile(&self, f: impl FnOnce(&mut Profile)) {
        self.update_common(|c| f(&mut c.profile));
    }

    /// The settings of the laser focus test: changed by the user, else its defaults
    fn laser_setup(&self) -> LaserSetup {
        self.saved.with(|s| s.laser.clone().unwrap_or_default())
    }

    fn update_laser(&self, f: impl FnOnce(&mut LaserSetup)) {
        let mut setup = self.laser_setup();
        f(&mut setup);
        self.saved.update(|s| s.laser = Some(setup));
        self.store();
    }

    fn reset_laser(&self) {
        self.saved.update(|s| s.laser = None);
        self.store();
    }

    /// The settings of the laser power test: changed by the user, else its defaults
    fn laser_power_setup(&self) -> LaserPowerSetup {
        self.saved.with(|s| s.laser_power.clone().unwrap_or_default())
    }

    fn update_laser_power(&self, f: impl FnOnce(&mut LaserPowerSetup)) {
        let mut setup = self.laser_power_setup();
        f(&mut setup);
        self.saved.update(|s| s.laser_power = Some(setup));
        self.store();
    }

    fn reset_laser_power(&self) {
        self.saved.update(|s| s.laser_power = None);
        self.store();
    }

    /// The settings of the laser cut test on a print: changed by the user, else its defaults
    fn cut_setup(&self) -> CutSetup {
        self.saved.with(|s| s.print_cut.clone().unwrap_or_default())
    }

    fn update_cut(&self, f: impl FnOnce(&mut CutSetup)) {
        let mut setup = self.cut_setup();
        f(&mut setup);
        self.saved.update(|s| s.print_cut = Some(setup));
        self.store();
    }

    fn reset_cut(&self) {
        self.saved.update(|s| s.print_cut = None);
        self.store();
    }

    /// What was measured on the ringing test, on its fastest wall unless another was chosen
    fn ringing(&self) -> RingingMeasure {
        let measure = self.saved.with(|s| s.ringing.unwrap_or_default());
        match measure.speed > 0.0 {
            true => measure,
            false => RingingMeasure { speed: self.setup(TestKind::Ringing).series.values().into_iter().fold(0.0, f64::max), ..measure },
        }
    }

    fn update_ringing(&self, f: impl FnOnce(&mut RingingMeasure)) {
        let mut measure = self.ringing();
        f(&mut measure);
        self.saved.update(|s| s.ringing = Some(measure));
        self.store();
    }

    /// The laser of the configuration, `None` without one
    fn laser_machine(&self) -> Option<LaserMachine> {
        self.studio.with_resolved(LaserMachine::of).flatten()
    }

    /// The offsets of the configuration (the build defaults)
    fn laser_config(&self) -> LaserOffsets {
        self.studio.with_resolved(LaserOffsets::of).unwrap_or_default()
    }

    /// The offsets the laser test takes: the board's (when read) over the build defaults
    fn laser_offsets(&self) -> LaserOffsets {
        let defaults = self.laser_config();
        self.report.with(|r| match r {
            Some(report) => defaults.with_report(report),
            None => defaults,
        })
    }
}

/// The name of a print on the console
fn print_name(kind: TestKind, validation: bool) -> String {
    match validation {
        false => kind.label(),
        true => t!("{test}: validation", test = kind.label()),
    }
}

/// Reads the board's settings (`M503`)
async fn read_board(ctx: Ctx) -> Result<Report, String> {
    let report = console::read_report(ctx.studio).await?;
    ctx.report.try_set(Some(report.clone()));
    Ok(report)
}

/// What a print needs, taken when it is asked for: the page may be left meanwhile
struct Job {
    kind: TestKind,
    machine: Machine,
    common: Common,
    setup: TestSetup,
    config: Restore,
    /// `None`: the calibration; else the validation, its value from there
    validation: Option<Source>,
}

/// The lines of a print and those its Cancel sends, or why it cannot be printed
type Streamed = Result<(Vec<String>, Vec<String>), String>;

/// What the console and the note of a print say: its name, and when it ends or is cancelled
struct PrintTexts {
    name: String,
    done: String,
    cancelled: String,
}

/// Prints a test (`id`, its tag on the console) after reading the board's settings: `prepare`
/// reads and checks them and generates the print for the board, or says why it cannot be printed
/// (in `note`, as how it went). `then` runs when it starts
fn run_print<F, Fut>(ctx: Ctx, id: &'static str, texts: PrintTexts, note: Note, then: impl FnOnce() + 'static, prepare: F)
where
    F: FnOnce() -> Fut + 'static,
    Fut: Future<Output = Streamed> + 'static,
{
    if !untrack(|| ctx.idle()) {
        return;
    }
    ctx.busy.set(true);
    ctx.preparing.set(Some(id));
    note.set(None);
    then();
    spawn_local(async move {
        let prepared = prepare().await;
        ctx.busy.try_set(false);
        ctx.preparing.try_set(None);
        let (commands, cancel) = match prepared {
            Ok(lines) => lines,
            Err(e) => {
                note.try_set(Some((false, e)));
                return;
            }
        };
        let result = console::stream(ctx.studio, texts.name, id, commands, cancel).await;
        note.try_set(Some(match result {
            Ok(()) => (true, texts.done),
            Err(e) if e == "cancelled" => (false, texts.cancelled),
            Err(e) => (false, e),
        }));
    });
}

/// Prints a test (its calibration, or its validation) after reading the board's settings, unless
/// the firmware of the board lacks what the test needs or the profile takes. `then` runs when it
/// starts
fn print_test(ctx: Ctx, kind: TestKind, validation: Option<Source>, note: Note, then: impl FnOnce() + 'static) {
    let job = untrack(|| {
        Some(Job { kind, machine: ctx.machine()?, common: ctx.common(), setup: ctx.setup(kind), config: ctx.config(), validation })
    });
    let Some(job) = job else { return };
    let dry_run = job.setup.dry_run && kind.can_dry_run();
    let texts = PrintTexts {
        name: print_name(kind, validation.is_some()),
        done: match (dry_run, validation) {
            (true, _) => t!("Dry run done: if the nozzle touched the bed anywhere, raise the Z offset before printing."),
            (false, None) if kind == TestKind::Ringing => t!("Printed. Let it cool down, then count and measure the ripples of its walls below."),
            (false, None) => t!("Printed. Let it cool down, look at the results and pick the best one below."),
            (false, Some(_)) => t!("Printed. Let it cool down and look at the result: if it is not right, print the calibration."),
        },
        cancelled: t!("Cancelled: the heaters are off and the settings restored."),
    };
    run_print(ctx, kind.id(), texts, note, then, move || async move { prepare(ctx, &job).await.map(|p| (p.commands(), p.cancel_commands())) });
}

/// Reads the board's settings and generates the print for its firmware: what the test restores is
/// what the board has, the features of the configuration the board lacks are not sent
async fn prepare(ctx: Ctx, job: &Job) -> Result<Plan, String> {
    let report = read_board(ctx).await?;
    let board = Restore::board(&report);
    let check = print_tests::check_board(&job.machine, &job.common, job.kind, job.validation.is_some(), &board);
    if !check.errors.is_empty() {
        return Err(check.errors.join(" "));
    }
    let restore = job.config.clone().with_report(&report);
    let (m, common) = print_tests::on_board(&job.machine, &job.common, &board);
    match job.validation {
        None => print_tests::plan(&m, &common, &job.setup, &restore),
        Some(source) => {
            let current = print_tests::current(&m, &common, &job.setup, source, &job.config, Some(&board))?;
            print_tests::validation_plan(&m, &common, &job.setup, &current, &restore)
        }
    }
}

/// Clears a failure of a print when the test profile changes: it may not hold any more (a feature
/// the board lacks, left out since)
fn clear_on_profile_change(ctx: Ctx, note: Note) {
    Effect::new(move |previous: Option<Profile>| {
        let profile = ctx.common().profile;
        if previous.is_some_and(|p| p != profile) && note.get_untracked().is_some_and(|(ok, _)| !ok) {
            note.set(None);
        }
        profile
    });
}

/// The board check of a print, when the board's settings were read: errors, then warnings
fn check_view(check: BoardCheck) -> impl IntoView {
    let errors = check.errors.into_iter().map(|e| view! { <p class="field-error small">{e}</p> });
    let warnings = check.warnings.into_iter().map(|w| view! { <p class="small muted">{w}</p> });
    errors.chain(warnings).collect_view()
}

/// How long a print takes, its height and its filament
fn summary_view(plan: &Result<Plan, String>) -> AnyView {
    match plan {
        // A dry run: only moves
        Ok(p) if p.heat_s <= 0.0 && p.filament_mm <= 0.0 => view! {
            <p class="small">{t!("About {print} min of moves, nothing heated nor extruded.", print = minutes(p.print_s))}</p>
        }
        .into_any(),
        Ok(p) => view! {
            <p class="small">
                {t!(
                    "About {print} min of printing, plus about {heat} min of heating; {height} mm tall, {filament} m of filament.",
                    print = minutes(p.print_s),
                    heat = minutes(p.heat_s),
                    height = gcode_number((p.height * 10.0).round() / 10.0),
                    filament = gcode_number((p.filament_mm / 100.0).round() / 10.0)
                )}
            </p>
        }
        .into_any(),
        Err(e) => view! { <p class="field-error small">{e.clone()}</p> }.into_any(),
    }
}

/// Minutes, rounded (at least 1)
fn minutes(s: f64) -> String {
    format!("{}", (s / 60.0).round().max(1.0))
}

/// Why a print cannot be generated, if it cannot (the tooltip of its buttons)
fn plan_error<T: Send + Sync + 'static>(plan: Memo<Result<T, String>>) -> Option<String> {
    plan.with(|p| p.as_ref().err().cloned())
}

/// The dry run of a test that has one ([TestKind::can_dry_run]): its calibration and its
/// validation only move, nothing heated nor extruded, to check that the nozzle clears the bed
fn dry_run_check(ctx: Ctx, kind: TestKind, printing: impl Fn() -> bool + Copy + Send + Sync + 'static) -> Option<impl IntoView> {
    kind.can_dry_run().then(|| {
        view! {
            <div class="tests-dry-run">
                <label class="tests-check" title=move || printing().then(this_test_printing)>
                    <input
                        type="checkbox"
                        id=format!("tests-{}-dry-run", kind.id())
                        prop:checked=move || ctx.setup(kind).dry_run
                        prop:disabled=printing
                        on:change=move |ev| {
                            let on = event_target_checked(&ev);
                            ctx.update_setup(kind, |s, _| s.dry_run = on);
                        }
                    />
                    {t!("Dry run: only the moves, no heating nor extrusion")}
                </label>
                <div class="small muted">
                    {t!("The calibration and the validation pass over the bed at the heights of their results, homed and leveled as the print: to check that the nozzle does not touch the bed.")}
                </div>
            </div>
        }
    })
}

/// Why the settings of a test cannot change now: it prints
fn this_test_printing() -> String {
    t!("This test is printing: wait until it ends, or cancel it.")
}

/// The panel of a test (`id`): its head ([test_head]: `title`, the eyes `single` and `row`), done
/// or not, and its body
#[component]
fn TestPanel(
    ctx: Ctx,
    id: &'static str,
    #[prop(into)] title: Signal<String>,
    #[prop(into)] single: Signal<Option<Result<(), String>>>,
    #[prop(into)] row: Signal<Option<Result<(), String>>>,
    children: Children,
) -> impl IntoView {
    view! {
        <section class="panel verify-section" class:verify-section-done=move || ctx.is_done_id(id) id=format!("section-{id}") data-spy>
            {test_head(ctx, id, title, single, row)}
            <div class="panel-body">{children()}</div>
        </section>
    }
}

/// The button that prints a test (`id`: its element id): `unavailable` says why its print cannot
/// be generated, if it cannot (its tooltip, else what the page waits for)
fn print_button(
    ctx: Ctx,
    id: String,
    label: String,
    unavailable: impl Fn() -> Option<String> + Copy + Send + Sync + 'static,
    print: impl Fn() + 'static,
) -> impl IntoView {
    view! {
        <button
            class="btn btn-primary"
            id=id
            prop:disabled=move || !ctx.idle() || unavailable().is_some()
            title=move || unavailable().or_else(|| ctx.blocked())
            on:click=move |_| print()
        >
            {label}
        </button>
    }
}

/// Downloads the G-code of a print (`plan`): not while it cannot be generated
fn download_button<T: Send + Sync + 'static>(plan: Memo<Result<T, String>>, download: impl Fn() + 'static) -> impl IntoView {
    view! {
        <button class="btn" prop:disabled=move || plan.with(Result::is_err) title=move || plan_error(plan) on:click=move |_| download()>
            {t!("Download the G-code")}
        </button>
    }
}

/// Cancels the print of the test while it prints (`printing`)
fn cancel_button(studio: Studio, printing: impl Fn() -> bool + Send + Sync + 'static) -> impl IntoView {
    move || printing().then(|| view! { <button class="btn" on:click=move |_| console::cancel_print(studio)>{t!("Cancel")}</button> })
}

/// The actions of the calibration of a test (`id`): print it ([print_button], `label`), download
/// its G-code, its settings back to the defaults (`reset`, not while it prints: `printing`) and
/// the Cancel of its print
fn test_actions<T: Send + Sync + 'static>(
    ctx: Ctx,
    id: &str,
    label: String,
    plan: Memo<Result<T, String>>,
    printing: impl Fn() -> bool + Copy + Send + Sync + 'static,
    print: impl Fn() + 'static,
    download: impl Fn() + 'static,
    reset: impl Fn() + 'static,
) -> impl IntoView {
    view! {
        <div class="row-actions">
            {print_button(ctx, format!("tests-{id}-print"), label, move || plan_error(plan), print)}
            {download_button(plan, download)}
            <button class="btn" prop:disabled=printing title=move || printing().then(this_test_printing) on:click=move |_| reset()>
                {t!("Defaults")}
            </button>
            {cancel_button(ctx.studio, printing)}
        </div>
    }
}

/// The progress of the print running, when it is one of the test's (`of`)
fn print_progress(studio: Studio, of: impl Fn(&PrintJob) -> bool + Send + Sync + 'static) -> impl IntoView {
    move || {
        studio.console.printing.get().filter(|p| of(p)).map(|p| {
            view! { <progress class="tests-progress" max=p.total.to_string() value=p.sent.to_string()></progress> }
        })
    }
}

/// The best result of a print of a test (`id`), picked among its results (`values`, in `unit`),
/// and what it says (`outcome` of its value) with the buttons that apply it
fn best_result(
    ctx: Ctx,
    id: &str,
    best: RwSignal<Option<usize>>,
    values: impl Fn() -> Vec<f64> + Copy + Send + Sync + 'static,
    unit: impl Fn() -> &'static str + Copy + Send + Sync + 'static,
    outcome: impl Fn(f64) -> Option<Outcome> + Send + Sync + 'static,
) -> impl IntoView {
    let apply_note: Note = RwSignal::new(None);
    let picked = move || {
        let i = best.get()?;
        let value = values().get(i).copied()?;
        Some((i, value, outcome(value)?))
    };
    view! {
        <div class="tests-outcome">
            <div class="row-actions tests-material">
                <label for=format!("tests-{id}-best")>{t!("The best result")}</label>
                <select id=format!("tests-{id}-best") on:change=move |ev| {
                    best.set(event_target_value(&ev).parse::<usize>().ok());
                    apply_note.set(None);
                }>
                    <option value="" prop:selected=move || best.get().is_none()>{"\u{2014}"}</option>
                    {move || {
                        values()
                            .into_iter()
                            .enumerate()
                            .map(|(i, v)| view! {
                                <option value=i.to_string() prop:selected=move || best.get() == Some(i)>
                                    {format!("{}: {} {}", i + 1, gcode_number(v), unit())}
                                </option>
                            })
                            .collect_view()
                    }}
                </select>
            </div>
            {move || picked().map(|(i, value, o)| outcome_view(ctx, i, value, unit(), o, apply_note))}
            {note_view(apply_note)}
        </div>
    }
}

/// Where the cuts of a laser test go (`id`): `zone` now, `set` another (not while it prints)
fn laser_zone_picker(
    id: &str,
    printing: impl Fn() -> bool + Copy + Send + Sync + 'static,
    zone: impl Fn() -> LaserZone + Copy + Send + Sync + 'static,
    set: impl Fn(LaserZone) + 'static,
) -> impl IntoView {
    view! {
        <div class="row-actions tests-material">
            <label for=format!("tests-{id}-zone")>{t!("Where the cuts go")}</label>
            <select
                id=format!("tests-{id}-zone")
                prop:disabled=printing
                title=move || printing().then(this_test_printing)
                on:change=move |ev| {
                if let Some(z) = LaserZone::from_id(&event_target_value(&ev)) {
                    set(z);
                }
            }>
                {LaserZone::ALL
                    .into_iter()
                    .map(|z| view! { <option value=z.id() prop:selected=move || zone() == z>{z.label()}</option> })
                    .collect_view()}
            </select>
        </div>
    }
}

/// The warning of a laser test: `on`, what is on the bed besides (the sheet, the print)
fn laser_warning(on_print: bool) -> impl IntoView {
    let text = match on_print {
        false => t!("A laser burns and blinds: everyone in the room wears the goggles for its wavelength, nothing flammable on the bed but the sheet, and stay by the machine. STOP (or Esc) and Cancel turn it off at once."),
        true => t!("A laser burns and blinds: everyone in the room wears the goggles for its wavelength, nothing flammable on the bed but the print, and stay by the machine. STOP (or Esc) and Cancel turn it off at once."),
    };
    view! { <p class="small field-error">{text}</p> }
}

/// What to do without a connection: `burn`, a laser test (its cuts burned, run from the SD card)
fn connect_hint(studio: Studio, burn: bool) -> impl IntoView {
    move || {
        (!studio.console.is_open()).then(|| {
            let text = match burn {
                false => t!("Connect to the board (the button above) to print. Without it, download the G-code and print it from the SD card."),
                true => t!("Connect to the board (the button above) to burn the cuts. Without it, download the G-code and run it from the SD card."),
            };
            view! { <p class="small muted">{text}</p> }
        })
    }
}

/// The configuration changed by a result: it is in the firmware after the next build
fn changed_hint(ctx: Ctx) -> impl IntoView {
    move || {
        ctx.changed.get().then(|| view! { <p class="small ok">{t!("The configuration changed: build and flash again to keep it in the firmware.")}</p> })
    }
}

/// The key of a print of a test (its eye): the id of the test, and `single` for its single result
fn preview_key(id: &str, single: bool) -> String {
    match single {
        true => format!("{id}:single"),
        false => id.to_string(),
    }
}

/// Keeps what a print of a test makes drawn in the 3D schematic while its eye is pressed (and this
/// page is open): `drawing` gives its parts and the value of each result, `None` while it cannot
/// be generated
fn publish(
    ctx: Ctx,
    key: String,
    section: &'static str,
    title: impl Fn() -> String + 'static,
    drawing: impl Fn() -> Option<(Vec<Part>, Vec<String>)> + 'static,
) {
    let studio = ctx.studio;
    let shown = key.clone();
    Effect::new(move |_| {
        let preview = match studio.shown_tests.with(|s| s.contains(&shown)) {
            true => drawing().map(|(parts, results)| TestPreview { key: shown.clone(), section, title: title(), results, parts }),
            false => None,
        };
        set_preview(studio, &shown, preview);
    });
    on_cleanup(move || set_preview(studio, &key, None));
}

/// Draws (or stops drawing) a print in the schematic, only when it changes
fn set_preview(studio: Studio, key: &str, preview: Option<TestPreview>) {
    let now = studio.previews.try_with_untracked(|v| v.iter().find(|p| p.key == key).cloned()).flatten();
    if now == preview {
        return;
    }
    studio.previews.try_update(|v| match preview {
        Some(p) => match v.iter_mut().find(|q| q.key == key) {
            Some(q) => *q = p,
            None => v.push(p),
        },
        None => v.retain(|q| q.key != key),
    });
}

/// The value of each result of a print, with its unit (the tooltips of the schematic)
fn result_values(results: &[print_tests::TestResult], unit: &str) -> Vec<String> {
    results.iter().map(|r| format!("{} {unit}", gcode_number(r.value))).collect()
}

/// What a print of a test makes, to draw it in the schematic (its parts, and the value of each
/// result), or why it cannot be drawn. A test is drawn even when it cannot be printed (out of the
/// reach of the laser, a feature the build lacks...): only settings that make no sense, or results
/// that do not fit on the bed, leave it undrawn
type Drawing = Result<(Vec<Part>, Vec<String>), String>;

/// Whether an eye can draw (see [eye]): `Err` says why it cannot
fn eye_state(drawing: Memo<Drawing>) -> Signal<Option<Result<(), String>>> {
    Signal::derive(move || Some(drawing.with(|d| d.as_ref().map(|_| ()).map_err(Clone::clone))))
}

/// An eye: one, or two side by side
fn eye_icon(two: bool) -> impl IntoView {
    let one = |x: f64| {
        view! {
            <path
                d=format!("M{} 8C{} 2.6 {} 2.6 {} 8C{} 13.4 {} 13.4 {} 8Z", x + 1.0, x + 4.5, x + 11.5, x + 15.0, x + 11.5, x + 4.5, x + 1.0)
                fill="none"
                stroke="currentColor"
                stroke-width="1.6"
                stroke-linejoin="round"
            />
            <circle cx=format!("{}", x + 8.0) cy="8" r="2.4" fill="currentColor" />
        }
    };
    let width = if two { 33 } else { 16 };
    view! {
        <svg class="tests-eye-icon" viewBox=format!("0 0 {width} 16") width=width height="16" aria-hidden="true" focusable="false">
            {one(0.0)}
            {two.then(|| one(17.0))}
        </svg>
    }
}

/// An eye beside the title of a test: pressed, what a print of the test makes is drawn in the 3D
/// schematic (one eye: its single result; two: its row of results), and the schematic is shown.
/// `state`: `None` when the test has no such print, else whether it can be drawn now (`Err`: why
/// not, its tooltip while it is disabled)
fn eye(ctx: Ctx, key: String, two: bool, state: Signal<Option<Result<(), String>>>) -> impl IntoView {
    let studio = ctx.studio;
    let label = match two {
        true => t!("Draw the row of results in the 3D schematic"),
        false => t!("Draw the single result in the 3D schematic"),
    };
    let pressed = Signal::derive({
        let key = key.clone();
        move || studio.shown_tests.with(|s| s.contains(&key))
    });
    let key = StoredValue::new(key);
    view! {
        <Show when=move || state.get().is_some()>
            <button
                type="button"
                class="tests-eye"
                aria-pressed=move || if pressed.get() { "true" } else { "false" }
                aria-label=label.clone()
                title={
                    let label = label.clone();
                    move || tip(&label, state.get().and_then(Result::err))
                }
                prop:disabled=move || !matches!(state.get(), Some(Ok(())))
                on:click=move |_| {
                    let key = key.get_value();
                    let on = studio.shown_tests.with_untracked(|s| !s.contains(&key));
                    studio.shown_tests.update(|s| {
                        match on {
                            true => s.insert(key),
                            false => s.remove(&key),
                        };
                    });
                    if on {
                        studio.schematic_shown.set(true);
                    }
                }
            >
                {eye_icon(two)}
            </button>
        </Show>
    }
}

/// The title of a test with its eyes (`single` and `row`: see [eye]), and its check of done
fn test_head(
    ctx: Ctx,
    id: &'static str,
    title: Signal<String>,
    single: Signal<Option<Result<(), String>>>,
    row: Signal<Option<Result<(), String>>>,
) -> impl IntoView {
    view! {
        <header class="panel-head">
            <div class="tests-title">
                <h2>
                    {move || title.get()}
                    {move || ctx.running_id(id).then(|| view! { <span class="spinner" role="status" aria-label=t!("Running")></span> })}
                </h2>
                <div class="tests-eyes" role="group" aria-label=t!("Draw in the 3D schematic")>
                    {eye(ctx, preview_key(id, true), false, single)}
                    {eye(ctx, preview_key(id, false), true, row)}
                </div>
            </div>
            <label class="verify-done-check" title=t!("Mark it done when you finish it: it shows what is left")>
                <input
                    type="checkbox"
                    id=format!("tests-done-{id}")
                    prop:checked=move || ctx.is_done_id(id)
                    on:change=move |ev| ctx.set_done_id(id, event_target_checked(&ev))
                />
                {t!("Done")}
            </label>
        </header>
    }
}

#[component]
pub fn TestsPage() -> impl IntoView {
    let studio = use_studio();
    let machine = machine_key(studio);
    let ctx = Ctx {
        studio,
        saved: RwSignal::new(storage::load_print_tests(&machine)),
        machine: StoredValue::new(machine),
        report: RwSignal::new(None),
        busy: RwSignal::new(false),
        preparing: RwSignal::new(None),
        changed: RwSignal::new(false),
    };
    let fdm = move || studio.has_feature("with-e-axis") && studio.has_feature("with-hot-end");
    let laser = move || studio.has_feature("with-laser-or-spindle");
    // A 3D printer with a laser: the laser cut test on a print
    let cut = move || fdm() && ctx.laser_machine().is_some_and(|m| m.tool.is_some());
    let entries = Signal::derive(move || {
        let mut out = Vec::new();
        if fdm() {
            out.push(IndexEntry::new("profile", t!("Test profile"), None));
            out.push(IndexEntry::new("common", t!("Material and printer"), None));
            let machine = ctx.machine();
            let profile = ctx.common().profile;
            // Running: a spinner; done: a check; not printable with this machine or profile: a dash
            out.extend(TestKind::ALL.into_iter().map(|k| {
                let badge = match ctx.is_done(k) {
                    true => Some("\u{2713}".to_string()),
                    false => machine.as_ref().is_none_or(|m| m.unavailable(k, &profile).is_some()).then(|| "\u{2013}".to_string()),
                };
                IndexEntry { busy: ctx.running(k), ..IndexEntry::new(k.id(), k.label(), badge) }
            }));
        }
        if laser() {
            // Done: a check; not printable with these settings: a dash
            let badge = match ctx.is_done_id(LASER_FOCUS_ID) {
                true => Some("\u{2713}".to_string()),
                false => laser_plan(ctx).is_err().then(|| "\u{2013}".to_string()),
            };
            out.push(IndexEntry { busy: ctx.running_id(LASER_FOCUS_ID), ..IndexEntry::new(LASER_FOCUS_ID, t!("Laser focus height"), badge) });
            let badge = match ctx.is_done_id(LASER_POWER_ID) {
                true => Some("\u{2713}".to_string()),
                false => laser_power_plan(ctx).is_err().then(|| "\u{2013}".to_string()),
            };
            out.push(IndexEntry { busy: ctx.running_id(LASER_POWER_ID), ..IndexEntry::new(LASER_POWER_ID, t!("Laser power"), badge) });
        }
        if cut() {
            let badge = match ctx.is_done_id(PRINT_CUT_ID) {
                true => Some("\u{2713}".to_string()),
                false => cut_plan(ctx, false).is_err().then(|| "\u{2013}".to_string()),
            };
            out.push(IndexEntry { busy: ctx.running_id(PRINT_CUT_ID), ..IndexEntry::new(PRINT_CUT_ID, t!("Laser cut on a print"), badge) });
        }
        out
    });

    view! {
        <PageHead title=Step::Tests.label()>
        <SafetyBar prefix="tests" blocked=Signal::derive(move || ctx.blocked()) />
        </PageHead>
        <div class="with-index">
            <SectionIndex step=Step::Tests entries=entries />
            <div class="sections">
                <Show when=fdm>
                    <ProfileSection ctx=ctx />
                    <CommonSection ctx=ctx />
                    {TestKind::ALL.into_iter().enumerate().map(|(i, kind)| view! { <TestSection ctx=ctx kind=kind number=i + 1 /> }).collect_view()}
                </Show>
                <Show when=laser>
                    <LaserSection ctx=ctx number=Signal::derive(move || if fdm() { TestKind::ALL.len() + 1 } else { 1 }) />
                    <LaserPowerSection ctx=ctx number=Signal::derive(move || if fdm() { TestKind::ALL.len() + 2 } else { 2 }) />
                </Show>
                <Show when=cut>
                    <PrintCutSection ctx=ctx number=TestKind::ALL.len() + 3 />
                </Show>
                <Show when=move || !fdm() && !laser()>
                    <p class="muted">
                        {t!("The calibration tests are for 3D printers (the build needs an extruder and a hot-end) and for lasers (with-laser-or-spindle).")}
                    </p>
                </Show>
            </div>
        </div>
    }
}

/// A number input with its label and unit
fn number_field(
    id: String,
    label: String,
    unit: String,
    step: &'static str,
    get: impl Fn() -> f64 + Send + Sync + 'static,
    set: impl Fn(f64) + 'static,
) -> impl IntoView {
    let input = id.clone();
    view! {
        <label class="tests-field" for=id>
            <span class="tests-field-label">{label}</span>
            <span class="tests-field-input">
                <input
                    class="verify-number"
                    id=input
                    type="number"
                    step=step
                    prop:value=move || gcode_number(get())
                    on:change=move |ev| {
                        if let Ok(v) = event_target_value(&ev).trim().parse::<f64>() {
                            set(v);
                        }
                    }
                />
                <span class="small muted">{unit}</span>
            </span>
        </label>
    }
}

/// The test profile: the features of the firmware the tests take into account, with what the
/// configuration and the board have of each
/// A choice of the test profile: whether the tests take a feature of the firmware into account
/// (`tests-profile-<id>`), what it is, and the cargo feature without which it cannot be taken
struct ProfileCheck<H, T> {
    id: String,
    label: String,
    help: String,
    feature: &'static str,
    has: H,
    taken: T,
}

/// A row of the test profile: its choice (`set` when changed), then what the configuration and
/// the board have (`config`, `board`: their cells)
fn profile_row<H, T>(ctx: Ctx, check: ProfileCheck<H, T>, set: impl Fn(bool) + 'static, config: impl IntoView, board: impl IntoView) -> impl IntoView
where
    H: Fn() -> bool + Copy + Send + Sync + 'static,
    T: Fn() -> bool + Send + Sync + 'static,
{
    let studio = ctx.studio;
    let ProfileCheck { id, label, help, feature, has, taken } = check;
    view! {
        <tr>
            <td>
                <label
                    class="tests-check"
                    title=move || match has() {
                        false => Some(t!("Not in this build ({feature})", feature = feature)),
                        true => studio.console.printing_reason(),
                    }
                >
                    <input
                        type="checkbox"
                        id=format!("tests-profile-{id}")
                        prop:checked=taken
                        prop:disabled=move || !has() || ctx.printing()
                        on:change=move |ev| set(event_target_checked(&ev))
                    />
                    {label}
                </label>
                <div class="small muted">{help}</div>
            </td>
            {config}
            {board}
        </tr>
    }
}

#[component]
fn ProfileSection(ctx: Ctx) -> impl IntoView {
    let studio = ctx.studio;
    let note: Note = RwSignal::new(None);
    let read = move |_| {
        if !ctx.idle() {
            return;
        }
        ctx.busy.set(true);
        note.set(None);
        spawn_local(async move {
            let result = read_board(ctx).await;
            ctx.busy.try_set(false);
            note.try_set(result.err().map(|e| (false, e)));
        });
    };
    let row = move |f: Feature| {
        let has = move || ctx.machine().is_some_and(|m| m.has(f));
        // The volumetric extrusion, until chosen, as the configuration boots (Machine::takes)
        let taken = move || ctx.machine().is_some_and(|m| m.uses(f, &ctx.common().profile));
        let config = move || match has() {
            true => ctx.config().describe(f).unwrap_or_default(),
            false => t!("Not in this build ({feature})", feature = f.cargo()),
        };
        // What the board has: its setting, nothing (an error when the profile takes it), or not read
        let board = move || match ctx.board() {
            None => view! { <span class="muted">{t!("Not read")}</span> }.into_any(),
            Some(b) => match b.describe(f) {
                Some(text) => view! { <span>{text}</span> }.into_any(),
                None => view! {
                    <span class:field-error=taken class:muted=move || !taken()>{t!("Its firmware lacks it")}</span>
                }
                .into_any(),
            },
        };
        let check = ProfileCheck { id: f.id().to_string(), label: f.label(), help: f.help(), feature: f.cargo(), has, taken };
        profile_row(ctx, check, move |on| ctx.update_profile(|p| p.set(f, on)), view! { <td class="small">{config}</td> }, view! {
            <td class="small">{board}</td>
        })
    };
    // The layer fan: not a setting the board reports (M503), the one of the test settings
    let has_fan = move || ctx.machine().is_some_and(|m| m.fan);
    let fan = ProfileCheck {
        id: "layer-fan".into(),
        label: t!("Layer fan"),
        help: t!("On: the fan of the test settings from the second layer (M106), and at full speed over the bridges, as a slicer's. Off: the tests print without it (M107)."),
        feature: "with-fan-layer",
        has: has_fan,
        taken: move || has_fan() && ctx.common().profile.layer_fan,
    };
    let fan_row = profile_row(
        ctx,
        fan,
        move |on| ctx.update_profile(|p| p.layer_fan = on),
        view! {
            <td class="small">
                {move || match has_fan() {
                    true => t!("{fan}% from the second layer (Material and printer)", fan = gcode_number(ctx.common().fan)),
                    false => t!("Not in this build ({feature})", feature = "with-fan-layer"),
                }}
            </td>
        },
        view! { <td class="small muted">{t!("Not reported (M503)")}</td> },
    );
    view! {
        <section class="panel verify-section" id="section-profile" data-spy>
            <header class="panel-head">
                <h2>{t!("Test profile")}</h2>
            </header>
            <div class="panel-body">
                <p class="muted small intro">
                    {t!("The features of the firmware the tests take into account, and the layer fan. Taken, a feature prints as the board has it; left out, the test turns it off for the print and restores it after it, or does without it. Before each print the board's settings (M503) are read: a test is not printed when the firmware of the board lacks what it takes.")}
                </p>
                <table class="verify-table tests-profile">
                    <thead>
                        <tr>
                            <th>{t!("Taken into account")}</th>
                            <th>{t!("Configuration")}</th>
                            <th>{t!("Board")}</th>
                        </tr>
                    </thead>
                    <tbody>{Feature::ALL.into_iter().map(row).collect_view()}{fan_row}</tbody>
                </table>
                <div class="row-actions">
                    <button class="btn btn-small" id="tests-read-board" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=read>
                        {t!("Read the board's settings (M503)")}
                    </button>
                    <button
                        class="btn btn-small"
                        prop:disabled=move || ctx.printing()
                        title=move || studio.console.printing_reason()
                        on:click=move |_| ctx.update_profile(|p| *p = Profile::default())
                    >
                        {t!("Take everything")}
                    </button>
                    <button
                        class="btn btn-small"
                        prop:disabled=move || ctx.printing()
                        title=move || studio.console.printing_reason()
                        on:click=move |_| ctx.update_profile(|p| *p = Profile::NONE)
                    >
                        {t!("Leave everything out")}
                    </button>
                </div>
                {note_view(note)}
                {move || (!studio.console.is_open()).then(|| view! {
                    <p class="small muted">{t!("Connect to the board to read its settings: each print reads them again before it starts.")}</p>
                })}
            </div>
        </section>
    }
}

#[component]
fn CommonSection(ctx: Ctx) -> impl IntoView {
    let studio = ctx.studio;
    let common = move || ctx.common();
    let machine = move || ctx.machine();
    let hot_bed = move || machine().is_some_and(|m| m.hot_bed);
    let chamber = move || machine().is_some_and(|m| m.chamber);
    let extruders = move || machine().map_or(1, |m| m.extruders);
    let fan = move || machine().is_some_and(|m| m.fan);
    // The firmware's retractions, as the profile takes them: else E moves of the test settings
    let firmware_retraction = move || machine().is_some_and(|m| m.uses(Feature::FirmwareRetraction, &common().profile));
    let mesh = move || machine().is_some_and(|m| m.mesh);
    let field = move |id: &'static str, label: String, unit: &'static str, step: &'static str, get: fn(&Common) -> f64, set: fn(&mut Common, f64)| {
        number_field(format!("tests-{id}"), label, unit.to_string(), step, move || get(&ctx.common()), move |v| ctx.update_common(|c| set(c, v)))
    };
    let mesh_label = |m: MeshStart| match m {
        MeshStart::Off => t!("The bed as it is"),
        MeshStart::Stored => t!("The stored mesh (M420 S1)"),
        MeshStart::Probe => t!("Probe a new mesh (G29)"),
    };
    view! {
        <section class="panel verify-section" id="section-common" data-spy>
            <header class="panel-head">
                <h2>{t!("Material and printer")}</h2>
            </header>
            <div class="panel-body">
                <p class="muted small intro">
                    {t!("The settings every test shares. Each test prints a row of results from the front left one (marked with a small square in front of it), each with a value of what it calibrates, after a prime line along the front edge. Clean the bed, load the filament and stay by the printer.")}
                </p>
                <div class="row-actions tests-material">
                    <label for="tests-material">{t!("Material")}</label>
                    <select id="tests-material" on:change=move |ev| {
                        if let Some(m) = Material::from_id(&event_target_value(&ev)) {
                            ctx.update_common(|c| c.set_material(m));
                        }
                    }>
                        {Material::ALL
                            .into_iter()
                            .map(|m| view! { <option value=m.id() prop:selected=move || common().material == m>{m.label()}</option> })
                            .collect_view()}
                    </select>
                    <label class="tests-check">
                        <input type="checkbox" name="tests-bowden" prop:checked=move || common().bowden on:change=move |ev| {
                            let on = event_target_checked(&ev);
                            ctx.update_common(|c| c.bowden = on);
                        } />
                        {t!("Bowden extruder")}
                    </label>
                    // Shown as well with an extruder the build does not have any more, to pick another
                    {move || (extruders() > 1 || common().extruder > 0).then(|| view! {
                        <label for="tests-extruder">{t!("Extruder")}</label>
                        <select id="tests-extruder" on:change=move |ev| {
                            if let Ok(n) = event_target_value(&ev).parse::<usize>() {
                                ctx.update_common(|c| c.extruder = n);
                            }
                        }>
                            {(0..extruders().max(common().extruder + 1))
                                .map(|n| view! { <option value=n.to_string() prop:selected=move || common().extruder == n>{format!("T{n}")}</option> })
                                .collect_view()}
                        </select>
                    })}
                    <button class="btn btn-small" on:click=move |_| {
                        let (material, profile) = (ctx.common().material, ctx.common().profile);
                        ctx.update_common(|c| *c = Common { profile, ..Common::for_material(material) });
                    }>{t!("Defaults")}</button>
                </div>
                <div class="tests-fields">
                    {field("nozzle", t!("Nozzle"), "mm", "0.05", |c| c.nozzle, |c, v| c.nozzle = v)}
                    {field("filament", t!("Filament"), "mm", "0.05", |c| c.filament, |c, v| c.filament = v)}
                    {field("hot-end", t!("Hot-end"), "\u{b0}C", "5", |c| c.hot_end, |c, v| c.hot_end = v)}
                    {move || hot_bed().then(|| field("bed", t!("Bed"), "\u{b0}C", "5", |c| c.bed, |c, v| c.bed = v))}
                    {move || chamber().then(|| field("chamber", t!("Chamber"), "\u{b0}C", "5", |c| c.chamber, |c, v| c.chamber = v))}
                    {field("layer", t!("Layer height"), "mm", "0.02", |c| c.layer, |c, v| c.layer = v)}
                    {field("width", t!("Line width"), "mm", "0.01", |c| c.width, |c, v| c.width = v)}
                    {field("speed", t!("Print speed"), "mm/s", "5", |c| c.speed, |c, v| c.speed = v)}
                    {field("first-speed", t!("First layer speed"), "mm/s", "5", |c| c.first_layer_speed, |c, v| c.first_layer_speed = v)}
                    {field("travel", t!("Travel speed"), "mm/s", "10", |c| c.travel, |c, v| c.travel = v)}
                    {move || fan().then(|| field("fan", t!("Layer fan"), "%", "10", |c| c.fan, |c, v| c.fan = v))}
                    {move || (!firmware_retraction()).then(|| view! {
                        {field("retract", t!("Retraction"), "mm", "0.1", |c| c.retract, |c, v| c.retract = v)}
                        {field("retract-speed", t!("Retraction speed"), "mm/s", "5", |c| c.retract_speed, |c, v| c.retract_speed = v)}
                    })}
                </div>
                {move || firmware_retraction().then(|| view! {
                    <p class="small muted">{t!("The retractions are the firmware's (G10/G11), with the length and speed the board has (M207): the retraction test varies them.")}</p>
                })}
                {move || mesh().then(|| view! {
                    <div class="row-actions tests-material">
                        <label for="tests-mesh">{t!("Bed leveling")}</label>
                        <select id="tests-mesh" on:change=move |ev| {
                            let m = match event_target_value(&ev).as_str() {
                                "stored" => MeshStart::Stored,
                                "probe" => MeshStart::Probe,
                                _ => MeshStart::Off,
                            };
                            ctx.update_common(|c| c.mesh = m);
                        }>
                            {[(MeshStart::Off, "off"), (MeshStart::Stored, "stored"), (MeshStart::Probe, "probe")]
                                .into_iter()
                                .map(|(m, id)| view! { <option value=id prop:selected=move || common().mesh == m>{mesh_label(m)}</option> })
                                .collect_view()}
                        </select>
                    </div>
                })}
                {move || common().check(&machine().map_or(Limits::DEFAULT, |m| m.limits)).err().map(|e| view! { <p class="field-error small">{e}</p> })}
                {changed_hint(ctx)}
                {connect_hint(studio, false)}
            </div>
        </section>
    }
}

/// Sends the commands of an outcome to the board (`M500` stores them)
fn apply_on_board(ctx: Ctx, commands: Vec<String>, note: Note) {
    if !ctx.idle() {
        return;
    }
    ctx.busy.set(true);
    note.set(None);
    spawn_local(async move {
        let result = send_all(ctx.studio, &commands, SHORT_TIMEOUT_MS).await;
        ctx.busy.try_set(false);
        note.try_set(Some(match result {
            Ok(_) => (true, t!("Applied on the board: {commands}.", commands = commands.join(", "))),
            Err(e) => (false, e),
        }));
    });
}

/// What the best result says (`o`: of the result `i`, at `value` `unit`): its text, and the buttons
/// that apply it on the board (the answer in `note`) and in the configuration
fn outcome_view(ctx: Ctx, i: usize, value: f64, unit: &'static str, o: Outcome, note: Note) -> impl IntoView {
    view! {
        <p class="small">
            {t!("Result {n}: {value} {unit}.", n = i + 1, value = gcode_number(value), unit = unit)}
            " "
            {o.slicer.clone()}
        </p>
        {outcome_actions(ctx, o, note)}
    }
}

/// The buttons that apply an outcome on the board (the answer in `note`) and in the configuration
fn outcome_actions(ctx: Ctx, o: Outcome, note: Note) -> impl IntoView {
    let shown = o.commands.join(" \u{b7} ");
    let commands = o.commands;
    let config = o.config.map(|change| {
        let scalars = |values: &[(&'static str, f64)]| values.iter().map(|(name, v)| format!("{name} = {}", gcode_number(*v))).collect::<Vec<_>>().join(", ");
        let label = match &change {
            ConfigChange::Scalar(name, v) => t!("Also in the configuration ({change})", change = format!("{name} = {}", gcode_number(*v))),
            ConfigChange::Axis(name, axis, v) => t!("Also in the configuration ({change})", change = format!("{name}.{axis} = {}", gcode_number(*v))),
            ConfigChange::Scalars(values) => t!("Also in the configuration ({change})", change = scalars(values)),
            ConfigChange::Feature(feature, values) => t!("Add {feature} to the configuration ({change})", feature = *feature, change = scalars(values)),
        };
        view! {
            <button class="btn" on:click=move |_| apply_config(ctx, &change)>
                {label}
            </button>
        }
    });
    view! {
        <div class="row-actions">
            {(!commands.is_empty()).then(|| view! {
                <button
                    class="btn btn-primary"
                    prop:disabled=move || !ctx.idle()
                    title=move || ctx.blocked()
                    on:click=move |_| apply_on_board(ctx, commands.clone(), note)
                >
                    {t!("Apply on the board ({commands})", commands = shown)}
                </button>
            })}
            {config}
        </div>
    }
}

/// Applies a change to the configuration (the next build)
fn apply_config(ctx: Ctx, change: &ConfigChange) {
    ctx.studio.update_spec_with_catalog(|s, catalog| s.apply(catalog, change));
    ctx.changed.set(true);
}

#[component]
fn TestSection(ctx: Ctx, kind: TestKind, number: usize) -> impl IntoView {
    let studio = ctx.studio;
    let note: Note = RwSignal::new(None);
    clear_on_profile_change(ctx, note);
    let best = RwSignal::new(None::<usize>);
    let setup = move || ctx.setup(kind);
    // Why the calibration (or the validation) cannot be printed, if it cannot
    let unavailable = move || ctx.machine().map_or_else(|| Some(t!("The configuration is not complete.")), |m| m.unavailable(kind, &ctx.common().profile));
    let validation_unavailable =
        move || ctx.machine().map_or_else(|| Some(t!("The configuration is not complete.")), |m| m.validation_unavailable(kind, &ctx.common().profile));
    let plan = Memo::new(move |_| -> Result<Plan, String> {
        let m = ctx.machine().ok_or_else(|| t!("The configuration is not complete."))?;
        print_tests::plan(&m, &ctx.common(), &ctx.setup(kind), &ctx.restore())
    });
    // The validation: where its value comes from, and what it prints (to draw it: with the
    // configuration's value, or the first of the test, while the board's is not read)
    let source = RwSignal::new(Source::Board);
    let unit_of = move || ctx.setup(kind).variable.unit();
    // What each print makes, drawn even when it cannot be printed (see [Drawing])
    let row = Memo::new(move |_| -> Drawing {
        if let Some(d) = plan.with(|p| p.as_ref().ok().map(|p| (p.parts.clone(), result_values(&p.results, unit_of())))) {
            return Ok(d);
        }
        let m = ctx.machine().ok_or_else(|| t!("The configuration is not complete."))?;
        let p = print_tests::preview(&m, &ctx.common(), &ctx.setup(kind), &ctx.restore())?;
        Ok((p.parts, result_values(&p.results, unit_of())))
    });
    let single = Memo::new(move |_| -> Drawing {
        let m = ctx.machine().ok_or_else(|| t!("The configuration is not complete."))?;
        let (common, setup, config, board, restore) = (ctx.common(), ctx.setup(kind), ctx.config(), ctx.board(), ctx.restore());
        let current = [source.get(), Source::Configuration]
            .into_iter()
            .find_map(|s| print_tests::current(&m, &common, &setup, s, &config, board.as_ref()).ok())
            .unwrap_or(Current { value: setup.series.start, held: None, source: None });
        let p = print_tests::validation_plan(&m, &common, &setup, &current, &restore)
            .or_else(|_| print_tests::validation_preview(&m, &common, &setup, &current, &restore))?;
        Ok((p.parts, result_values(&p.results, unit_of())))
    });
    publish(ctx, preview_key(kind.id(), false), kind.id(), move || kind.label(), move || row.get().ok());
    publish(ctx, preview_key(kind.id(), true), kind.id(), move || print_name(kind, true), move || single.get().ok());
    let row_state = eye_state(row);
    let single_state = eye_state(single);
    let this_printing =
        move || studio.console.printing.with(|p| p.as_ref().is_some_and(|p| p.name == print_name(kind, false) || p.name == print_name(kind, true)));
    let unit = move || setup().variable.unit();
    let print = move || print_test(ctx, kind, None, note, move || best.set(None));
    let download = move || {
        if let Ok(p) = plan.get_untracked() {
            glue::download_text(&print_tests::file_name(&ctx.setup(kind)), &p.gcode);
        }
    };
    // What the board's firmware says, when read
    let board_check = move |validation: bool| {
        let m = ctx.machine()?;
        let board = ctx.board()?;
        Some(print_tests::check_board(&m, &ctx.common(), kind, validation, &board))
    };
    let field = move |id: &'static str, label: String, unit: String, step: &'static str, get: fn(&TestSetup) -> f64, set: fn(&mut TestSetup, f64)| {
        number_field(format!("tests-{}-{id}", kind.id()), label, unit, step, move || get(&ctx.setup(kind)), move |v| ctx.update_setup(kind, |s, _| set(s, v)))
    };
    let series = move || {
        let s = setup();
        let step = match s.variable {
            Variable::PaK => "0.005",
            Variable::ZOffset => "0.01",
            Variable::RetractLength => "0.1",
            _ => "1",
        };
        let unit = s.variable.unit().to_string();
        view! {
            {field("start", t!("From"), unit.clone(), step, |s| s.series.start, |s, v| s.series.start = v)}
            {field("step", t!("Step"), unit, step, |s| s.series.step, |s, v| s.series.step = v)}
            {field("count", t!("Results"), String::new(), "1", |s| s.series.count as f64, |s, v| s.series.count = v.round().clamp(0.0, 99.0) as usize)}
            {kind.has_layers().then(|| field("layers", kind.layers_label(), String::new(), "1", |s| s.layers as f64, |s, v| s.layers = v.round().clamp(0.0, 999.0) as usize))}
            {kind.speed_label().map(|label| field("speed", label, "mm/s".to_string(), "5", |s| s.speed, |s, v| s.speed = v))}
        }
    };
    let outcome = move |value: f64| Some(print_tests::outcome(&ctx.machine()?, &ctx.common(), &setup(), value, &ctx.restore()));
    let values = move || {
        let s = setup();
        let unit = s.variable.unit();
        s.series.values().into_iter().map(|v| format!("{} {unit}", gcode_number(v))).collect::<Vec<_>>().join(", ")
    };
    let variable_picker = (kind.variables().len() > 1).then(|| {
        view! {
            <div class="row-actions tests-material">
                <label for=format!("tests-{}-variable", kind.id())>{t!("Vary")}</label>
                <select
                    id=format!("tests-{}-variable", kind.id())
                    prop:disabled=this_printing
                    title=move || this_printing().then(this_test_printing)
                    on:change=move |ev| {
                    let id = event_target_value(&ev);
                    if let Some(v) = kind.variables().iter().find(|v| v.id() == id) {
                        let v = *v;
                        ctx.update_setup(kind, |s, common| {
                            s.variable = v;
                            s.series = v.default_series(common);
                        });
                        best.set(None);
                    }
                }>
                    {kind.variables()
                        .iter()
                        .map(|v| {
                            let v = *v;
                            view! { <option value=v.id() prop:selected=move || setup().variable == v>{v.label()}</option> }
                        })
                        .collect_view()}
                </select>
            </div>
        }
    });

    view! {
        <TestPanel ctx=ctx id=kind.id() title=Signal::derive(move || format!("{number}. {}", kind.label())) single=single_state row=row_state>
            <p class="muted small intro">{kind.description()}</p>
            {variable_picker}
            {dry_run_check(ctx, kind, this_printing)}
            <Show
                when=move || unavailable().is_none()
                fallback=move || view! { <p class="field-error small">{unavailable()}</p> }
            >
                <div class="tests-fields">{series}</div>
                <p class="small">
                    <span class="muted">{move || setup().variable.label()}": "</span>
                    {values}
                </p>
                {move || plan.with(summary_view)}
                {move || board_check(false).map(check_view)}
                {move || {
                    let m = ctx.machine()?;
                    plan.with(|p| p.as_ref().ok().map(|p| preview(&m, p, kind.label(), kind == TestKind::Ringing)))
                }}
                {test_actions(ctx, kind.id(), t!("Print the calibration"), plan, this_printing, print, download, move || {
                    ctx.reset_setup(kind);
                    best.set(None);
                })}
                {print_progress(studio, move |p| p.name == print_name(kind, false))}
                {note_view(note)}
                {match kind {
                    TestKind::Ringing => view! { <RingingMeasured ctx=ctx /> }.into_any(),
                    _ => best_result(ctx, kind.id(), best, move || setup().series.values(), unit, outcome).into_any(),
                }}
            </Show>
            <ValidationBlock
                ctx=ctx
                kind=kind
                source=source
                hidden=Signal::derive(move || unavailable().is_some() && unavailable() == validation_unavailable())
            />
        </TestPanel>
    }
}

/// What is measured on the walls of the ringing test: the wall looked at, the ripples of each axis
/// and the type of the shaper, then the shapers they give and the buttons that apply them
#[component]
fn RingingMeasured(ctx: Ctx) -> impl IntoView {
    let note: Note = RwSignal::new(None);
    let id = TestKind::Ringing.id();
    let speeds = move || {
        let mut out = ctx.setup(TestKind::Ringing).series.values();
        // The one measured stays, whatever the test prints next
        let measured = ctx.ringing().speed;
        if !out.iter().any(|v| (v - measured).abs() < 1e-6) {
            out.push(measured);
        }
        out
    };
    // The machine's type until another one is chosen
    let kind_now = move || ctx.ringing().kind.or_else(|| ctx.restore().shapers.map(|s| s[0].kind)).unwrap_or(3);
    let axis_fields = move |k: usize| {
        let axis = ["x", "y"][k];
        // The kick across an axis shows on the wall along the other one
        let legend = match k {
            0 => t!("X: on the side along Y (the right one)"),
            _ => t!("Y: on the side along X (the front one)"),
        };
        let set = move |f: fn(&mut print_tests::Ripples, f64), v: f64| {
            note.set(None);
            ctx.update_ringing(|m| f(&mut m.ripples[k], v.max(0.0)));
        };
        view! {
            <fieldset class="tests-ripples">
                <legend class="small">{legend}</legend>
                <div class="tests-fields">
                    {number_field(format!("tests-{id}-count-{axis}"), t!("Ripples"), String::new(), "1", move || ctx.ringing().ripples[k].count, move |v| set(|r, v| r.count = v, v))}
                    {number_field(format!("tests-{id}-mm-{axis}"), t!("Distance between the first and the last crest"), "mm".to_string(), "0.1", move || ctx.ringing().ripples[k].mm, move |v| set(|r, v| r.mm = v, v))}
                </div>
            </fieldset>
        }
    };
    // What the measurement says
    let outcome = Memo::new(move |_| {
        let m = ctx.machine().ok_or_else(|| t!("The configuration is not complete."))?;
        print_tests::ringing_outcome(&m, &ctx.ringing(), &ctx.restore(), ctx.board().as_ref())
    });
    // The frequencies, and the spacing the same ringing has on the other walls
    let frequencies = move || {
        let measure = ctx.ringing();
        let shapers = print_tests::ringing_shapers(&measure, &ctx.restore()).ok()?;
        let found: Vec<(usize, f64)> = shapers.iter().enumerate().filter_map(|(k, s)| Some((k, s.as_ref()?.frequency))).collect();
        (!found.is_empty()).then(|| {
            let text = found.iter().map(|(k, f)| format!("{} {} Hz", ["X", "Y"][*k], gcode_number(*f))).collect::<Vec<_>>().join(" \u{b7} ");
            let check = speeds()
                .into_iter()
                .filter(|v| (v - measure.speed).abs() > 1e-6)
                .map(|v| {
                    let spacing = found
                        .iter()
                        .map(|(k, _)| {
                            let r = measure.ripples[*k];
                            format!("{} {} mm", ["X", "Y"][*k], gcode_number((r.mm / r.count * v / measure.speed * 100.0).round() / 100.0))
                        })
                        .collect::<Vec<_>>()
                        .join(", ");
                    t!("{spacing} at {speed} mm/s", spacing = spacing, speed = gcode_number(v))
                })
                .collect::<Vec<_>>()
                .join("; ");
            view! {
                <p class="small" id="tests-ringing-result">{t!("The frame rings at: {frequencies}.", frequencies = text)}</p>
                {(!check.is_empty()).then(|| view! {
                    <p class="small muted">{t!("To be sure, the ripples of the other walls must come every {check}. If their spacing is the same at every speed, it is not ringing: it is the belts, the pulleys or the motors.", check = check)}</p>
                })}
            }
        })
    };
    view! {
        <div class="tests-outcome" id="tests-ringing-measure">
            <h3>{t!("Measure the ripples")}</h3>
            <ol class="verify-rules small">
                <li>{t!("Look at the outer face of each wall with a light from the side, right after the bend (at the left of the front side, at the front of the right side): the ripples start there and fade.")}</li>
                <li>{t!("Choose the wall where they are the clearest, and count them from the first crest to the last one you can tell: 4 crests are 3 ripples.")}</li>
                <li>{t!("Measure the distance between those two crests with a caliper. The more ripples, the more precise.")}</li>
            </ol>
            <div class="row-actions tests-material">
                <label for="tests-ringing-wall">{t!("The wall measured")}</label>
                <select id="tests-ringing-wall" on:change=move |ev| {
                    if let Ok(v) = event_target_value(&ev).parse::<f64>() {
                        note.set(None);
                        ctx.update_ringing(|m| m.speed = v);
                    }
                }>
                    {move || speeds()
                        .into_iter()
                        .map(|v| view! { <option value=v.to_string() prop:selected=move || (ctx.ringing().speed - v).abs() < 1e-6>{format!("{} mm/s", gcode_number(v))}</option> })
                        .collect_view()}
                </select>
                <label for="tests-ringing-type">{t!("Shaper")}</label>
                <select id="tests-ringing-type" on:change=move |ev| {
                    if let Ok(t) = event_target_value(&ev).parse::<u8>() {
                        note.set(None);
                        ctx.update_ringing(|m| m.kind = Some(t));
                    }
                }>
                    {[(0u8, "ZV"), (2, "MZV"), (1, "EI"), (3, "ZVD")]
                        .into_iter()
                        .map(|(t, label)| view! { <option value=t.to_string() prop:selected=move || kind_now() == t>{label}</option> })
                        .collect_view()}
                </select>
            </div>
            <p class="small muted">{t!("ZV smooths the corners the least, but needs the exact frequency; MZV is halfway; ZVD and EI smooth more and forgive the most. Measured by hand, ZVD or EI.")}</p>
            {axis_fields(0)}
            {axis_fields(1)}
            {frequencies}
            {move || outcome.get().map_or_else(
                |e| Some(view! { <p class="small field-error" id="tests-ringing-error">{e}</p> }.into_any()),
                |o| o.map(|o| view! {
                    <p class="small" id="tests-ringing-outcome">{o.slicer.clone()}</p>
                    {outcome_actions(ctx, o, note)}
                }.into_any()),
            )}
            {note_view(note)}
            {changed_hint(ctx)}
        </div>
    }
}

/// The validation of a test: a single result at the current value of what it calibrates (the
/// board's, the configuration's or the test settings'), to check it
#[component]
fn ValidationBlock(ctx: Ctx, kind: TestKind, source: RwSignal<Source>, #[prop(into)] hidden: Signal<bool>) -> impl IntoView {
    let studio = ctx.studio;
    let note: Note = RwSignal::new(None);
    clear_on_profile_change(ctx, note);
    let unavailable =
        move || ctx.machine().map_or_else(|| Some(t!("The configuration is not complete.")), |m| m.validation_unavailable(kind, &ctx.common().profile));
    let sources = move || ctx.machine().map_or(&[][..], |m| print_tests::sources(&m, &ctx.common(), &ctx.setup(kind)));
    let current = Memo::new(move |_| -> Result<Current, String> {
        let m = ctx.machine().ok_or_else(|| t!("The configuration is not complete."))?;
        let board = ctx.board();
        print_tests::current(&m, &ctx.common(), &ctx.setup(kind), source.get(), &ctx.config(), board.as_ref())
    });
    let plan = Memo::new(move |_| -> Result<Plan, String> {
        let m = ctx.machine().ok_or_else(|| t!("The configuration is not complete."))?;
        let current = current.get()?;
        print_tests::validation_plan(&m, &ctx.common(), &ctx.setup(kind), &current, &ctx.restore())
    });
    let this_printing = move || studio.console.printing.with(|p| p.as_ref().is_some_and(|p| p.name == print_name(kind, true)));
    // The board's value, not read yet: the print reads it
    let unread = move || {
        let sources = sources();
        let effective = if sources.contains(&source.get()) { Some(source.get()) } else { sources.first().copied() };
        effective == Some(Source::Board) && ctx.board().is_none() && current.with(Result::is_err)
    };
    let print = move || print_test(ctx, kind, Some(source.get_untracked()), note, || ());
    let download = move || {
        if let Ok(p) = plan.get_untracked() {
            glue::download_text(&print_tests::validation_file_name(kind), &p.gcode);
        }
    };
    // What it prints: the value, and where it comes from
    let what = move || {
        if unread() {
            return view! { <p class="small muted">{t!("The board's setting, read when printing (or now: Read the board's settings, above).")}</p> }.into_any();
        }
        current.with(|c| match c {
            Ok(c) => {
                let s = ctx.setup(kind);
                let value = match (s.variable, c.held) {
                    (Variable::RetractLength, Some(speed)) => t!("{length} mm at {speed} mm/s", length = gcode_number(c.value), speed = gcode_number(speed)),
                    (Variable::RetractSpeed, Some(length)) => t!("{length} mm at {speed} mm/s", length = gcode_number(length), speed = gcode_number(c.value)),
                    (variable, _) => format!("{} {}", gcode_number(c.value), variable.unit()),
                };
                let from = match c.source {
                    Some(Source::Board) => t!("the board"),
                    Some(Source::Configuration) => t!("the configuration"),
                    None => t!("the test settings"),
                };
                view! { <p class="small">{t!("A single result at {value}, from {from}.", value = value, from = from)}</p> }.into_any()
            }
            Err(e) => view! { <p class="field-error small">{e.clone()}</p> }.into_any(),
        })
    };
    // The errors of the board for the validation the calibration's check does not show
    let board_errors = move || {
        let m = ctx.machine()?;
        let board = ctx.board()?;
        let common = ctx.common();
        let calibration = print_tests::check_board(&m, &common, kind, false, &board);
        let mut check = print_tests::check_board(&m, &common, kind, true, &board);
        check.errors.retain(|e| !calibration.errors.contains(e));
        check.warnings.clear();
        Some(check_view(check))
    };
    view! {
        <Show when=move || !hidden.get()>
            <div class="tests-validation" id=format!("tests-{}-validation", kind.id())>
                <h3>{t!("Validation: a single result")}</h3>
                <p class="small muted">
                    {t!("Prints one result with the current setting, to check it: the board's or the configuration's, or the one of the test settings when the firmware has no such setting.")}
                </p>
                {move || match unavailable() {
                    Some(why) => view! { <p class="field-error small">{why}</p> }.into_any(),
                    None => view! {
                        {move || (sources().len() > 1).then(|| view! {
                            <div class="row-actions tests-material">
                                <label for=format!("tests-{}-source", kind.id())>{t!("Setting")}</label>
                                <select
                                    id=format!("tests-{}-source", kind.id())
                                    prop:disabled=this_printing
                                    title=move || this_printing().then(this_test_printing)
                                    on:change=move |ev| {
                                    if let Some(s) = Source::from_id(&event_target_value(&ev)) {
                                        source.set(s);
                                    }
                                }>
                                    {sources()
                                        .iter()
                                        .map(|s| {
                                            let s = *s;
                                            view! { <option value=s.id() prop:selected=move || source.get() == s>{s.label()}</option> }
                                        })
                                        .collect_view()}
                                </select>
                            </div>
                        })}
                        {what}
                        {(kind == TestKind::Ringing).then(|| view! {
                            <p class="small muted">{t!("The same wall, with the shapers of the board (M593): the ripples must be gone, or much fainter.")}</p>
                        })}
                        {move || (kind.can_dry_run() && ctx.setup(kind).dry_run).then(|| view! {
                            <p class="small tests-dry-run-note">{t!("Dry run: only the moves, no heating nor extrusion.")}</p>
                        })}
                        {move || current.with(Result::is_ok).then(|| plan.with(summary_view))}
                        {board_errors}
                        <div class="row-actions">
                            {print_button(ctx, format!("tests-{}-validate", kind.id()), t!("Print one result"), move || plan_error(plan).filter(|_| !unread()), print)}
                            {download_button(plan, download)}
                            {cancel_button(studio, this_printing)}
                        </div>
                        {print_progress(studio, move |p| p.name == print_name(kind, true))}
                        {note_view(note)}
                    }
                    .into_any(),
                }}
            </div>
        </Show>
    }
}

/// The bed seen from above (the front at the bottom): the prime line and the results, each with
/// its value, the first one marked. `walls`: each result drawn as its wall (they go one inside the
/// other), not as the place it takes
fn preview(m: &Machine, plan: &Plan, name: String, walls: bool) -> AnyView {
    let (x0, y1) = (m.min[0], m.max[1]);
    let (w, h) = ((m.max[0] - m.min[0]).max(1.0), (m.max[1] - m.min[1]).max(1.0));
    let font = (w.min(h) / 36.0).max(2.0);
    let sx = move |x: f64| x - x0;
    let sy = move |y: f64| y1 - y;
    let n = |v: f64| format!("{:.2}", v);
    let [p0, p1] = plan.prime;
    let tower = plan.results.first().is_some_and(|s| s.z.is_some());
    let results = if tower { plan.results.iter().take(1).cloned().collect::<Vec<_>>() } else { plan.results.clone() };
    let tower_label = tower.then(|| {
        let values: Vec<String> = plan.results.iter().map(|s| gcode_number(s.value)).collect();
        t!("From the bottom: {values}", values = values.join(", "))
    });
    let wall_of = |i: usize| {
        plan.parts.iter().find_map(|p| match p {
            Part::Wall { points, result, .. } if walls && *result == Some(i) => {
                Some(points.iter().map(|[x, y]| format!("{},{}", n(sx(*x)), n(sy(*y)))).collect::<Vec<_>>().join(" "))
            }
            _ => None,
        })
    };
    let shapes = results
        .into_iter()
        .map(|s| {
            if let Some(points) = wall_of(s.index) {
                let class = if s.index == 0 { "tests-wall tests-first" } else { "tests-wall" };
                return view! {
                    <g>
                        <polyline class=class points=points></polyline>
                        <text class="tests-label" x=n(sx(s.max[0])) y=n(sy(s.max[1]) - font * 0.3) font-size=n(font) text-anchor="end">{gcode_number(s.value)}</text>
                    </g>
                }
                .into_any();
            }
            let label = tower_label.clone().unwrap_or_else(|| gcode_number(s.value));
            let (cx, top) = ((sx(s.min[0]) + sx(s.max[0])) / 2.0, sy(s.max[1]));
            view! {
                <g>
                    <rect
                        class=if s.index == 0 { "tests-result tests-first" } else { "tests-result" }
                        x=n(sx(s.min[0]))
                        y=n(top)
                        width=n(s.max[0] - s.min[0])
                        height=n(s.max[1] - s.min[1])
                    ></rect>
                    <text class="tests-label" x=n(cx) y=n(top - font * 0.3) font-size=n(font) text-anchor="middle">{label}</text>
                </g>
            }
            .into_any()
        })
        .collect_view();
    view! {
        <svg class="tests-preview" viewBox=format!("0 0 {} {}", n(w), n(h)) role="img" aria-label=t!("{test}: the bed seen from above", test = name)>
            <rect class="tests-bed" x="0" y="0" width=n(w) height=n(h)></rect>
            <rect class="tests-prime" x=n(sx(p0[0])) y=n(sy(p1[1])) width=n(p1[0] - p0[0]) height=n((p1[1] - p0[1]).max(0.8))></rect>
            {shapes}
        </svg>
    }
    .into_any()
}

/// The laser focus test with the settings of the page: the board's offsets when read
fn laser_plan(ctx: Ctx) -> Result<LaserPlan, String> {
    let m = ctx.laser_machine().ok_or_else(|| t!("The configuration is not complete."))?;
    laser_tests::plan(&m, &ctx.laser_setup(), &ctx.laser_offsets())
}

/// The laser power test with the settings of the page: the board's offsets when read
fn laser_power_plan(ctx: Ctx) -> Result<LaserPlan, String> {
    let m = ctx.laser_machine().ok_or_else(|| t!("The configuration is not complete."))?;
    laser_tests::power_plan(&m, &ctx.laser_power_setup(), &ctx.laser_offsets())
}

/// What a laser test burns, to draw it (see [Drawing]): its plan when it can be burned, else
/// `preview`'s (without the checks of the reach of the laser and of the nozzle)
fn laser_drawing(
    ctx: Ctx,
    plan: Memo<Result<LaserPlan, String>>,
    unit: &str,
    preview: impl FnOnce(&LaserMachine, &LaserOffsets) -> Result<LaserPlan, String>,
) -> Drawing {
    if let Some(d) = plan.with(|p| p.as_ref().ok().map(|p| (p.parts.clone(), result_values(&p.results, unit)))) {
        return Ok(d);
    }
    let m = ctx.laser_machine().ok_or_else(|| t!("The configuration is not complete."))?;
    let p = preview(&m, &ctx.laser_offsets())?;
    Ok((p.parts, result_values(&p.results, unit)))
}

/// Burns a laser test (`id`, `name` on the console) after reading the board's settings (its
/// offsets), unless its firmware lacks what the test sets: `plan` generates it with them (the
/// settings taken when asked). `done`: what to do then. `then` runs when it starts
fn print_laser(
    ctx: Ctx,
    id: &'static str,
    name: String,
    done: String,
    note: Note,
    plan: impl FnOnce(&LaserMachine, &LaserOffsets) -> Result<LaserPlan, String> + 'static,
    then: impl FnOnce() + 'static,
) {
    let Some((m, config)) = untrack(|| Some((ctx.laser_machine()?, ctx.laser_config()))) else { return };
    let texts = PrintTexts { name, done, cancelled: t!("Cancelled: the laser is off.") };
    run_print(ctx, id, texts, note, then, move || async move {
        let report = read_board(ctx).await?;
        laser_tests::check_board(&m, &report)?;
        plan(&m, &config.with_report(&report)).map(|p| (p.commands(), p.cancel_commands()))
    });
}

/// A time: seconds up to a minute and a half, minutes from there
fn duration(s: f64) -> String {
    match s < 90.0 {
        true => format!("{} s", (s / 5.0).round().max(1.0) * 5.0),
        false => format!("{} min", minutes(s)),
    }
}

/// The laser focus test (`with-laser-or-spindle`): a row of cuts at Z offsets from the surface of
/// the material, at the origin or at the center of the bed; the best one corrects the height of
/// the tool
#[component]
fn LaserSection(ctx: Ctx, #[prop(into)] number: Signal<usize>) -> impl IntoView {
    let studio = ctx.studio;
    let id = LASER_FOCUS_ID;
    let note: Note = RwSignal::new(None);
    let best = RwSignal::new(None::<usize>);
    let setup = move || ctx.laser_setup();
    let machine = move || ctx.laser_machine();
    let plan = Memo::new(move |_| laser_plan(ctx));
    let this_printing = move || ctx.printing_id(id);
    let print = move || {
        let setup = ctx.laser_setup();
        print_laser(
            ctx,
            id,
            t!("Laser focus height"),
            t!("Done. Look at the cuts closely (a magnifier helps) and pick the thinnest, sharpest one below."),
            note,
            move |m, offsets| laser_tests::plan(m, &setup, offsets),
            move || best.set(None),
        )
    };
    let download = move || {
        if let Ok(p) = plan.get_untracked() {
            glue::download_text(&laser_tests::file_name(), &p.gcode);
        }
    };
    let drawing = Memo::new(move |_| laser_drawing(ctx, plan, "mm", |m, offsets| laser_tests::preview(m, &ctx.laser_setup(), offsets)));
    publish(ctx, preview_key(id, false), id, move || t!("Laser focus height"), move || drawing.get().ok());
    let field = move |name: &'static str, label: String, unit: &'static str, step: &'static str, get: fn(&LaserSetup) -> f64, set: fn(&mut LaserSetup, f64)| {
        number_field(format!("tests-{id}-{name}"), label, unit.to_string(), step, move || get(&ctx.laser_setup()), move |v| {
            ctx.update_laser(|s| set(s, v));
            best.set(None);
        })
    };
    // The offset the test corrects, and its value now: the board's, or the configuration's
    let corrects = move || {
        let m = machine()?;
        let which = m.height_offset();
        let value = ctx.laser_offsets().height(which).map(gcode_number).unwrap_or_else(|| "?".to_string());
        let from = match ctx.report.with(Option::is_some) {
            true => t!("the board"),
            false => t!("the configuration"),
        };
        Some(t!("The best cut corrects {offset}: {value} mm now, from {from}.", offset = which.label(), value = value, from = from))
    };
    let summary = move || {
        plan.with(|p| match p {
            Ok(p) => view! {
                <p class="small">
                    {t!(
                        "About {time} of cutting, the homing apart: {count} cuts with the focus from Z{low} to Z{high}, the surface of the material at Z{surface}.",
                        time = duration(p.time_s),
                        count = p.results.len(),
                        low = gcode_number(p.z[0]),
                        high = gcode_number(p.z[1]),
                        surface = gcode_number(ctx.laser_setup().thickness)
                    )}
                </p>
            }
            .into_any(),
            Err(e) => view! { <p class="field-error small">{e.clone()}</p> }.into_any(),
        })
    };
    let outcome = move |value: f64| Some(laser_tests::outcome(&machine()?, &setup(), value, &ctx.laser_offsets()));
    let values = move || setup().series.values().into_iter().map(|v| format!("{} mm", gcode_number(v))).collect::<Vec<_>>().join(", ");

    view! {
        <TestPanel
            ctx=ctx
            id=id
            title=Signal::derive(move || format!("{}. {}", number.get(), t!("Laser focus height")))
            single=Signal::derive(|| None)
            row=eye_state(drawing)
        >
            <p class="muted small intro">
                {t!("Short cuts burned at the same power and speed, each with the focus at an offset from the surface of the material, counted from the front left one (a square in front of it); the one at the current height (offset 0) has a dash beyond it. The best one is the thinnest and sharpest line: its offset corrects the height of the tool, so that the G-code Z is the height of the focus. Lay a flat sheet (scrap plywood, cardboard) where the cuts go and give its thickness.")}
            </p>
            {laser_warning(false)}
            {move || machine().and_then(|m| m.tool).map(|tool| view! {
                <p class="small muted">
                    {t!("On this printer the laser is T{tool}: the test selects it after the homing (the G-code positions are those of its focus, shifted by its offset M218) and the nozzle again at the end. Its X and Y offset must be right first.", tool = tool)}
                </p>
            })}
            {laser_zone_picker(id, this_printing, move || setup().zone, move |zone| ctx.update_laser(|s| s.zone = zone))}
            <div class="tests-fields">
                {field("start", t!("From"), "mm", "0.1", |s| s.series.start, |s, v| s.series.start = v)}
                {field("step", t!("Step"), "mm", "0.1", |s| s.series.step, |s, v| s.series.step = v)}
                {field("count", t!("Results"), "", "1", |s| s.series.count as f64, |s, v| s.series.count = v.round().clamp(0.0, 99.0) as usize)}
                {field("thickness", t!("Thickness of the material"), "mm", "0.1", |s| s.thickness, |s, v| s.thickness = v)}
                {field("power", t!("Laser power"), "%", "5", |s| s.power, |s, v| s.power = v)}
                {field("speed", t!("Cutting speed"), "mm/s", "5", |s| s.speed, |s, v| s.speed = v)}
                {field("length", t!("Length of the cuts"), "mm", "1", |s| s.length, |s, v| s.length = v)}
                {field("spacing", t!("Distance between the cuts"), "mm", "0.5", |s| s.spacing, |s, v| s.spacing = v)}
                {field("travel", t!("Travel speed"), "mm/s", "10", |s| s.travel, |s, v| s.travel = v)}
            </div>
            <p class="small">
                <span class="muted">{t!("Z offset")}": "</span>
                {values}
            </p>
            <p class="small">{corrects}</p>
            {summary}
            {move || {
                let m = machine()?;
                plan.with(|p| p.as_ref().ok().map(|p| laser_preview(&m, p)))
            }}
            {test_actions(ctx, id, t!("Burn the cuts"), plan, this_printing, print, download, move || {
                ctx.reset_laser();
                best.set(None);
            })}
            {print_progress(studio, move |p| p.tag == id)}
            {note_view(note)}
            {best_result(ctx, id, best, move || setup().series.values(), || "mm", outcome)}
            {changed_hint(ctx)}
            {connect_hint(studio, true)}
        </TestPanel>
    }
}

/// The laser focus test seen from above (the front at the bottom): where the cuts go on the bed
/// (and where the laser reaches, when it does not reach all of it), and the cuts close up, each with
/// its offset, the first one marked with its square, the one at 0 with its dash
fn laser_preview(m: &LaserMachine, plan: &LaserPlan) -> AnyView {
    let n = |v: f64| format!("{:.2}", v);
    // The bed
    let (x0, y1) = (m.bed_min[0], m.bed_max[1]);
    let (w, h) = ((m.bed_max[0] - m.bed_min[0]).max(1.0), (m.bed_max[1] - m.bed_min[1]).max(1.0));
    let sx = move |x: f64| x - x0;
    let sy = move |y: f64| y1 - y;
    let [mark_lo, mark_hi] = plan.marker;
    let last = plan.results.last().map_or(mark_hi[0], |r| r.max[0]);
    let top = plan.dash.map_or_else(|| plan.results.first().map_or(mark_hi[1], |r| r.max[1]), |d| d[1][1]);
    let block = [[mark_lo[0], mark_lo[1]], [last + (mark_hi[0] - mark_lo[0]) / 2.0, top]];
    let [r0, r1] = plan.reach;
    let reach = (r0[0] > m.bed_min[0] + 1e-6 || r0[1] > m.bed_min[1] + 1e-6 || r1[0] < m.bed_max[0] - 1e-6 || r1[1] < m.bed_max[1] - 1e-6).then(|| {
        view! { <rect class="tests-reach" x=n(sx(r0[0])) y=n(sy(r1[1])) width=n(r1[0] - r0[0]) height=n(r1[1] - r0[1])></rect> }
    });
    let bed = view! {
        <svg class="tests-preview tests-preview-bed" viewBox=format!("0 0 {} {}", n(w), n(h)) role="img" aria-label=t!("Where the cuts go on the bed, seen from above")>
            <rect class="tests-bed" x="0" y="0" width=n(w) height=n(h)></rect>
            {reach}
            <rect
                class="tests-result tests-first"
                x=n(sx(block[0][0]))
                y=n(sy(block[1][1]))
                width=n((block[1][0] - block[0][0]).max(1.0))
                height=n((block[1][1] - block[0][1]).max(1.0))
            ></rect>
        </svg>
    };
    // The cuts close up, the offsets above them (upright)
    let spacing = match plan.results.as_slice() {
        [a, b, ..] => (b.min[0] - a.min[0]).abs(),
        _ => 5.0,
    };
    let font = (spacing * 0.7).clamp(1.0, 3.0);
    let pad = 3.0;
    let labels = font * 3.2;
    let (bx0, by0) = (block[0][0] - pad, block[0][1] - pad);
    let by1 = block[1][1] + labels + pad;
    let (bw, bh) = (block[1][0] + pad - bx0, by1 - by0);
    let cx = move |x: f64| x - bx0;
    let cy = move |y: f64| by1 - y;
    let line = move |a: [f64; 2], b: [f64; 2], first: bool| {
        view! { <line class=if first { "tests-cut tests-first" } else { "tests-cut" } x1=n(cx(a[0])) y1=n(cy(a[1])) x2=n(cx(b[0])) y2=n(cy(b[1]))></line> }
    };
    // A cut: a line; a square (the power test): its outline
    let mark = move |a: [f64; 2], b: [f64; 2], first: bool| match (b[0] - a[0]).abs() > 1e-6 && (b[1] - a[1]).abs() > 1e-6 {
        true => view! {
            <rect
                class=if first { "tests-cut tests-first" } else { "tests-cut" }
                x=n(cx(a[0]))
                y=n(cy(b[1]))
                width=n(b[0] - a[0])
                height=n(b[1] - a[1])
            ></rect>
        }
        .into_any(),
        false => line(a, b, first).into_any(),
    };
    let cuts = plan
        .results
        .iter()
        .map(|r| {
            let (x, y) = (cx(r.min[0]), cy(top) - font * 0.6);
            view! {
                <g>
                    {mark(r.min, r.max, r.index == 0)}
                    <text class="tests-label" x=n(x) y=n(y) font-size=n(font) dominant-baseline="middle" transform=format!("rotate(-90 {} {})", n(x), n(y))>
                        {gcode_number(r.value)}
                    </text>
                </g>
            }
        })
        .collect_view();
    let dash = plan.dash.map(|[a, b]| line(a, b, false));
    let detail = view! {
        <svg class="tests-preview tests-preview-cuts" viewBox=format!("0 0 {} {}", n(bw), n(bh)) role="img" aria-label=t!("The cuts close up, each with its offset")>
            <rect class="tests-bed" x="0" y="0" width=n(bw) height=n(bh)></rect>
            <rect class="tests-mark" x=n(cx(mark_lo[0])) y=n(cy(mark_hi[1])) width=n(mark_hi[0] - mark_lo[0]) height=n(mark_hi[1] - mark_lo[1])></rect>
            {cuts}
            {dash}
        </svg>
    };
    view! { <div class="tests-laser-previews">{bed}{detail}</div> }.into_any()
}

/// The laser power test (`with-laser-or-spindle`): a row of squares with the focus on the surface
/// of the material, each at a power; the best one is the power of the CAM at that speed
#[component]
fn LaserPowerSection(ctx: Ctx, #[prop(into)] number: Signal<usize>) -> impl IntoView {
    let studio = ctx.studio;
    let id = LASER_POWER_ID;
    let note: Note = RwSignal::new(None);
    let best = RwSignal::new(None::<usize>);
    let setup = move || ctx.laser_power_setup();
    let machine = move || ctx.laser_machine();
    let plan = Memo::new(move |_| laser_power_plan(ctx));
    let this_printing = move || ctx.printing_id(id);
    let print = move || {
        let setup = ctx.laser_power_setup();
        print_laser(
            ctx,
            id,
            t!("Laser power"),
            t!("Done. Pick the best square below: the first one that fell out, to cut through; the one with the mark wanted, to engrave."),
            note,
            move |m, offsets| laser_tests::power_plan(m, &setup, offsets),
            move || best.set(None),
        )
    };
    let download = move || {
        if let Ok(p) = plan.get_untracked() {
            glue::download_text(&laser_tests::power_file_name(), &p.gcode);
        }
    };
    let drawing = Memo::new(move |_| laser_drawing(ctx, plan, "%", |m, offsets| laser_tests::power_preview(m, &ctx.laser_power_setup(), offsets)));
    publish(ctx, preview_key(id, false), id, move || t!("Laser power"), move || drawing.get().ok());
    let field = move |name: &'static str, label: String, unit: &'static str, step: &'static str, get: fn(&LaserPowerSetup) -> f64, set: fn(&mut LaserPowerSetup, f64)| {
        number_field(format!("tests-{id}-{name}"), label, unit.to_string(), step, move || get(&ctx.laser_power_setup()), move |v| {
            ctx.update_laser_power(|s| set(s, v));
            best.set(None);
        })
    };
    let summary = move || {
        plan.with(|p| match p {
            Ok(p) => view! {
                <p class="small">
                    {t!(
                        "About {time} of burning, the homing apart: {count} squares with the focus on the surface of the material, at Z{surface}.",
                        time = duration(p.time_s),
                        count = p.results.len(),
                        surface = gcode_number(ctx.laser_power_setup().thickness)
                    )}
                </p>
            }
            .into_any(),
            Err(e) => view! { <p class="field-error small">{e.clone()}</p> }.into_any(),
        })
    };
    let outcome = move |value: f64| Some(laser_tests::power_outcome(&setup(), value));
    let values = move || setup().series.values().into_iter().map(|v| format!("{} %", gcode_number(v))).collect::<Vec<_>>().join(", ");

    view! {
        <TestPanel
            ctx=ctx
            id=id
            title=Signal::derive(move || format!("{}. {}", number.get(), t!("Laser power")))
            single=Signal::derive(|| None)
            row=eye_state(drawing)
        >
            <p class="muted small intro">
                {t!("Small squares burned at the same speed with the focus on the surface of the material, each at a power, counted from the front left one (a square in front of it). To cut, the first square that falls out of the sheet; to engrave, the one with the mark wanted: its power, at this speed, is the one of the CAM. Run the laser focus height test first, lay a flat sheet where the squares go and give its thickness.")}
            </p>
            {laser_warning(false)}
            {laser_zone_picker(id, this_printing, move || setup().zone, move |zone| ctx.update_laser_power(|s| s.zone = zone))}
            <div class="tests-fields">
                {field("start", t!("From"), "%", "5", |s| s.series.start, |s, v| s.series.start = v)}
                {field("step", t!("Step"), "%", "5", |s| s.series.step, |s, v| s.series.step = v)}
                {field("count", t!("Results"), "", "1", |s| s.series.count as f64, |s, v| s.series.count = v.round().clamp(0.0, 99.0) as usize)}
                {field("thickness", t!("Thickness of the material"), "mm", "0.1", |s| s.thickness, |s, v| s.thickness = v)}
                {field("speed", t!("Cutting speed"), "mm/s", "5", |s| s.speed, |s, v| s.speed = v)}
                {field("size", t!("Side of the squares"), "mm", "1", |s| s.size, |s, v| s.size = v)}
                {field("spacing", t!("Distance between the squares"), "mm", "0.5", |s| s.spacing, |s, v| s.spacing = v)}
                {field("travel", t!("Travel speed"), "mm/s", "10", |s| s.travel, |s, v| s.travel = v)}
            </div>
            <p class="small">
                <span class="muted">{t!("Power")}": "</span>
                {values}
            </p>
            {summary}
            {move || {
                let m = machine()?;
                plan.with(|p| p.as_ref().ok().map(|p| laser_preview(&m, p)))
            }}
            {test_actions(ctx, id, t!("Burn the squares"), plan, this_printing, print, download, move || {
                ctx.reset_laser_power();
                best.set(None);
            })}
            {print_progress(studio, move |p| p.tag == id)}
            {note_view(note)}
            {best_result(ctx, id, best, move || setup().series.values(), || "%", outcome)}
            {connect_hint(studio, true)}
        </TestPanel>
    }
}

/// The laser cut test on a print with the settings of the page (`single`: its single result): the
/// board's settings and offsets when read
fn cut_plan(ctx: Ctx, single: bool) -> Result<Plan, String> {
    let m = ctx.machine().ok_or_else(|| t!("The configuration is not complete."))?;
    let lm = ctx.laser_machine().ok_or_else(|| t!("The configuration is not complete."))?;
    print_cut::plan(&m, &ctx.common(), &lm, &ctx.laser_offsets(), &ctx.cut_setup(), &ctx.restore(), single)
}

/// What the laser cut test on a print makes, to draw it (see [Drawing]): its plan when it can be
/// printed, else its preview
fn cut_drawing(ctx: Ctx, plan: Memo<Result<Plan, String>>, single: bool) -> Drawing {
    if let Some(d) = plan.with(|p| p.as_ref().ok().map(|p| (p.parts.clone(), result_values(&p.results, "%")))) {
        return Ok(d);
    }
    let m = ctx.machine().ok_or_else(|| t!("The configuration is not complete."))?;
    let lm = ctx.laser_machine().ok_or_else(|| t!("The configuration is not complete."))?;
    let p = print_cut::preview(&m, &ctx.common(), &lm, &ctx.laser_offsets(), &ctx.cut_setup(), &ctx.restore(), single)?;
    Ok((p.parts, result_values(&p.results, "%")))
}

/// Prints the laser cut test on a print (`single`: its single result) after reading the board's
/// settings, unless its firmware lacks what the print takes (the features of the test profile, the
/// laser tool). `then` runs when it starts
fn print_cut_test(ctx: Ctx, single: bool, note: Note, then: impl FnOnce() + 'static) {
    let job = untrack(|| Some((ctx.machine()?, ctx.laser_machine()?, ctx.common(), ctx.cut_setup(), ctx.config(), ctx.laser_config())));
    let Some((m, lm, common, setup, config, offsets)) = job else { return };
    let texts = PrintTexts {
        name: match single {
            true => t!("{test}: validation", test = t!("Laser cut on a print")),
            false => t!("Laser cut on a print"),
        },
        done: t!("Done. Let it cool down and look how deep each cut went (how many layers it cut through): pick the result that cut the layers wanted below."),
        cancelled: t!("Cancelled: the heaters and the laser are off and the settings restored."),
    };
    run_print(ctx, PRINT_CUT_ID, texts, note, then, move || async move {
        let report = read_board(ctx).await?;
        let board = Restore::board(&report);
        let check = print_tests::check_board(&m, &common, TestKind::Flow, false, &board);
        if !check.errors.is_empty() {
            return Err(check.errors.join(" "));
        }
        laser_tests::check_board(&lm, &report)?;
        let (m, common) = print_tests::on_board(&m, &common, &board);
        print_cut::plan(&m, &common, &lm, &offsets.with_report(&report), &setup, &config.with_report(&report), single)
            .map(|p| (p.commands(), p.cancel_commands()))
    });
}

/// The laser cut test on a print (a 3D printer with a laser): rectangles printed a few layers high,
/// a circle and two diameters cut on each at a power; the best one cuts only the layers wanted
#[component]
fn PrintCutSection(ctx: Ctx, number: usize) -> impl IntoView {
    let studio = ctx.studio;
    let id = PRINT_CUT_ID;
    let note: Note = RwSignal::new(None);
    let single_note: Note = RwSignal::new(None);
    clear_on_profile_change(ctx, note);
    clear_on_profile_change(ctx, single_note);
    let best = RwSignal::new(None::<usize>);
    let setup = move || ctx.cut_setup();
    let plan = Memo::new(move |_| cut_plan(ctx, false));
    let single_plan = Memo::new(move |_| cut_plan(ctx, true));
    let this_printing = move || ctx.printing_id(id);
    let download = move |single: bool| {
        let plan = if single { single_plan } else { plan };
        if let Ok(p) = plan.get_untracked() {
            glue::download_text(&print_cut::file_name(single), &p.gcode);
        }
    };
    let row = Memo::new(move |_| cut_drawing(ctx, plan, false));
    let single = Memo::new(move |_| cut_drawing(ctx, single_plan, true));
    publish(ctx, preview_key(id, false), id, move || t!("Laser cut on a print"), move || row.get().ok());
    publish(ctx, preview_key(id, true), id, move || t!("{test}: validation", test = t!("Laser cut on a print")), move || single.get().ok());
    let field = move |name: &'static str, label: String, unit: &'static str, step: &'static str, get: fn(&CutSetup) -> f64, set: fn(&mut CutSetup, f64)| {
        number_field(format!("tests-{id}-{name}"), label, unit.to_string(), step, move || get(&ctx.cut_setup()), move |v| {
            ctx.update_cut(|s| set(s, v));
            best.set(None);
        })
    };
    let outcome = move |value: f64| Some(print_cut::outcome(&ctx.common(), &setup(), value));
    let values = move || setup().series.values().into_iter().map(|v| format!("{} %", gcode_number(v))).collect::<Vec<_>>().join(", ");

    view! {
        <TestPanel
            ctx=ctx
            id=id
            title=Signal::derive(move || format!("{number}. {}", t!("Laser cut on a print")))
            single=eye_state(single)
            row=eye_state(row)
        >
            <p class="muted small intro">
                {t!("Rectangles printed a few layers high (solid: zig-zag lines, not concentric), then the laser cuts on each a circle with two orthogonal diameters, its focus on the top of the print, each rectangle at a power, counted from the front left one (a tab in front of it). How deep each cut goes, how many layers it cuts through, shows the power that cuts only the layers wanted: one, or several. The hot-end and the fan are turned off before the laser cuts. Run the laser focus height test first: the G-code Z must be the height of the focus.")}
            </p>
            {laser_warning(true)}
            {move || ctx.laser_machine().and_then(|m| m.tool).map(|tool| view! {
                <p class="small muted">
                    {t!("On this printer the laser is T{tool}: the test selects it after the print (the G-code positions are those of its focus, shifted by its offset M218) and the nozzle again at the end. Its X and Y offset must be right first.", tool = tool)}
                </p>
            })}
            <div class="tests-fields">
                {field("start", t!("From"), "%", "5", |s| s.series.start, |s, v| s.series.start = v)}
                {field("step", t!("Step"), "%", "5", |s| s.series.step, |s, v| s.series.step = v)}
                {field("count", t!("Results"), "", "1", |s| s.series.count as f64, |s, v| s.series.count = v.round().clamp(0.0, 99.0) as usize)}
                {field("layers", t!("Layers of the rectangles"), "", "1", |s| s.layers as f64, |s, v| s.layers = v.round().clamp(0.0, 999.0) as usize)}
                {field("speed", t!("Cutting speed"), "mm/s", "1", |s| s.speed, |s, v| s.speed = v)}
            </div>
            <p class="small">
                <span class="muted">{t!("Power")}": "</span>
                {values}
            </p>
            {move || plan.with(summary_view)}
            {move || {
                let m = ctx.machine()?;
                plan.with(|p| p.as_ref().ok().map(|p| preview(&m, p, t!("Laser cut on a print"), false)))
            }}
            {test_actions(ctx, id, t!("Print and cut"), plan, this_printing, move || print_cut_test(ctx, false, note, move || best.set(None)), move || download(false), move || {
                ctx.reset_cut();
                best.set(None);
            })}
            {print_progress(studio, move |p| p.tag == id)}
            {note_view(note)}
            {best_result(ctx, id, best, move || setup().series.values(), || "%", outcome)}
            <div class="tests-validation" id=format!("tests-{id}-validation")>
                <h3>{t!("Validation: a single result")}</h3>
                <p class="small muted">
                    {t!("Prints one rectangle and cuts it at the power picked, to check that it cuts only the layers wanted.")}
                </p>
                <div class="tests-fields">
                    {field("power", t!("Power"), "%", "1", |s| s.power, |s, v| s.power = v)}
                </div>
                {move || single_plan.with(summary_view)}
                <div class="row-actions">
                    {print_button(ctx, format!("tests-{id}-validate"), t!("Print one result"), move || plan_error(single_plan), move || print_cut_test(ctx, true, single_note, || ()))}
                    {download_button(single_plan, move || download(true))}
                </div>
                {note_view(single_note)}
            </div>
            {connect_hint(studio, false)}
        </TestPanel>
    }
}
