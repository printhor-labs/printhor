//! The pages that drive the machine (Verify and adjust, Calibration tests): the commands they
//! share ([powered], [with_save], [save]), and their safety bar ([SafetyBar]): the state, the STOP
//! (and the Esc key), the Connect button, Resume (`M999`) when the board is halted, and the head
//! buttons, park, home and Z up and down 10 mm (Z without the homing too: the position taken as the
//! one it reports). Each head button runs as a task of the console (see
//! [crate::console::Console::task]): the page waits for it, and it waits for the page (`blocked`)

use leptos::prelude::*;
use leptos::task::spawn_local;
use studio_core::verify;

use crate::app::{Studio, use_studio};
use crate::console::{self, SHORT_TIMEOUT_MS};
use crate::pages::tip;

/// Long enough for a homing (and the park after it)
const HOMING_MS: u32 = 180_000;

/// A Z move of 10 mm at 5 mm/s, or the park
const MOVE_MS: u32 = 60_000;

/// The Z jog of the head bar (mm)
const JOG_Z: f64 = 10.0;

/// The commands of an action that moves or heats: the power supply on first (`M80`, nothing when
/// on already), on a machine that switches it (PS-ON)
pub(crate) fn powered(studio: Studio, commands: Vec<String>) -> Vec<String> {
    match studio.has_feature("with-ps-on") {
        true => std::iter::once("M80".to_string()).chain(commands).collect(),
        false => commands,
    }
}

/// The commands of settings applied on the board, then `M500` on a board with an EEPROM: kept
/// after a reboot
pub(crate) fn with_save(studio: Studio, mut commands: Vec<String>) -> Vec<String> {
    if studio.has_feature("with-eeprom") {
        commands.push("M500".into());
    }
    commands
}

/// Saves the settings of the board (`M500`): what to say then
pub(crate) async fn save(studio: Studio) -> Result<String, String> {
    console::send_all(studio, &["M500".into()], SHORT_TIMEOUT_MS).await.map(|_| t!("Saved on the board (M500)."))
}

/// Whether the board reported it is homed
fn homed(studio: Studio) -> bool {
    studio.console.homed.get() == Some(true)
}

/// Runs a head action as the task of the console (`label`), its comment in the log first; a
/// failure is notified. Then the board tells whether it is homed (`M114 H`)
fn run<F, Fut>(studio: Studio, label: String, purpose: String, then: Option<Callback<()>>, f: F)
where
    F: FnOnce() -> Fut + 'static,
    Fut: std::future::Future<Output = Result<(), String>> + 'static,
{
    let console = studio.console;
    if console.task.get_untracked().is_some() {
        return;
    }
    console::comment(studio, t!("Head \u{203a} {action}: {purpose}", action = label.clone(), purpose = purpose));
    console.task.set(Some(label));
    spawn_local(async move {
        let result = f().await;
        let _ = console::request(studio, verify::HOMED_REPORT, SHORT_TIMEOUT_MS).await;
        console.task.set(None);
        match result {
            Ok(()) => {
                if let Some(then) = then {
                    then.run(());
                }
            }
            // A STOP said it already
            Err(e) if console.halted.get_untracked() => console::comment(studio, e),
            Err(e) => studio.notify(e),
        }
    });
}

/// Why a head button can not be used now, if it can not: not connected, halted, a task of the
/// console, or what the page says (`blocked`)
fn head_blocked(studio: Studio, blocked: Signal<Option<String>>) -> Option<String> {
    let console = studio.console;
    console.closed_reason().or_else(|| console.halted_reason()).or_else(|| console.busy_reason()).or_else(|| blocked.get())
}

/// Resume (`M999`) when the board is halted: out of the alarm mode, then whether it is still
/// homed. `id`: its element id
#[component]
pub fn ResumeButton(id: String) -> impl IntoView {
    let studio = use_studio();
    let running = RwSignal::new(false);
    let resume = move |_| {
        running.set(true);
        spawn_local(async move {
            if let Err(e) = console::resume(studio).await {
                studio.notify(e);
            }
            running.set(false);
        });
    };
    view! {
        <button
            class="btn btn-small"
            id=id
            prop:disabled=move || running.get() || !studio.console.is_open()
            title=move || {
                let why = studio.console.closed_reason().or_else(|| running.get().then(|| t!("Wait: M999 was sent.")));
                tip(&t!("Leave the alarm mode (M999) after checking the machine: then home again"), why)
            }
            on:click=resume
        >
            {t!("Resume (M999)")}
        </button>
    }
}

/// The head buttons: park (homed), home, Z up and down 10 mm. `prefix`: of their element ids
/// (`<prefix>-head-park`, `-home`, `-z-up`, `-z-down`);
/// `blocked`: why the page can not take them now (it runs something); `on_homed`: after a homing
#[component]
pub fn HeadButtons(prefix: &'static str, #[prop(into)] blocked: Signal<Option<String>>, #[prop(optional_no_strip)] on_homed: Option<Callback<()>>) -> impl IntoView {
    let studio = use_studio();
    let why = move || head_blocked(studio, blocked);
    let home = move |_| {
        run(studio, t!("Homing (G28)"), t!("every axis to its end-stop"), on_homed, move || async move {
            console::send_all(studio, &powered(studio, vec!["G28".into(), "M400".into()]), HOMING_MS).await.map(|_| ())
        });
    };
    let park = move |_| {
        let at = studio.with_resolved(|r| r.geometry_layout().travel_min());
        run(studio, t!("Parking"), t!("Z up {lift} mm, then to the start of the travel", lift = studio_core::settings::gcode_number(verify::PARK_LIFT)), None, move || async move {
            let at = at.ok_or_else(|| t!("No geometry"))?;
            console::send_all(studio, &powered(studio, verify::park([at[0], at[1]])), MOVE_MS).await.map(|_| ())
        });
    };
    let jog = move |mm: f64| {
        let label = match mm > 0.0 {
            true => t!("Z up {mm} mm", mm = studio_core::settings::gcode_number(mm)),
            false => t!("Z down {mm} mm", mm = studio_core::settings::gcode_number(-mm)),
        };
        let homed = homed(studio);
        let purpose = match homed {
            true => t!("relative, within the travel"),
            false => t!("not homed: from where it is"),
        };
        run(studio, label, purpose, None, move || async move {
            // Not homed: the position may not be known (nothing moves then), the Z it reports is
            // taken as the current one
            let set_z = match homed {
                true => None,
                false => {
                    let lines = console::send_all(studio, &["M114".to_string()], SHORT_TIMEOUT_MS).await?;
                    Some(verify::parse_m114(&lines)[2].unwrap_or(0.0))
                }
            };
            console::send_all(studio, &powered(studio, verify::z_jog(mm, set_z)), MOVE_MS).await.map(|_| ())
        });
    };
    let park_why = move || why().or_else(|| (!homed(studio)).then(|| t!("Not homed: the position of X and Y is not known. Home first.")));
    let down_title = move || {
        let what = match homed(studio) {
            true => t!("Z down 10 mm (G91 G1 Z-10): not below the end of its travel"),
            false => t!("Z down 10 mm (G91 G1 Z-10). Not homed: nothing stops it at the bed, watch the nozzle"),
        };
        tip(&what, why())
    };
    view! {
        <div class="head-buttons" role="group" aria-label=t!("Head")>
            <button
                class="btn btn-small"
                id=format!("{prefix}-head-park")
                prop:disabled=move || park_why().is_some()
                title=move || tip(&t!("Park: Z up 10 mm, then X and Y to the start of the travel (where G28 parks)"), park_why())
                on:click=park
            >
                {t!("Park")}
            </button>
            <button
                class="btn btn-small"
                id=format!("{prefix}-head-home")
                prop:disabled=move || why().is_some()
                title=move || tip(&t!("Home every axis (G28)"), why())
                on:click=home
            >
                {t!("Home")}
            </button>
            <button
                class="btn btn-small"
                id=format!("{prefix}-head-z-up")
                prop:disabled=move || why().is_some()
                title=move || tip(&t!("Z up 10 mm (G91 G1 Z10), also without the homing"), why())
                on:click=move |_| jog(JOG_Z)
            >
                {"Z +10"}
            </button>
            <button
                class="btn btn-small"
                id=format!("{prefix}-head-z-down")
                prop:disabled=move || why().is_some()
                title=down_title
                on:click=move |_| jog(-JOG_Z)
            >
                {"Z \u{2212}10"}
            </button>
        </div>
    }
}

/// The emergency stop of the safety bar (its STOP, the Esc key): `M112` past the queue
/// ([console::emergency_stop]) when connected; `then` first: what the page forgets at once
fn emergency_stop(studio: Studio, then: Option<Callback<()>>) {
    if !studio.console.is_open() {
        return;
    }
    if let Some(then) = then {
        then.run(());
    }
    spawn_local(async move {
        let _ = console::emergency_stop(studio).await;
    });
}

/// The Esc key as `stop` while the component that calls it is shown
pub fn use_esc_stop(stop: impl Fn() + 'static) {
    let keys = window_event_listener(leptos::ev::keydown, move |ev| {
        if ev.key() == "Escape" {
            stop();
        }
    });
    on_cleanup(move || keys.remove());
}

/// The STOP button: [emergency_stop] (`on_stop` first). `id`: its element id
#[component]
pub fn StopButton(id: String, #[prop(optional_no_strip)] on_stop: Option<Callback<()>>) -> impl IntoView {
    let studio = use_studio();
    view! {
        <button
            class="btn btn-stop"
            id=id
            prop:disabled=move || !studio.console.is_open()
            title=move || tip(&t!("Emergency stop (Esc): motion, heaters, fans and tool off, motors released"), studio.console.closed_reason())
            on:click=move |_| emergency_stop(studio, on_stop)
        >
            {t!("STOP")}
        </button>
    }
}

/// Connects when there is no connection (asks for the port), disconnects when there is (not while
/// printing). `id`: its element id; `on_disconnect`: what the page forgets then
#[component]
pub fn ConnectToggle(id: String, #[prop(optional_no_strip)] on_disconnect: Option<Callback<()>>) -> impl IntoView {
    let studio = use_studio();
    let console = studio.console;
    view! {
        <button
            class="btn btn-disconnect"
            id=id
            class:btn-connect=move || !console.is_open()
            prop:disabled=move || console.link.with(|l| matches!(l, console::Link::Opening)) || console.printing.with(Option::is_some)
            title=move || {
                let what = match console.is_open() {
                    true => t!("Close the connection to the board (the machine keeps its state)"),
                    false => t!("Connect to the board (USB)"),
                };
                tip(&what, console.opening_reason().or_else(|| console.printing_reason()))
            }
            on:click=move |_| {
                if console.is_open() {
                    if let Some(f) = on_disconnect {
                        f.run(());
                    }
                    console::disconnect(studio);
                } else {
                    console::connect(studio, false);
                }
            }
        >
            {move || match console.link.get() {
                console::Link::Open(_) => t!("Disconnect"),
                console::Link::Opening => t!("Connecting…"),
                _ => t!("Connect"),
            }}
        </button>
    }
}

/// The safety bar of the pages that drive the machine, always in sight in their head: the state
/// (halted, with Resume; what the page runs, with its Cancel; a print, with its Cancel; not
/// connected; a task of the console; ready), the STOP (and the Esc key), the connection and the
/// head buttons. `prefix`: of the element ids (`<prefix>-stop`, `-disconnect`, `-resume`,
/// `-cancel`, `-head-*`); `running`: what the page runs, and whether it can be cancelled now
/// (`on_cancel`, `M410`); `ready`: added to the ready state (what the page knows of the position);
/// `on_stop`: what the page forgets at a STOP; `on_disconnect`: when disconnecting; `blocked`, `on_homed`:
/// of the [HeadButtons]
#[component]
pub fn SafetyBar(
    prefix: &'static str,
    #[prop(into)] blocked: Signal<Option<String>>,
    #[prop(optional)] running: Option<Signal<Option<(String, bool)>>>,
    #[prop(optional)] on_cancel: Option<Callback<()>>,
    #[prop(optional)] ready: Option<Signal<String>>,
    #[prop(optional)] on_stop: Option<Callback<()>>,
    #[prop(optional)] on_disconnect: Option<Callback<()>>,
    #[prop(optional)] on_homed: Option<Callback<()>>,
) -> impl IntoView {
    let studio = use_studio();
    let console = studio.console;
    use_esc_stop(move || emergency_stop(studio, on_stop));
    let status = move || {
        if console.halted.get() {
            return view! {
                <span class="field-error">
                    {t!("Stopped: everything is off and the position is lost. Check the machine, then resume and home again.")}
                </span>
                <ResumeButton id=format!("{prefix}-resume") />
            }
            .into_any();
        }
        if let Some((what, cancellable)) = running.and_then(|r| r.get()) {
            let cancel = (cancellable && on_cancel.is_some()).then(|| {
                view! {
                    <button
                        class="btn btn-small"
                        id=format!("{prefix}-cancel")
                        title=t!("Stop what runs (M410): the motion stops, also a probing; the machine stays on")
                        on:click=move |_| {
                            if let Some(f) = on_cancel {
                                f.run(());
                            }
                        }
                    >
                        {t!("Cancel")}
                    </button>
                }
            });
            return view! { <span class="verify-running">{what}</span> {cancel} }.into_any();
        }
        if let Some(p) = console.printing.get() {
            let percent = (p.sent * 100).checked_div(p.total).unwrap_or(0);
            return view! {
                <span class="verify-running">{t!("Printing {name}: {percent}%", name = p.name.clone(), percent = percent)}</span>
                <button class="btn btn-small" id=format!("{prefix}-cancel") on:click=move |_| console::cancel_print(studio)>{t!("Cancel")}</button>
            }
            .into_any();
        }
        if !console.is_open() {
            return view! { <span class="muted">{t!("Not connected")}</span> }.into_any();
        }
        if let Some(task) = console.task.get() {
            // The head bar (park, home, Z), the settings applied
            return view! { <span class="verify-running">{task}</span> }.into_any();
        }
        view! {
            <span class="muted">
                {t!("Ready. STOP (or Esc) stops everything at once.")}
                {move || ready.map(|r| r.get())}
            </span>
        }
        .into_any()
    };
    view! {
        <div class="verify-bar" role="region" aria-label=t!("Safety")>
            <div class="verify-status">{status}</div>
            <StopButton id=format!("{prefix}-stop") on_stop=on_stop />
            <ConnectToggle id=format!("{prefix}-disconnect") on_disconnect=on_disconnect />
            <HeadButtons prefix=prefix blocked=blocked on_homed=on_homed />
        </div>
    }
}
