//! A program of the SD card of the board, whole or from a line (`$L`): see [studio_core::sd_job]. The
//! machine goes over the line and waits there: Go on (`~`) is pressed by who looks at it.

use super::*;
use studio_core::sd_job::{NOT_FROM_HERE, Reason, SdFile, State, Wait, parse_list, start_commands};

const ID: &str = "sd-job";
/// A card with many files
const LIST_MS: u32 = 60_000;

/// How the job goes, and whether it is a problem
fn state_text(state: State) -> Option<(bool, String)> {
    let waits = |text: String| Some((true, t!("{what} Then press Go on (~).", what = text)));
    match state {
        State::Idle => None,
        State::Reading(line) => Some((true, t!("Reading the program up to line {line}: nothing moves.", line = line))),
        State::Waiting(Wait::Approach) => waits(t!("The tool is over the line, up: check the place, the tool and the clamps.")),
        State::Waiting(Wait::Program) => waits(t!("The program waits (M0, M1).")),
        State::Waiting(Wait::Tool(tool)) => waits(t!("Put the tool {tool} in the spindle.", tool = tool)),
        State::Waiting(Wait::Turn) => waits(t!("Turn the tool by hand, as the console says.")),
        State::Running => Some((true, t!("The job is running."))),
        State::Paused => Some((true, t!("The job is paused."))),
        State::Done => Some((true, t!("The job ended."))),
        State::Stopped(Some(line)) => Some((false, t!("The job stopped with the board reading line {line}.", line = line))),
        State::Stopped(None) => Some((false, t!("The job stopped: see the console."))),
        State::Cancelled => Some((true, t!("The job was cancelled."))),
    }
}

fn reason_text(reason: Reason) -> String {
    match reason {
        Reason::Tool(tool) => t!("It needs the tool {tool}: put it in the spindle, then send M803 S1 and M61 Q{tool} from the console.", tool = tool),
        Reason::NotHomed => not_homed(),
        Reason::Refused { code: NOT_FROM_HERE, .. } => t!("It can not begin at that line: it is not in the program, it is in a contour with the cutter compensation, or there is a probing before it."),
        Reason::Refused { line, code } => t!("Line {line} was refused (error {code}): see doc/GCODE_DIALECTS.md.", line = line, code = code),
    }
}

#[component]
pub(super) fn SdJobSection(ctx: Ctx) -> impl IntoView {
    let studio = ctx.studio;
    let note = RwSignal::new(None);
    let job = studio.console.sd_job;
    let files = RwSignal::new(None::<Vec<SdFile>>);
    let chosen = RwSignal::new(None::<String>);
    let line = RwSignal::new(1u32);
    let active = move || job.with(|j| j.is_active());
    let cnc = move || studio.console.firmware.with(|f| f.as_ref().is_some_and(|f| f.has_cnc_dialect()));
    // The firmware of the board says it: the configuration may be another one
    let line_blocked = move || {
        ctx.blocked().or_else(|| (!cnc()).then(|| t!("The firmware of the board reads the jobs without the CNC dialect: they only begin at their first line.")))
    };
    let start_blocked = move || {
        ctx.blocked()
            .or_else(|| chosen.with(Option::is_none).then(|| t!("List the files of the card and choose one first.")))
            .or_else(|| (line.get() > 1).then(line_blocked).flatten())
            .or_else(|| (line.get() > 1 && !ctx.homed.get()).then(not_homed))
    };
    // What drives the job while it runs: the rest of the page waits for it
    let job_blocked = move || {
        let console = studio.console;
        console.closed_reason().or_else(|| console.halted_reason()).or_else(|| (!active()).then(|| t!("No job of the SD card is running.")))
    };
    let go_blocked = move || {
        job_blocked().or_else(|| match job.get().state {
            State::Reading(_) => Some(t!("Wait: the program is being read.")),
            State::Paused => Some(t!("The job is paused: press Resume.")),
            _ => None,
        })
    };
    let pause_blocked = move || {
        job_blocked().or_else(|| match job.get().state {
            State::Reading(_) => Some(t!("Wait: the program is being read.")),
            State::Waiting(_) => Some(t!("The machine waits already: press Go on, or cancel the job.")),
            _ => None,
        })
    };
    let list = move |_| {
        act(ctx, at(ID, "1").doing(t!("Listing the files"), t!("the programs of the SD card")), note, move || async move {
            // A job that began before this connection
            send(studio, "M27", SHORT_TIMEOUT_MS).await?;
            let found = parse_list(&send_all(studio, &["M21".into(), "M20 L".into()], LIST_MS).await?);
            let count = found.len();
            if !chosen.with_untracked(|c| found.iter().any(|f| Some(&f.path) == c.as_ref())) {
                chosen.set(found.first().map(|f| f.path.clone()));
            }
            files.set(Some(found));
            Ok(match count {
                0 => t!("There are no programs in the card."),
                n => t!("{n} programs in the card.", n = n),
            })
        })
    };
    let start = move |_| {
        let Some(path) = chosen.get_untracked() else { return };
        let from = line.get_untracked();
        job.set(Default::default());
        act(ctx, at(ID, "3").doing(t!("Starting the job"), t!("line {line} of {file}", line = from, file = path.clone())), note, move || async move {
            send_all(studio, &powered(studio, start_commands(&path, from)), SHORT_TIMEOUT_MS).await.map(|_| String::new())
        })
    };
    // Not one of the page (see [act]): the job runs meanwhile
    let tell = move |command: &'static str| {
        spawn_local(async move {
            let failed = match send(studio, command, SHORT_TIMEOUT_MS).await {
                Ok(lines) => studio_core::console::failure(&lines),
                Err(e) => Some(e),
            };
            note.try_set(failed.map(|e| (false, explain(&e))));
        });
    };
    let go = move |_| {
        spawn_local(async move {
            match console::cycle_start(studio).await {
                Ok(()) => job.update(|j| j.state = State::Running),
                Err(e) => {
                    note.try_set(Some((false, e)));
                }
            }
        });
    };
    let paused = move || job.get().state == State::Paused;
    let waiting = move || matches!(job.get().state, State::Waiting(_));
    let body = view! {
        {step("1", t!("Choose the program."), view! {
            <div class="row-actions">
                <button class="btn" id="sd-job-list" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=list>{t!("List the files (M20)")}</button>
                <label for="sd-job-file" class="small">{t!("Program")}</label>
                <select
                    id="sd-job-file"
                    prop:disabled=move || !ctx.idle() || chosen.with(Option::is_none)
                    title=move || ctx.blocked().or_else(|| chosen.with(Option::is_none).then(|| t!("List the files of the card and choose one first.")))
                    on:change=move |ev| chosen.set(Some(event_target_value(&ev)))
                >
                    {move || files.get().unwrap_or_default().into_iter().map(|f| {
                        let path = f.path.clone();
                        view! { <option value=f.path prop:selected=move || chosen.with(|c| c.as_ref() == Some(&path))>{t!("{name} ({size} bytes)", name = f.name, size = f.size)}</option> }
                    }).collect_view()}
                </select>
            </div>
        })}
        {step("2", t!("The line of the file where it begins, counted from 1. The tool goes down over it: choose one out of the material, or where it is already cut."), view! {
            <div class="row-actions">
                <label for="sd-job-line" class="small">{t!("First line")}</label>
                <input
                    class="verify-number"
                    type="number"
                    id="sd-job-line"
                    min="1"
                    step="1"
                    prop:value=move || line.get().to_string()
                    prop:disabled=move || line_blocked().is_some()
                    title=line_blocked
                    on:change=move |ev| {
                        line.set(event_target_value(&ev).trim().parse().unwrap_or(1).max(1));
                        // Also when what was written is not a line
                        line.notify();
                    }
                />
                {move || job.get().stopped_line().filter(|_| !active()).map(|n| view! {
                    <button
                        class="btn btn-small"
                        id="sd-job-last-line"
                        title=t!("Where the last job stopped. The board reads ahead of the tool: what is left to cut may begin some lines before")
                        prop:disabled=move || line_blocked().is_some()
                        on:click=move |_| line.set(n)
                    >
                        {t!("Line {line}, where it stopped", line = n)}
                    </button>
                })}
            </div>
        })}
        {step("3", t!("Start it. From another line than the first, the machine goes up and over the place, and waits: look at it, then Go on."), view! {
            <div class="row-actions">
                <button class="btn btn-primary" id="sd-job-start" prop:disabled=move || start_blocked().is_some() title=start_blocked on:click=start>
                    {move || match line.get() {
                        1 => t!("Start the job (M24)"),
                        n => t!("Start from line {line}", line = n),
                    }}
                </button>
                <button class="btn" class:btn-primary=waiting id="sd-job-go" prop:disabled=move || go_blocked().is_some() title=go_blocked on:click=go>{t!("Go on (~)")}</button>
                <button class="btn" id="sd-job-pause" prop:disabled=move || pause_blocked().is_some() title=pause_blocked on:click=move |_| tell(if paused() { "M24" } else { "M25" })>
                    {move || if paused() { t!("Resume (M24)") } else { t!("Pause (M25)") }}
                </button>
                <button class="btn btn-danger" id="sd-job-cancel" prop:disabled=move || job_blocked().is_some() title=job_blocked on:click=move |_| tell("M524")>{t!("Cancel the job (M524)")}</button>
            </div>
            <div id="sd-job-state" role="status">
                {move || state_text(job.get().state).map(|(good, text)| view! { <p class=if good { "small" } else { "field-error small" }>{text}</p> })}
                {move || job.get().reason.map(|r| view! { <p class="field-error small">{reason_text(r)}</p> })}
            </div>
        })}
        {note_view(note)}
    };
    section(ctx, ID, t!("Runs a program of the SD card of the board, whole or from a line: after a broken tool or a power cut. The board reads the program up to that line without moving, so its units, offsets, speed and coolant are the ones it had there. Home first, with the same work offsets."), body, || {})
}
