//! The extrusion calculator of an FDM printer, under the resolution in the Steps per mm panel (see
//! `studio_core::extrusion`): the line inline (layer height, line width, nozzle, filament), the
//! motion axis and the lines to tune for (straight, diagonal or both, on X and Y), then the E steps
//! a step of that axis lays now, the E steps per mm of one to one, and the micro-steppings of E that
//! bring motion and extrusion steps to whole ratios, each applied to E with a click; and the line
//! that makes one of them exact (or balanced).

use leptos::prelude::*;
use studio_core::catalog::ParamValue;
use studio_core::extrusion::{self, Choice, Line, PerStep, Ratio, Target, Whole};
use studio_core::machine::Kinematics;
use studio_core::spec::parse_number;

use crate::app::use_studio;
use crate::storage::{self, ExtrusionLine};

const UNITS: &str = "DEFAULT_UNITS_PER_WU";
const MICRO_STEPS: &str = "DEFAULT_MICRO_STEPS_PER_AXIS";
/// The motion axes a line is laid along
const MOTION_AXES: [&str; 3] = ["x", "y", "z"];
/// The axes with diagonal lines (in the XY plane)
const PLANE_AXES: [&str; 2] = ["x", "y"];

/// What the calculator takes from the build
#[derive(Clone, Debug, Default, PartialEq)]
struct Build {
    /// The steps per mm of the motion axes of the build: (axis, steps/mm)
    axes: Vec<(&'static str, f64)>,
    /// The max speed of each motion axis (mm/s)
    axis_speeds: Vec<(&'static str, f64)>,
    e_full_steps: Option<f64>,
    e_micro_steps: Option<f64>,
    /// The default micro-stepping of E: an override equal to it is dropped
    e_micro_default: String,
    /// `DEFAULT_FILAMENT_DIAMETER_MM` (with-volumetric-extrusion)
    filament: Option<f64>,
    clock: Option<f64>,
    e_max_speed: Option<f64>,
    /// A Core-XY: one motor turns on a diagonal
    core_xy: bool,
}

/// An input of the line (`None` in [ExtrusionLine]: its default)
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Field {
    Layer,
    Width,
    Nozzle,
    Filament,
}

impl Field {
    fn get(self, line: &ExtrusionLine) -> &Option<String> {
        match self {
            Field::Layer => &line.layer,
            Field::Width => &line.width,
            Field::Nozzle => &line.nozzle,
            Field::Filament => &line.filament,
        }
    }

    fn get_mut(self, line: &mut ExtrusionLine) -> &mut Option<String> {
        match self {
            Field::Layer => &mut line.layer,
            Field::Width => &mut line.width,
            Field::Nozzle => &mut line.nozzle,
            Field::Filament => &mut line.filament,
        }
    }

    fn id(self) -> &'static str {
        match self {
            Field::Layer => "xcalc-layer",
            Field::Width => "xcalc-width",
            Field::Nozzle => "xcalc-nozzle",
            Field::Filament => "xcalc-filament",
        }
    }
}

/// A length in mm without trailing zeros (`0.4`, `1.75`, `0.342`)
fn mm(value: f64) -> String {
    let text = format!("{value:.3}");
    text.trim_end_matches('0').trim_end_matches('.').to_string()
}

/// A figure with 4 significant digits, without trailing zeros (`26.95`, `1.188`, `0.03713`, `2`)
pub(crate) fn sig(value: f64) -> String {
    let magnitude = if value > 0.0 { value.log10().floor() } else { 0.0 };
    let decimals = (3.0 - magnitude).clamp(0.0, 6.0) as usize;
    let text = format!("{value:.decimals$}");
    if text.contains('.') { text.trim_end_matches('0').trim_end_matches('.').to_string() } else { text }
}

/// A ratio of motion to E steps (`X : E`): `26.95 : 1` below one E step per motion step, else
/// `1 : 1.188`
fn ratio(e_steps: f64) -> String {
    if e_steps >= 1.0 { format!("1 : {}", sig(e_steps)) } else { format!("{} : 1", sig(1.0 / e_steps)) }
}

fn whole(w: Whole) -> String {
    format!("{} : {}", w.motion, w.e)
}

fn percent(error: f64) -> String {
    format!("{:+.1}%", error * 100.0)
}

/// The words of a direction, beside its ratio (none without diagonals)
fn direction(diagonal: bool, with_diagonals: bool) -> Option<String> {
    with_diagonals.then(|| if diagonal { t!("diagonal") } else { t!("straight") })
}

/// The ratios of a micro-stepping, straight and diagonal (`X : E = 1 : 1.188 ≈ 1 : 1 (+18.8%)`),
/// those the target leaves out dimmed; `accuracy`: with their whole ratios
fn ratios_view(axis: &str, choice: &Choice, target: Target, accuracy: bool) -> impl IntoView + use<> {
    let with_diagonals = choice.diagonal.is_some();
    let looked_at = |diagonal: bool| match target {
        Target::Both => true,
        Target::Straight => !diagonal || !with_diagonals,
        Target::Diagonal => diagonal,
    };
    let one = |r: Ratio, diagonal: bool| {
        let exact = r.is_exact();
        let detail = accuracy.then(|| {
            if exact {
                t!("exact")
            } else {
                t!("\u{2248} {whole} ({error})", whole = whole(r.whole), error = percent(r.error))
            }
        });
        view! {
            <span class="xcalc-dir" class:xcalc-aside=!looked_at(diagonal)>
                {direction(diagonal, with_diagonals).map(|d| view! { <span class="muted">{d}</span> " " })}
                <span class="xcalc-ratio">{format!("{axis} : E = {}", ratio(r.e_steps))}</span>
                {detail.map(|d| view! { " " <span class:xcalc-exact=exact>{d}</span> })}
            </span>
        }
    };
    let straight = one(choice.straight, false);
    let diagonal = choice.diagonal.map(|d| view! { " \u{b7} " {one(d, true)} });
    view! { {straight} {diagonal} }
}

/// The calculator; shown by the Steps per mm panel of an FDM printer
#[component]
pub fn ExtrusionCalc() -> impl IntoView {
    let studio = use_studio();
    let typed = RwSignal::new(storage::load_extrusion());
    Effect::new(move |_| typed.with(storage::store_extrusion));
    let open = RwSignal::new(false);
    let build = Memo::new(move |_| {
        studio
            .with_resolved(|r| {
                let units = r.vector(UNITS);
                let micro = r.vector(MICRO_STEPS);
                let speeds = r.vector("DEFAULT_MAX_SPEED_PS");
                let steps = |axis: &str| Some(units.get(axis)? * micro.get(axis)?);
                let e_micro_default = r
                    .catalog
                    .param(MICRO_STEPS)
                    .and_then(|p| r.default_value(p))
                    .and_then(|v| match v {
                        ParamValue::Vector(values) => values.get("e").cloned(),
                        ParamValue::Scalar(_) => None,
                    })
                    .unwrap_or_default();
                Build {
                    axes: MOTION_AXES.iter().filter_map(|a| steps(a).map(|s| (*a, s))).collect(),
                    axis_speeds: MOTION_AXES.iter().filter_map(|a| speeds.get(*a).map(|s| (*a, *s))).collect(),
                    e_full_steps: units.get("e").copied(),
                    e_micro_steps: micro.get("e").copied(),
                    e_micro_default,
                    filament: r.scalar("DEFAULT_FILAMENT_DIAMETER_MM").filter(|d| *d > 0.0),
                    clock: r.scalar("STEP_PLANNER_CLOCK_FREQUENCY").filter(|c| *c > 0.0),
                    e_max_speed: speeds.get("e").copied(),
                    core_xy: r.kinematics() == Kinematics::CoreXy,
                }
            })
            .unwrap_or_default()
    });

    // The values of the line: what was typed, else the default (the width follows the nozzle, the
    // filament is the build's)
    let typed_text = move |field: Field| typed.with(|t| field.get(t).clone());
    let nozzle_default = move || mm(extrusion::DEFAULT_NOZZLE);
    let nozzle_text = move || typed_text(Field::Nozzle).unwrap_or_else(nozzle_default);
    let layer_default = move || mm(extrusion::DEFAULT_LAYER);
    let width_default = nozzle_text;
    let filament_default = move || mm(build.with(|b| b.filament).unwrap_or(extrusion::DEFAULT_FILAMENT));
    let layer_text = move || typed_text(Field::Layer).unwrap_or_else(layer_default);
    let width_text = move || typed_text(Field::Width).unwrap_or_else(width_default);
    let filament_text = move || typed_text(Field::Filament).unwrap_or_else(filament_default);
    let axis = move || {
        let axes = build.with(|b| b.axes.iter().map(|(a, _)| *a).collect::<Vec<_>>());
        typed.with(|t| t.axis.clone()).filter(|a| axes.contains(&a.as_str())).or_else(|| axes.first().map(|a| a.to_string()))
    };

    // The line, or what is wrong with it
    let line = Memo::new(move |_| -> Result<Line, String> {
        let number = |text: String| parse_number(&text).ok_or_else(|| t!("Not a number: {value}", value = text.trim()));
        let line = Line {
            layer: number(layer_text())?,
            width: number(width_text())?,
            nozzle: number(nozzle_text())?,
            filament: number(filament_text())?,
        };
        line.check().map(|_| line)
    });
    // The lines to tune for: both by default, on the axes with diagonals
    let target = move || typed.with(|t| t.target.as_deref().and_then(Target::from_id)).unwrap_or(Target::Both);
    let has_diagonals = move || axis().is_some_and(|a| PLANE_AXES.contains(&a.as_str()));
    let figures = Memo::new(move |_| -> Option<(String, f64, PerStep)> {
        let line = line.get().ok()?;
        let axis = axis()?;
        let target = target();
        build.with(|b| {
            let steps = b.axes.iter().find(|(a, _)| *a == axis)?.1;
            let diagonal = PLANE_AXES.contains(&axis.as_str()).then(|| extrusion::diagonal_factor(b.core_xy));
            line.per_step(steps, b.e_full_steps?, b.e_micro_steps?, diagonal, target).map(|p| (axis.clone(), steps, p))
        })
    });

    // Typing: an empty value or the default goes back to the default
    let set = move |field: Field, default: String, value: String| {
        let value = value.trim().to_string();
        let same = match (parse_number(&value), parse_number(&default)) {
            (Some(a), Some(b)) => a == b,
            _ => value == default,
        };
        typed.update(|t| *field.get_mut(t) = (!value.is_empty() && !same).then_some(value));
    };
    let input = move |field: Field, label: String, title: String, text: Signal<String>, default: Signal<String>| {
        let changed = move || typed_text(field).is_some();
        let invalid = move || parse_number(&text.get()).is_none();
        view! {
            <label class="xcalc-field" class:changed=changed title=title>
                <span>{label}</span>
                <input
                    id=field.id()
                    name=field.id()
                    type="text"
                    inputmode="decimal"
                    class:invalid=invalid
                    placeholder=move || default.get()
                    prop:value=move || text.get()
                    on:change=move |ev| set(field, default.get_untracked(), event_target_value(&ev))
                />
            </label>
        }
    };
    let fields = view! {
        {input(
            Field::Layer,
            t!("Layer height (mm)"),
            t!("The layer height of the line (0.2 mm by default): up to 80% of the nozzle"),
            Signal::derive(layer_text),
            Signal::derive(layer_default),
        )}
        {input(
            Field::Width,
            t!("Line width (mm)"),
            t!("The line width (extrusion width): 80-200% of the nozzle. It follows the nozzle until changed"),
            Signal::derive(width_text),
            Signal::derive(width_default),
        )}
        {input(
            Field::Nozzle,
            t!("Nozzle (mm)"),
            t!("The nozzle diameter (0.4 mm by default): it bounds the layer height and the line width"),
            Signal::derive(nozzle_text),
            Signal::derive(nozzle_default),
        )}
        {input(
            Field::Filament,
            t!("Filament (mm)"),
            t!("The filament diameter: the one of the build (Filament diameter), else 1.75 mm"),
            Signal::derive(filament_text),
            Signal::derive(filament_default),
        )}
    };
    let axis_picker = move || {
        let axes = build.with(|b| b.axes.iter().map(|(a, _)| *a).collect::<Vec<_>>());
        let current = axis();
        axes.into_iter()
            .map(|a| {
                let active = current.as_deref() == Some(a);
                view! {
                    <button
                        class:active=active
                        aria-pressed=active.to_string()
                        title=t!("The E steps per step of {axis}", axis = a.to_uppercase())
                        on:click=move |_| typed.update(|t| t.axis = (a != "x").then(|| a.to_string()))
                    >
                        {a.to_uppercase()}
                    </button>
                }
            })
            .collect_view()
    };
    let target_picker = move || {
        let current = target();
        Target::ALL
            .into_iter()
            .map(|t| {
                let active = current == t;
                let title = match t {
                    Target::Straight => t!("Whole ratios on straight lines along the axis"),
                    Target::Diagonal => t!("Whole ratios on diagonal (45°) lines"),
                    Target::Both => t!("Straight and diagonal lines as near as both get"),
                };
                view! {
                    <button
                        class:active=active
                        aria-pressed=active.to_string()
                        title=title
                        on:click=move |_| typed.update(|line| line.target = (t != Target::Both).then(|| t.id().to_string()))
                    >
                        {t.label()}
                    </button>
                }
            })
            .collect_view()
    };
    let changed = move || typed.with(|t| *t != ExtrusionLine::default());

    // Applying a micro-stepping to E (an override of DEFAULT_MICRO_STEPS_PER_AXIS_E)
    let apply = move |micro_steps: u16| {
        let default = build.with_untracked(|b| b.e_micro_default.clone());
        let value = micro_steps.to_string();
        studio.update_spec(|s| crate::pages::params::set_axis_value(s, MICRO_STEPS, "e", &value, &default));
    };
    // A micro-stepping of E: its button, its ratio and what the step clock allows with it
    let choice_view = move |axis: String, axis_steps: f64, choice: Choice, target: Target| {
        let b = build.get();
        let current = b.e_micro_steps.is_some_and(|m| m == f64::from(choice.micro_steps));
        let axis_label = axis.to_uppercase();
        let button = if current {
            view! {
                <button
                    class="btn btn-small"
                    disabled=true
                    title=t!("E already has {m} micro-steps (Micro-steps, above)", m = choice.micro_steps)
                >
                    {format!("E \u{d7}{} \u{2713}", choice.micro_steps)}
                </button>
            }
            .into_any()
        } else {
            let m = choice.micro_steps;
            view! {
                <button
                    class="btn btn-small btn-primary"
                    title=t!("Use {m} micro-steps on E (DEFAULT_MICRO_STEPS_PER_AXIS_E)", m = m)
                    on:click=move |_| apply(m)
                >
                    {format!("E \u{d7}{m}")}
                </button>
            }
            .into_any()
        };
        // The step clock: E alone (retractions), and the extruding moves when E steps faster than
        // the axis
        let mut warnings = Vec::new();
        if let (Some(clock), Some(full)) = (b.clock, b.e_full_steps) {
            let e_top = clock / (full * f64::from(choice.micro_steps));
            if let Some(e_max) = b.e_max_speed.filter(|v| *v > e_top) {
                warnings.push(t!(
                    "the step clock moves E up to {top} mm/s, below its max speed ({max} mm/s): slower retractions",
                    top = sig(e_top),
                    max = sig(e_max)
                ));
            }
            let speed = b.axis_speeds.iter().find(|(a, _)| *a == axis).map(|(_, s)| *s);
            // E steps at the filament's speed, whatever the direction: straight lines tell it
            let e_steps = choice.straight.e_steps;
            let top = clock / (axis_steps * e_steps);
            // (a ratio within the exactness of one to one leaves the axis its own top speed)
            if let Some(max) = speed.filter(|s| e_steps > 1.0 + extrusion::EXACT && *s > top) {
                warnings.push(t!(
                    "extruding, {axis} tops out at {top} mm/s with the step clock (below its {max} mm/s): E steps {times} times faster",
                    axis = axis_label.clone(),
                    top = sig(top),
                    max = sig(max),
                    times = sig(e_steps)
                ));
            }
        }
        view! {
            {button}
            " "
            {ratios_view(&axis_label, &choice, target, true)}
            {warnings.into_iter().map(|w| view! { <span class="xcalc-note xcalc-warn">{w}</span> }).collect_view()}
        }
    };

    let results = move || {
        if let Err(error) = line.get() {
            return view! { <p class="xcalc-error" role="status">{error}</p> }.into_any();
        }
        let Some((axis, axis_steps, p)) = figures.get() else {
            return view! { <p class="muted small">{t!("Needs the steps per mm of the axis and of E (above).")}</p> }.into_any();
        };
        let b = build.get();
        let axis_label = axis.to_uppercase();
        let target = p.target;
        let now_micro = b.e_micro_steps.map(sig).unwrap_or_default();
        let full = b.e_full_steps.map(sig).unwrap_or_default();
        let micro_of = |steps_per_mm: f64| b.e_full_steps.map(|f| sig(steps_per_mm / f)).unwrap_or_default();
        // One to one: on straight lines, on diagonal ones, and balanced for both
        let ideal = match p.diagonal_steps_per_mm {
            None => t!(
                "{steps} E steps/mm: E \u{d7}{micro} on its {full} full steps/mm (a driver takes powers of two)",
                steps = sig(p.ideal_steps_per_mm),
                micro = sig(p.ideal_micro_steps),
                full = full.clone()
            ),
            Some(diagonal) => {
                let one = |words: String, steps: f64| {
                    t!("{words}: {steps} E steps/mm (E \u{d7}{micro})", words = words, steps = sig(steps), micro = micro_of(steps))
                };
                let balanced = one(t!("both, balanced"), p.straight_steps_per_mm / 2f64.powf(0.25));
                format!(
                    "{} \u{b7} {} \u{b7} {} {}",
                    one(t!("straight"), p.straight_steps_per_mm),
                    one(t!("diagonal"), diagonal),
                    balanced,
                    t!("(each 19% off: no stepping makes both one to one)")
                )
            }
        };
        // The better alternative: the line that makes a micro-stepping exact (or balanced)
        let alternative = p.alternative.map(|a| {
            let width = a.width.map(|w| {
                let text = mm(w);
                let value = text.clone();
                view! {
                    <button
                        class="btn btn-tiny"
                        title=t!("Try a {width} mm line width in the calculator", width = text.clone())
                        on:click=move |_| typed.update(|t| t.width = Some(value.clone()))
                    >
                        {t!("a {width} mm line", width = text)}
                    </button>
                }
            });
            let layer = a.layer.map(|h| {
                let text = mm(h);
                let value = text.clone();
                view! {
                    <button
                        class="btn btn-tiny"
                        title=t!("Try a {layer} mm layer height in the calculator", layer = text.clone())
                        on:click=move |_| typed.update(|t| t.layer = Some(value.clone()))
                    >
                        {t!("a {layer} mm layer", layer = text)}
                    </button>
                }
            });
            let or = (a.width.is_some() && a.layer.is_some()).then(|| format!(" {} ", t!("or")));
            let (title, note) = match target {
                Target::Both => (
                    t!("Balanced with E \u{d7}{m}", m = a.choice.micro_steps),
                    t!("Diagonal lines lay \u{221a}2 times the E steps of straight ones: no stepping makes both whole exactly, the slicer's line balances the nearest pair (for that line)."),
                ),
                Target::Straight | Target::Diagonal => (
                    t!("Exact with E \u{d7}{m}", m = a.choice.micro_steps),
                    t!("Micro-stepping only moves in factors of two: the slicer's line makes it exact (for that line)."),
                ),
            };
            view! {
                <div>
                    <dt>{title}</dt>
                    <dd>
                        {ratios_view(&axis_label, &a.choice, target, true)}
                        " "
                        {t!("with")}
                        " "
                        {width}
                        {or}
                        {layer}
                        <span class="xcalc-note">{note}</span>
                    </dd>
                </div>
            }
        });
        let multiple = p.multiple.map(|m| {
            view! {
                <div>
                    <dt>{t!("Most exact multiple")}</dt>
                    <dd>{choice_view(axis.clone(), axis_steps, m, target)}</dd>
                </div>
            }
        });
        view! {
            <dl class="xcalc-out">
                <div>
                    <dt>{t!("Now (E \u{d7}{m})", m = now_micro)}</dt>
                    <dd>
                        {ratios_view(&axis_label, &p.now, target, false)}
                        <span class="xcalc-note">
                            {t!("{e} E steps per {axis} step", e = sig(p.now.straight.e_steps), axis = axis_label.clone())}
                        </span>
                    </dd>
                </div>
                <div>
                    <dt>{t!("Exact 1 : 1")}</dt>
                    <dd>{ideal}</dd>
                </div>
                <div>
                    <dt>{t!("Proposal")}</dt>
                    <dd>{choice_view(axis.clone(), axis_steps, p.proposal, target)}</dd>
                </div>
                {multiple}
                {alternative}
            </dl>
        }
        .into_any()
    };

    view! {
        <div class="xcalc" role="group" aria-labelledby="xcalc-title">
            <div class="xcalc-head">
                <span class="p-title">
                    <span class="p-name" id="xcalc-title">{t!("Extrusion per step")}</span>
                    <span class="badge">"FDM"</span>
                    <span class="badge">{t!("calculator")}</span>
                    <button
                        class="info-btn"
                        title=t!("Explain")
                        aria-expanded=move || open.get().to_string()
                        on:click=move |_| open.update(|o| *o = !*o)
                    >
                        "i"
                    </button>
                </span>
                <span class="muted small">{t!("Motion and extrusion steps in a whole ratio: one to one, or a multiple.")}</span>
                <Show when=changed>
                    <button class="reset-btn xcalc-reset" title=t!("Back to the defaults") on:click=move |_| typed.set(ExtrusionLine::default())>
                        "\u{21ba}"
                    </button>
                </Show>
            </div>
            {move || {
                open.get()
                    .then(|| {
                        view! {
                            <div class="p-help">
                                <p>
                                    {t!("Each mm of travel of a line takes its cross-section (Slic3r's: layer height \u{d7} line width, with round sides) divided by the filament's, in mm of filament. Times the E steps per mm, divided by those of the axis, it gives the E steps each step of the axis lays (X : E, motion steps to extrusion steps): 1 : 1 is one to one, every motion step with its extrusion step; a whole multiple (1 : 2, 3 : 1) keeps them in step too.")}
                                </p>
                                <p>
                                    {t!("A diagonal (45°) line lays \u{221a}2 times the E steps per motion step of a straight one on a Cartesian machine (X and Y step together, each step is \u{221a}2 times longer along the line), and 1/\u{221a}2 on a Core-XY (one motor turns, \u{221a}2 times faster than the line). No stepping makes both one to one: tuned for both, each is 19% off at best, and the pairs of whole ratios that match \u{221a}2 (7 : 1 straight with 5 : 1 diagonal, 1 : 5 with 1 : 7) come nearer.")}
                                </p>
                                <p>
                                    {t!("The proposal is the micro-stepping of E (a power of two up to 256, as a TMC2209 takes; a driver set with jumpers may take less) closest to one to one; the most exact multiple, when one is closer to a whole ratio (up to 8). As micro-stepping moves in factors of two, the line width or the layer height that makes the proposal exact is the better alternative: set it in the slicer.")}
                                </p>
                            </div>
                        }
                    })
            }}
            <div class="xcalc-inputs">
                {fields}
                <div class="xcalc-field">
                    <span id="xcalc-axis-label">{t!("Motion axis")}</span>
                    <div class="segmented xcalc-axes" role="group" aria-labelledby="xcalc-axis-label">
                        {axis_picker}
                    </div>
                </div>
                <Show when=has_diagonals>
                    <div class="xcalc-field">
                        <span id="xcalc-target-label">{t!("Optimize for")}</span>
                        <div class="segmented xcalc-axes" role="group" aria-labelledby="xcalc-target-label">
                            {target_picker}
                        </div>
                    </div>
                </Show>
            </div>
            {results}
        </div>
    }
}
