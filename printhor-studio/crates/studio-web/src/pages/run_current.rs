//! The run current calculator of the Trinamic drivers, under the run current in the Stepper drivers
//! panel (see `studio_core::run_current`): per motion axis, what moves (mass, guides and their
//! friction, drive, motors), how fast (the build's max speed and acceleration by default) and the
//! motor (a datasheet preset or its figures), then the forces, the torque, what the micro-stepping
//! leaves of it, the current that gives it with a margin, applied to the axis with a click, and how
//! the supply voltage holds it at speed.

use leptos::prelude::*;
use studio_core::catalog::ParamValue;
use studio_core::machine::Kinematics;
use studio_core::run_current::{self, Axis, Drive, Guide, Limit, MOTORS, Motor, Sizing, Wiring};
use studio_core::spec::parse_number;

use super::extrusion::sig;
use crate::app::use_studio;
use crate::storage::{self, RunCurrentAxis, RunCurrentInputs};

const RUN_CURRENT: &str = "TRINAMIC_RUN_CURRENT_MA";
const RSENSE: &str = "TRINAMIC_RSENSE_OHMS";
const UNITS: &str = "DEFAULT_UNITS_PER_WU";
const MICRO_STEPS: &str = "DEFAULT_MICRO_STEPS_PER_AXIS";
/// The motion axes of a linear machine
const MOTION_AXES: [&str; 3] = ["x", "y", "z"];
/// The option of the motor list for figures typed in
const CUSTOM: &str = "custom";

/// What the calculator takes from the build for an axis
#[derive(Clone, Debug, PartialEq)]
struct AxisBuild {
    axis: &'static str,
    full_steps_per_mm: f64,
    micro_steps: f64,
    speed: Option<f64>,
    accel: Option<f64>,
    /// The run current set now (mA)
    current: Option<f64>,
    /// The run current by default (an override equal to it is dropped)
    default: String,
}

#[derive(Clone, Debug, Default, PartialEq)]
struct Build {
    axes: Vec<AxisBuild>,
    rsense: Option<f64>,
    core_xy: bool,
}

/// A typed input (`None` in [RunCurrentInputs]: its default)
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Key {
    Mass,
    Friction,
    Diameter,
    Motors,
    Speed,
    Accel,
    Torque,
    Current,
    Resistance,
    Inductance,
    Inertia,
    Supply,
    Margin,
}

impl Key {
    /// The motor's figures: typed, the motor is the user's
    const MOTOR: [Key; 5] = [Key::Torque, Key::Current, Key::Resistance, Key::Inductance, Key::Inertia];

    fn of(self, a: &RunCurrentAxis) -> &Option<String> {
        match self {
            Key::Mass => &a.mass,
            Key::Friction => &a.friction,
            Key::Diameter => &a.diameter,
            Key::Motors => &a.motors,
            Key::Speed => &a.speed,
            Key::Accel => &a.accel,
            Key::Torque => &a.torque,
            Key::Current => &a.current,
            Key::Resistance => &a.resistance,
            Key::Inductance => &a.inductance,
            Key::Inertia => &a.inertia,
            Key::Supply | Key::Margin => &None,
        }
    }

    fn get(self, inputs: &RunCurrentInputs, axis: &str) -> Option<String> {
        match self {
            Key::Supply => inputs.supply.clone(),
            Key::Margin => inputs.margin.clone(),
            _ => inputs.axes.get(axis).and_then(|a| self.of(a).clone()),
        }
    }

    fn set(self, inputs: &mut RunCurrentInputs, axis: &str, value: Option<String>) {
        let a = inputs.axes.entry(axis.to_string()).or_default();
        match self {
            Key::Supply => inputs.supply = value,
            Key::Margin => inputs.margin = value,
            Key::Mass => a.mass = value,
            Key::Friction => a.friction = value,
            Key::Diameter => a.diameter = value,
            Key::Motors => a.motors = value,
            Key::Speed => a.speed = value,
            Key::Accel => a.accel = value,
            Key::Torque => a.torque = value,
            Key::Current => a.current = value,
            Key::Resistance => a.resistance = value,
            Key::Inductance => a.inductance = value,
            Key::Inertia => a.inertia = value,
        }
        prune(inputs);
    }

    fn id(self) -> &'static str {
        match self {
            Key::Mass => "rcalc-mass",
            Key::Friction => "rcalc-friction",
            Key::Diameter => "rcalc-diameter",
            Key::Motors => "rcalc-motors",
            Key::Speed => "rcalc-speed",
            Key::Accel => "rcalc-accel",
            Key::Torque => "rcalc-torque",
            Key::Current => "rcalc-current",
            Key::Resistance => "rcalc-resistance",
            Key::Inductance => "rcalc-inductance",
            Key::Inertia => "rcalc-inertia",
            Key::Supply => "rcalc-supply",
            Key::Margin => "rcalc-margin",
        }
    }
}

/// Drops the axes left with their defaults (all of them default: nothing stored)
fn prune(inputs: &mut RunCurrentInputs) {
    inputs.axes.retain(|_, a| *a != RunCurrentAxis::default());
}

/// The moving mass by default (kg): a carriage with its hotend on X, the bed or the gantry on Y,
/// the gantry or the bed on Z
fn default_mass(axis: &str) -> f64 {
    match axis {
        "x" => 0.5,
        "y" => 1.0,
        _ => 1.5,
    }
}

fn default_drive(axis: &str) -> Drive {
    if axis == "z" { Drive::LeadScrewBrass } else { Drive::Belt }
}

/// A figure for an input: up to 4 decimals, without trailing zeros
fn plain(value: f64) -> String {
    let text = format!("{value:.4}");
    text.trim_end_matches('0').trim_end_matches('.').to_string()
}

fn ma(amps: f64) -> String {
    format!("{:.0}", amps * 1000.0)
}

/// The calculator; shown by the Stepper drivers panel of a linear machine with Trinamic drivers
#[component]
pub fn RunCurrentCalc() -> impl IntoView {
    let studio = use_studio();
    let typed = RwSignal::new(storage::load_run_current());
    Effect::new(move |_| typed.with(storage::store_run_current));
    let open = RwSignal::new(false);
    let more = RwSignal::new(false);
    let build = Memo::new(move |_| {
        studio
            .with_resolved(|r| {
                let units = r.vector(UNITS);
                let micro = r.vector(MICRO_STEPS);
                let speeds = r.vector("DEFAULT_MAX_SPEED_PS");
                let accels = r.vector("DEFAULT_MAX_ACCEL_PS");
                let currents = r.vector(RUN_CURRENT);
                let defaults = match r.catalog.param(RUN_CURRENT).and_then(|p| r.default_value(p)) {
                    Some(ParamValue::Vector(values)) => values,
                    _ => Default::default(),
                };
                let build_axes = r.axes();
                Build {
                    axes: MOTION_AXES
                        .iter()
                        .filter(|a| build_axes.contains(a))
                        .filter_map(|a| {
                            Some(AxisBuild {
                                axis: a,
                                full_steps_per_mm: *units.get(*a)?,
                                micro_steps: *micro.get(*a)?,
                                speed: speeds.get(*a).copied().filter(|v| *v > 0.0),
                                accel: accels.get(*a).copied().filter(|v| *v > 0.0),
                                current: currents.get(*a).copied().filter(|v| *v > 0.0),
                                default: defaults.get(*a).cloned().unwrap_or_default(),
                            })
                        })
                        .collect(),
                    rsense: r.scalar(RSENSE).filter(|v| *v > 0.0),
                    core_xy: r.kinematics() == Kinematics::CoreXy,
                }
            })
            .unwrap_or_default()
    });

    // The axis shown: the one picked, else the first
    let axis = move || {
        let axes = build.with(|b| b.axes.iter().map(|a| a.axis).collect::<Vec<_>>());
        typed.with(|t| t.axis.clone()).filter(|a| axes.contains(&a.as_str())).or_else(|| axes.first().map(|a| a.to_string()))
    };
    let axis_name = move || axis().unwrap_or_default();
    let axis_build = move || {
        let a = axis_name();
        build.with(|b| b.axes.iter().find(|x| x.axis == a).cloned())
    };
    let typed_of = move |key: Key| typed.with(|t| key.get(t, &axis_name()));
    let choice = move |pick: fn(&RunCurrentAxis) -> &Option<String>| {
        typed.with(|t| t.axes.get(&axis_name()).and_then(|a| pick(a).clone()))
    };
    let set_choice = move |write: fn(&mut RunCurrentAxis, Option<String>), value: Option<String>| {
        let a = axis_name();
        typed.update(|t| {
            write(t.axes.entry(a).or_default(), value);
            prune(t);
        });
    };

    // The choices, typed or by default
    let guide = move || choice(|a| &a.guide).as_deref().and_then(Guide::from_id).unwrap_or(Guide::BallBushings);
    let drive = move || choice(|a| &a.drive).as_deref().and_then(Drive::from_id).unwrap_or_else(|| default_drive(&axis_name()));
    let motor_typed = move || Key::MOTOR.iter().any(|k| typed_of(*k).is_some());
    let preset = move || {
        let id = choice(|a| &a.motor);
        MOTORS.iter().find(|m| Some(m.id) == id.as_deref()).unwrap_or(&MOTORS[0])
    };
    let steps_per_rev = move || {
        choice(|a| &a.steps).and_then(|s| s.parse::<u32>().ok()).filter(|s| [200, 400].contains(s)).unwrap_or_else(|| {
            axis_build().map(|b| drive().usual_steps_per_rev(b.full_steps_per_mm)).unwrap_or(200)
        })
    };
    let motors_default = || "1".to_string();
    let wiring = move || choice(|a| &a.wiring).as_deref().and_then(Wiring::from_id).unwrap_or(Wiring::Parallel);

    // The defaults of the inputs
    let default_of = move |key: Key| -> String {
        let b = axis_build();
        let p = preset().motor;
        match key {
            Key::Mass => plain(default_mass(&axis_name())),
            Key::Friction => plain(guide().friction()),
            Key::Diameter => "8".to_string(),
            Key::Motors => motors_default(),
            Key::Speed => b.and_then(|b| b.speed).map(plain).unwrap_or_default(),
            Key::Accel => b.and_then(|b| b.accel).map(plain).unwrap_or_default(),
            Key::Torque => plain(p.holding_torque),
            Key::Current => plain(p.rated_current),
            Key::Resistance => plain(p.resistance),
            Key::Inductance => plain(p.inductance),
            Key::Inertia => plain(p.rotor_inertia),
            Key::Supply => plain(run_current::DEFAULT_SUPPLY),
            Key::Margin => plain(run_current::DEFAULT_MARGIN),
        }
    };
    let text_of = move |key: Key| typed_of(key).unwrap_or_else(|| default_of(key));
    let motors = move || text_of(Key::Motors).trim().parse::<u32>().unwrap_or(1);
    let screw = move || drive().is_lead_screw();

    // The figures, or what is wrong
    let sizing = Memo::new(move |_| -> Option<Result<(Axis, Motor, f64, Sizing), String>> {
        let b = axis_build()?;
        let number = |key: Key| {
            let text = text_of(key);
            parse_number(&text).ok_or_else(|| t!("Not a number: {value}", value = text.trim()))
        };
        let compute = || -> Result<(Axis, Motor, f64, Sizing), String> {
            let travel = f64::from(steps_per_rev()) / b.full_steps_per_mm;
            let diameter = if screw() { number(Key::Diameter)? } else { 8.0 };
            let count = motors();
            if !(1..=8).contains(&count) {
                return Err(t!("The motors are 1 to 8."));
            }
            let axis = Axis {
                mass: number(Key::Mass)?,
                friction: number(Key::Friction)?,
                efficiency: drive().efficiency(travel, diameter),
                travel_per_turn: travel,
                motors: count,
                wiring: if count > 1 { wiring() } else { Wiring::Own },
                vertical: b.axis == "z",
                core_xy: build.with(|b| b.core_xy) && b.axis != "z",
                speed: number(Key::Speed)?,
                accel: number(Key::Accel)?,
                micro_steps: b.micro_steps,
            };
            let motor = Motor {
                holding_torque: number(Key::Torque)?,
                rated_current: number(Key::Current)?,
                resistance: number(Key::Resistance)?,
                inductance: number(Key::Inductance)?,
                rotor_inertia: number(Key::Inertia)?,
                steps_per_rev: steps_per_rev(),
            };
            axis.check()?;
            motor.check()?;
            let margin = number(Key::Margin)?;
            let supply = number(Key::Supply)?;
            if !(1.0..=5.0).contains(&margin) || !(3.0..=100.0).contains(&supply) {
                return Err(t!("The margin (1-5) or the supply (3-100 V) is out of range."));
            }
            let sizing = run_current::size(&axis, &motor, supply, margin, build.with(|b| b.rsense))
                .ok_or_else(|| t!("These figures do not size the axis."))?;
            Ok((axis, motor, margin, sizing))
        };
        Some(compute())
    });

    // Typing: an empty value or the default goes back to the default
    let set = move |key: Key, value: String| {
        let value = value.trim().to_string();
        let default = default_of(key);
        let same = match (parse_number(&value), parse_number(&default)) {
            (Some(a), Some(b)) => a == b,
            _ => value == default,
        };
        let a = axis_name();
        typed.update(|t| key.set(t, &a, (!value.is_empty() && !same).then_some(value)));
    };
    let input = move |key: Key, label: String, title: String| {
        let changed = move || typed_of(key).is_some();
        let text = move || text_of(key);
        let invalid = move || parse_number(&text_of(key)).is_none();
        view! {
            <label class="xcalc-field" class:changed=changed title=title>
                <span>{label}</span>
                <input
                    id=key.id()
                    name=key.id()
                    type="text"
                    inputmode="decimal"
                    class:invalid=invalid
                    placeholder=move || default_of(key)
                    prop:value=text
                    on:change=move |ev| set(key, event_target_value(&ev))
                />
            </label>
        }
    };
    let axis_picker = move || {
        let current = axis();
        build
            .with(|b| b.axes.iter().map(|a| a.axis).collect::<Vec<_>>())
            .into_iter()
            .map(|a| {
                let active = current.as_deref() == Some(a);
                view! {
                    <button
                        class:active=active
                        aria-pressed=active.to_string()
                        title=t!("The run current of {axis}", axis = a.to_uppercase())
                        on:click=move |_| typed.update(|t| t.axis = (a != "x").then(|| a.to_string()))
                    >
                        {a.to_uppercase()}
                    </button>
                }
            })
            .collect_view()
    };

    let guide_select = view! {
        <label class="xcalc-field" class:changed=move || choice(|a| &a.guide).is_some() title=t!("The guides of the axis: their friction coefficient by default (an estimate: check yours)")>
            <span>{t!("Guides")}</span>
            <select
                id="rcalc-guide"
                name="rcalc-guide"
                on:change=move |ev| {
                    let id = event_target_value(&ev);
                    let a = axis_name();
                    // The friction follows the guides
                    typed.update(|t| Key::Friction.set(t, &a, None));
                    set_choice(|a, v| a.guide = v, (id != Guide::BallBushings.id()).then_some(id));
                }
            >
                {Guide::ALL
                    .into_iter()
                    .map(|g| {
                        view! {
                            <option value=g.id() selected=move || guide() == g>
                                {format!("{} (\u{3bc} {})", g.label(), plain(g.friction()))}
                            </option>
                        }
                    })
                    .collect_view()}
            </select>
        </label>
    };
    let drive_select = view! {
        <label class="xcalc-field" class:changed=move || choice(|a| &a.drive).is_some() title=t!("What turns the motor into travel: its efficiency (a lead screw's from its lead, its diameter and its nut)")>
            <span>{t!("Drive")}</span>
            <select
                id="rcalc-drive"
                name="rcalc-drive"
                on:change=move |ev| {
                    let id = event_target_value(&ev);
                    let default = default_drive(&axis_name());
                    set_choice(|a, v| a.drive = v, (id != default.id()).then_some(id));
                }
            >
                {Drive::ALL
                    .into_iter()
                    .map(|d| view! { <option value=d.id() selected=move || drive() == d>{d.label()}</option> })
                    .collect_view()}
            </select>
        </label>
    };
    let wiring_select = view! {
        <label class="xcalc-field" class:changed=move || choice(|a| &a.wiring).is_some() title=t!("How the motors take their current: a dual Z on one driver socket is in parallel")>
            <span>{t!("Wiring")}</span>
            <select
                id="rcalc-wiring"
                name="rcalc-wiring"
                on:change=move |ev| {
                    let id = event_target_value(&ev);
                    set_choice(|a, v| a.wiring = v, (id != Wiring::Parallel.id()).then_some(id));
                }
            >
                {Wiring::ALL
                    .into_iter()
                    .map(|w| view! { <option value=w.id() selected=move || wiring() == w>{w.label()}</option> })
                    .collect_view()}
            </select>
        </label>
    };
    let motor_select = view! {
        <label class="xcalc-field" class:changed=move || choice(|a| &a.motor).is_some() || motor_typed() title=t!("A motor of the list (typical datasheet figures), or the figures of yours typed below")>
            <span>{t!("Motor")}</span>
            <select
                id="rcalc-motor"
                name="rcalc-motor"
                on:change=move |ev| {
                    let id = event_target_value(&ev);
                    if id == CUSTOM {
                        return;
                    }
                    // A motor of the list: its figures
                    let a = axis_name();
                    typed.update(|t| {
                        for key in Key::MOTOR {
                            key.set(t, &a, None);
                        }
                    });
                    set_choice(|a, v| a.motor = v, (id != MOTORS[0].id).then_some(id));
                }
            >
                {MOTORS
                    .iter()
                    .map(|m| view! { <option value=m.id selected=move || !motor_typed() && preset().id == m.id>{m.label}</option> })
                    .collect_view()}
                <option value=CUSTOM selected=motor_typed>{t!("Yours (the figures typed)")}</option>
            </select>
        </label>
    };
    let steps_select = view! {
        <label class="xcalc-field" class:changed=move || choice(|a| &a.steps).is_some() title=t!("The full steps per turn of the motor: with the full steps per mm of the axis, its travel per turn")>
            <span>{t!("Step angle")}</span>
            <select
                id="rcalc-steps"
                name="rcalc-steps"
                on:change=move |ev| {
                    let value = event_target_value(&ev);
                    let usual = axis_build().map(|b| drive().usual_steps_per_rev(b.full_steps_per_mm)).unwrap_or(200);
                    set_choice(|a, v| a.steps = v, (value != usual.to_string()).then_some(value));
                }
            >
                <option value="200" selected=move || steps_per_rev() == 200>"1.8\u{b0} (200)"</option>
                <option value="400" selected=move || steps_per_rev() == 400>"0.9\u{b0} (400)"</option>
            </select>
        </label>
    };
    let changed = move || typed.with(|t| t.supply.is_some() || t.margin.is_some() || !t.axes.is_empty());

    // Applying the proposal to the axis (an override of TRINAMIC_RUN_CURRENT_MA)
    let apply = move |milliamps: u32| {
        let Some(b) = axis_build() else { return };
        let value = milliamps.to_string();
        studio.update_spec(|s| crate::pages::params::set_axis_value(s, RUN_CURRENT, b.axis, &value, &b.default));
    };

    let results = move || {
        let b = axis_build()?;
        let figures = sizing.get()?;
        let (axis, motor, margin, s) = match figures {
            Ok(figures) => figures,
            Err(error) => return Some(view! { <p class="xcalc-error" role="status">{error}</p> }.into_any()),
        };
        let label = b.axis.to_uppercase();
        let rsense = build.with(|b| b.rsense);
        let n = axis.motors;
        let parallel = n > 1 && axis.wiring == Wiring::Parallel;
        let share = if parallel { f64::from(n) } else { 1.0 };

        let forces = {
            let mut parts =
                vec![t!("{f} N to accelerate", f = sig(s.inertia_force)), t!("{f} N of friction", f = sig(s.friction_force))];
            if axis.vertical {
                parts.push(t!("{f} N of weight", f = sig(s.gravity_force)));
            }
            let per_motor = if n > 1 || axis.core_xy { Some(t!("{f} N per motor", f = sig(s.force))) } else { None };
            format!(
                "{}{}",
                parts.join(" + "),
                per_motor.map(|p| format!(" \u{2192} {p}")).unwrap_or_default()
            )
        };
        let torque = t!(
            "{t} N\u{b7}m per motor: {load} through the drive ({travel} mm per turn, {eff}% efficient) + {rotor} to turn the rotor",
            t = sig(s.torque),
            load = sig(s.load_torque),
            travel = sig(axis.travel_per_turn),
            eff = format!("{:.0}", axis.efficiency * 100.0),
            rotor = sig(s.rotor_torque)
        );
        let pull = run_current::incremental_share(axis.micro_steps);
        let micro = t!(
            "\u{d7}{m}: a micro-step ({um} \u{b5}m) pulls with {pct}% of the torque, {inc} N\u{b7}m with the proposal, against {steady} N\u{b7}m of steady load (friction{weight})",
            m = sig(axis.micro_steps),
            um = sig(s.micro_step_mm * 1000.0),
            pct = format!("{:.1}", pull * 100.0),
            inc = sig(s.incremental_torque),
            steady = sig(s.steady_torque),
            weight = if axis.vertical { t!(", weight") } else { String::new() }
        );
        let lag = match (s.steady_lag, s.accel_lag) {
            (Some(steady), Some(accel)) => Some(t!(
                "The rotor runs {steady} micro-steps behind ({um} \u{b5}m) at constant speed, {accel} accelerating at the max.",
                steady = format!("{steady:.2}"),
                um = sig(steady * s.micro_step_mm * 1000.0),
                accel = format!("{accel:.2}")
            )),
            (Some(steady), None) => Some(t!(
                "The rotor runs {steady} micro-steps behind at constant speed; accelerating at the max it stalls.",
                steady = format!("{steady:.2}")
            )),
            (None, _) => None,
        };
        let lag_warn = s.steady_lag.is_some_and(|l| l > 1.0).then(|| {
            t!("Above one micro-step: single micro-steps do not move the axis. More current, fewer micro-steps or less friction.")
        });
        let needed = t!(
            "{c} mA for that torque, {m} mA with the margin (\u{d7}{margin}); {u} mA for a micro-step to move the steady load",
            c = ma(s.current),
            m = ma(s.current * margin),
            margin = sig(margin),
            u = ma(s.micro_step_current)
        );
        let why = match s.limit {
            None => t!("the torque with its margin"),
            Some(Limit::MicroStep) => t!("raised so that a single micro-step moves the steady load"),
            Some(Limit::Floor) => t!("raised to 30% of the rated current: below it the micro-steps lose accuracy"),
            Some(Limit::Motor) => t!("capped at the rated current of the motor: it falls short of the torque with the margin"),
            Some(Limit::Driver) => t!(
                "capped at the most the driver gives with {r} \u{3a9} sense resistors: it falls short of the torque with the margin",
                r = rsense.map(sig).unwrap_or_default()
            ),
        };
        let short = matches!(s.limit, Some(Limit::Motor | Limit::Driver)).then(|| {
            t!(
                "With it the axis accelerates up to {a} mm/s\u{b2} with the margin: lower the acceleration, or a stronger motor.",
                a = format!("{:.0}", axis.max_accel(&motor, s.proposal, margin))
            )
        });
        let setting = (s.setting * 1000.0).round() as u32;
        let per_motor = parallel.then(|| t!("{m} mA per motor, {n} in parallel", m = ma(s.proposal), n = n));
        let driver = rsense.map(|r| {
            let (actual, irun, vsense) = run_current::driver_current(r, s.setting);
            t!(
                "the driver sets {a} mA (IRUN {irun} of 31{range})",
                a = ma(actual),
                irun = irun,
                range = if vsense { t!(", high sensitivity") } else { String::new() }
            )
        });
        let now = b.current.map(|current| {
            let per_motor = current / 1000.0 / share;
            let accel = axis.max_accel(&motor, per_motor, margin);
            let text = t!(
                "{now} mA: up to {a} mm/s\u{b2} with the margin (with the proposal, {p} mm/s\u{b2})",
                now = format!("{current:.0}"),
                a = format!("{accel:.0}"),
                p = format!("{:.0}", axis.max_accel(&motor, s.proposal, margin))
            );
            let lag = run_current::micro_step_lag(s.steady_torque, motor.torque(per_motor), axis.micro_steps);
            let (note, warn) = match lag {
                Some(l) => (
                    t!("The rotor runs {steady} micro-steps behind at constant speed.", steady = format!("{l:.2}")),
                    l > 1.0,
                ),
                None => (t!("It does not move the steady load: the axis stalls."), true),
            };
            (text, note, warn)
        });
        let applied = b.current.is_some_and(|c| c.round() as u32 == setting);
        let button = if applied {
            view! {
                <button
                    class="btn btn-small"
                    disabled=true
                    title=t!("{axis} already runs at {m} mA (Trinamic run current, above)", axis = label.clone(), m = setting)
                >
                    {format!("{setting} mA \u{2713}")}
                </button>
            }
            .into_any()
        } else {
            view! {
                <button
                    class="btn btn-small btn-primary"
                    title=t!("Use {m} mA on {axis} (TRINAMIC_RUN_CURRENT_MA_{upper})", m = setting, axis = label.clone(), upper = label.clone())
                    on:click=move |_| apply(setting)
                >
                    {t!("Use {m} mA", m = setting)}
                </button>
            }
            .into_any()
        };
        let speed = s.full_torque_speed.map(|v| {
            t!(
                "At {top} mm/s the supply drives {c} mA through a motor (back-EMF, inductance): with the margin the torque holds up to {v} mm/s. More voltage, a lower inductance motor or a lower speed.",
                top = sig(axis.speed),
                c = ma(s.top_current),
                v = format!("{v:.0}")
            )
        });
        let core_xy = axis.core_xy.then(|| {
            t!("On a Core-XY both motors move X and Y (one alone on a diagonal): give both the higher of the two currents.")
        });
        Some(
            view! {
                <dl class="xcalc-out">
                    <div>
                        <dt>{t!("Forces")}</dt>
                        <dd>{forces}</dd>
                    </div>
                    <div>
                        <dt>{t!("Torque")}</dt>
                        <dd>{torque}</dd>
                    </div>
                    <div>
                        <dt>{t!("Micro-stepping")}</dt>
                        <dd>
                            {micro}
                            {lag.map(|l| view! { <span class="xcalc-note">{l}</span> })}
                            {lag_warn.map(|w| view! { <span class="xcalc-note xcalc-warn">{w}</span> })}
                        </dd>
                    </div>
                    <div>
                        <dt>{t!("Current")}</dt>
                        <dd>{needed}</dd>
                    </div>
                    <div>
                        <dt>{t!("Proposal")}</dt>
                        <dd>
                            {button}
                            " "
                            <span class="xcalc-ratio">{t!("{m} mA RMS", m = setting)}</span>
                            " \u{b7} "
                            <span class="muted">{why}</span>
                            {per_motor.map(|p| view! { <span class="xcalc-note">{p}</span> })}
                            {driver.map(|d| view! { <span class="xcalc-note">{d}</span> })}
                            {short.map(|w| view! { <span class="xcalc-note xcalc-warn">{w}</span> })}
                            {speed.map(|w| view! { <span class="xcalc-note xcalc-warn">{w}</span> })}
                            {core_xy.map(|c| view! { <span class="xcalc-note">{c}</span> })}
                        </dd>
                    </div>
                    {now.map(|(text, note, warn)| {
                        view! {
                            <div>
                                <dt>{t!("Now")}</dt>
                                <dd>
                                    {text}
                                    <span class="xcalc-note" class:xcalc-warn=warn>{note}</span>
                                </dd>
                            </div>
                        }
                    })}
                </dl>
            }
            .into_any(),
        )
    };

    view! {
        <div class="xcalc rcalc" role="group" aria-labelledby="rcalc-title">
            <div class="xcalc-head">
                <span class="p-title">
                    <span class="p-name" id="rcalc-title">{t!("Run current")}</span>
                    <span class="badge">"Trinamic"</span>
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
                <span class="muted small">{t!("The current the load, the speed and the acceleration of each axis ask for.")}</span>
                <Show when=changed>
                    <button class="reset-btn xcalc-reset" title=t!("Back to the defaults") on:click=move |_| typed.set(RunCurrentInputs::default())>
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
                                    {t!("The force on the axis (accelerating its mass, the friction of its guides, its weight on Z) through the drive (its travel per turn and its efficiency), plus the rotor's own inertia, is the torque each motor gives. The torque of a stepper grows with its current: its holding torque at the rated current. The margin covers what the figures leave out (belt tension, cables, resonance, wear).")}
                                </p>
                                <p>
                                    {t!("Micro-stepping divides a full step, not the torque, but one micro-step only pulls the rotor with sin(90\u{b0}/micro-steps) of it (9.8% with 16): a load holds the rotor behind its position, and above that share single micro-steps do not move it. The proposal keeps the steady load (friction, weight) within one micro-step; the lag is shown in micro-steps and in mm.")}
                                </p>
                                <p>
                                    {t!("At speed the back-EMF and the inductance of the motor take the supply voltage and the current falls: above the speed shown, the torque no longer holds its margin. The friction coefficients are estimates (aligned, lubricated guides): measure yours if you can. Two motors on one driver in parallel share its current (the driver gives both); in series, its voltage.")}
                                </p>
                            </div>
                        }
                    })
            }}
            <div class="xcalc-inputs">
                <div class="xcalc-field">
                    <span id="rcalc-axis-label">{t!("Motion axis")}</span>
                    <div class="segmented xcalc-axes" role="group" aria-labelledby="rcalc-axis-label">
                        {axis_picker}
                    </div>
                </div>
                {input(Key::Mass, t!("Moving mass (kg)"), t!("What the axis moves: the carriage with its hotend, the bed, the gantry"))}
                {guide_select}
                {input(Key::Friction, t!("Friction (\u{3bc})"), t!("The friction coefficient of the guides: the estimate of the guides until changed"))}
                {drive_select}
                {move || {
                    screw()
                        .then(|| {
                            input(Key::Diameter, t!("Screw \u{d8} (mm)"), t!("The nominal diameter of the lead screw (Tr8: 8 mm): its lead angle, its efficiency"))
                        })
                }}
                {input(Key::Motors, t!("Motors"), t!("The motors that move the axis together (a dual Z: 2)"))}
                <Show when=move || { motors() > 1 }>{wiring_select.clone()}</Show>
            </div>
            <div class="xcalc-inputs">
                {input(Key::Speed, t!("Max speed (mm/s)"), t!("The top speed of the axis: the build's (Max speed) until changed"))}
                {input(Key::Accel, t!("Max accel (mm/s\u{b2})"), t!("The max acceleration of the axis: the build's (Max accel) until changed"))}
                {motor_select}
                {steps_select}
                {input(Key::Torque, t!("Holding torque (N\u{b7}m)"), t!("The holding torque of the motor at its rated current (datasheet)"))}
                {input(Key::Current, t!("Rated current (A)"), t!("The rated current per phase of the motor (datasheet)"))}
                <div class="xcalc-field">
                    <span aria-hidden="true">"\u{a0}"</span>
                    <button
                        class="btn btn-tiny"
                        aria-expanded=move || more.get().to_string()
                        title=t!("The resistance, the inductance and the rotor inertia of the motor, and the supply")
                        on:click=move |_| more.update(|m| *m = !*m)
                    >
                        {move || if more.get() { t!("Fewer figures") } else { t!("More figures") }}
                    </button>
                </div>
            </div>
            <Show when=move || more.get()>
                <div class="xcalc-inputs">
                    {input(Key::Resistance, t!("Resistance (\u{3a9})"), t!("The phase resistance of the motor (datasheet)"))}
                    {input(Key::Inductance, t!("Inductance (mH)"), t!("The phase inductance of the motor (datasheet): it limits the current at speed"))}
                    {input(Key::Inertia, t!("Rotor inertia (g\u{b7}cm\u{b2})"), t!("The rotor inertia of the motor (datasheet)"))}
                    {input(Key::Supply, t!("Supply (V)"), t!("The supply voltage of the drivers (24 V by default)"))}
                    {input(Key::Margin, t!("Margin (\u{d7})"), t!("The torque asked over the computed one (1.5 by default)"))}
                </div>
            </Show>
            {results}
        </div>
    }
}
