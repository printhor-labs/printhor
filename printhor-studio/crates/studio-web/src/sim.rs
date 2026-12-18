//! The browser simulator (the `wasm` board, `printhor-hwi_wasm`): the firmware module runs in a Web
//! Worker of this page (see the end of `js/glue.js`) and keeps running from page to page. Its panel
//! is the Simulator step: the state of printhor and of its simulated hardware (event flags, motion,
//! the tools: the active one, the heaters, the laser/spindle, the coolant, the probe and the PWM
//! outputs; every pin, the mechanics, the serial traffic) ten times a second, its serial
//! port 1 and its log. Its USB serial port is the console's (`crate::console`) and, through the local
//! helper, the host programs' (Pronterface, Universal G-code Sender: see [attach_relay]).

use std::collections::BTreeMap;
use std::sync::Arc;

use leptos::prelude::*;
use studio_core::helper::SimRelayStatus;
use studio_core::sim::{PwmChannel, Telemetry, bar_width, complete_lines, duration, number};

use crate::app::{Studio, use_studio};
use crate::glue;
use crate::log::{CommandLine, LogBuffer, LogView};
use crate::pages::{IndexEntry, PageHead, RouteLink, SectionIndex};
use crate::route::{Route, Step};
use crate::storage;

/// Lines kept in the log and in the serial port view
const MAX_LOG: usize = 2_000;
/// Where the EEPROM settings of the simulator are kept (`M500`)
const EEPROM_KEY: &str = "printhor-studio.sim-eeprom";
/// The serial port of the panel's console (the USB port is the board console's)
const PANEL_PORT: u32 = 1;
/// The classes of the logs of the panel
const SIM_LINES: &str = "console-log build-log sim-lines";

/// Whether the module runs
#[derive(Clone, Debug, PartialEq)]
pub enum SimState {
    /// None loaded, or stopped from the panel
    Off,
    Starting,
    Running,
    /// The firmware stopped the board (a halt): why
    Stopped(String),
    /// The module trapped (a panic of the firmware), or the worker failed
    Crashed(String),
}

/// The USB port of the simulator at the local helper (for the host programs)
#[derive(Clone, Debug, PartialEq)]
pub enum RelayLink {
    Off,
    Connecting,
    Attached(SimRelayStatus),
    /// The helper closed it, or could not be reached: why
    Closed(String),
}


/// The simulator's state, part of [Studio] (signals: cheap to copy)
#[derive(Clone, Copy)]
pub struct Simulator {
    pub state: RwSignal<SimState>,
    /// The module loaded (its file name)
    pub module: RwSignal<Option<String>>,
    pub telemetry: RwSignal<Option<Arc<Telemetry>>>,
    /// The firmware log: its lines by level (1: error ... 5: trace; 0: a note of the app)
    pub log: LogBuffer<u8>,
    /// What serial ports 1 and 2 send (their number as the kind; 0: what the panel sent)
    pub port_lines: LogBuffer<u8>,
    pub relay: RwSignal<RelayLink>,
    /// Restarts of the board since the module was loaded (M997, the watchdog, the panel)
    pub resets: RwSignal<u32>,
    /// The most verbose log level shown (3: info)
    pub log_level: RwSignal<u32>,
    /// The bytes of EEPROM settings kept in the browser (0: none)
    pub eeprom_bytes: RwSignal<u32>,
    /// The end of a line of serial port 1 or 2 not received yet
    partial: StoredValue<BTreeMap<u32, String>>,
}

impl Default for Simulator {
    fn default() -> Self {
        Self::new()
    }
}

impl Simulator {
    pub fn new() -> Self {
        Simulator {
            state: RwSignal::new(SimState::Off),
            module: RwSignal::new(None),
            telemetry: RwSignal::new(None),
            log: LogBuffer::rolling(MAX_LOG),
            port_lines: LogBuffer::rolling(MAX_LOG),
            relay: RwSignal::new(RelayLink::Off),
            resets: RwSignal::new(0),
            log_level: RwSignal::new(3),
            eeprom_bytes: RwSignal::new(glue::sim_eeprom_size(&eeprom_key()) as u32),
            partial: StoredValue::new(BTreeMap::new()),
        }
    }

    pub fn is_running(&self) -> bool {
        self.state.with(|s| matches!(s, SimState::Running | SimState::Starting))
    }

    /// Why nothing can be sent to it, if it cannot: it does not run
    pub fn stopped_reason(&self) -> Option<String> {
        (!self.is_running()).then(|| t!("The simulator is not running: run a module first."))
    }

    /// A note of the app in the log (not from the firmware)
    fn note(&self, text: String) {
        self.log.push(0, text);
    }

    /// What serial port 1 or 2 sent: whole lines to the view, the rest kept for the next bytes
    fn serial_text(&self, port: u32, text: &str) {
        let mut complete = Vec::new();
        self.partial.update_value(|partial| complete = complete_lines(partial.entry(port).or_default(), text));
        for line in complete {
            self.port_lines.push(port as u8, line);
        }
    }

    fn on_event(&self, kind: &str, text: String, number: f64) {
        match kind {
            "started" => self.state.set(SimState::Running),
            "telemetry" => match serde_json::from_str::<Telemetry>(&text) {
                Ok(t) => self.telemetry.set(Some(Arc::new(t))),
                Err(error) => self.note(format!("telemetry: {error}")),
            },
            "log" => self.log.push(number as u8, text),
            "serial" => self.serial_text(number as u32, &text),
            "eeprom" => self.eeprom_bytes.set(number as u32),
            "reset" if number > 0.0 => {
                self.state.set(SimState::Stopped(t!("The firmware stopped the board (a halt): restart it to go on.")));
                self.note(t!("The firmware stopped the board"));
            }
            "reset" => {
                self.resets.update(|n| *n += 1);
                self.state.set(SimState::Starting);
                self.note(t!("The firmware restarted the board"));
            }
            "crash" => {
                self.note(t!("The simulator crashed: {error}", error = text.clone()));
                self.state.set(SimState::Crashed(text));
            }
            "relay" => {
                if let Ok(status) = serde_json::from_str::<SimRelayStatus>(&text) {
                    self.relay.set(RelayLink::Attached(status));
                }
            }
            "relay-closed" => {
                // Detached from the panel: it stays off
                if self.relay.get_untracked() != RelayLink::Off {
                    let why = if text.is_empty() {
                        t!("the helper closed the connection (code {code})", code = number as u32)
                    } else {
                        text
                    };
                    self.relay.set(RelayLink::Closed(why));
                }
            }
            _ => {}
        }
    }
}

fn eeprom_key() -> String {
    storage::key(EEPROM_KEY).into_owned()
}

/// Listens to the simulator (once, at start), and attaches its USB port to the local helper while
/// both run (see [attach_relay])
pub fn init(studio: Studio) {
    let sim = studio.sim;
    glue::sim_listen(move |kind, text, number| sim.on_event(&kind, text, number));
    Effect::new(move |_| {
        let running = sim.is_running();
        let connected = studio.helper.is_connected();
        let relay = sim.relay.get_untracked();
        if running && connected && matches!(relay, RelayLink::Off | RelayLink::Closed(_)) {
            attach_relay(studio);
        }
    });
}

/// Runs a module of the `wasm` board (replacing the one running)
pub fn start(studio: Studio, name: String, bytes: &[u8]) {
    let sim = studio.sim;
    // A new module: the console's port of the last one is gone
    if studio.console.is_open() {
        crate::console::disconnect(studio);
    }
    sim.telemetry.set(None);
    sim.log.clear();
    sim.port_lines.clear();
    sim.partial.set_value(BTreeMap::new());
    sim.resets.set(0);
    sim.module.set(Some(name.clone()));
    sim.state.set(SimState::Starting);
    sim.note(t!("Running {module}", module = name));
    glue::sim_start(bytes, &eeprom_key(), sim.log_level.get_untracked());
}

/// Stops the module running
pub fn stop(studio: Studio) {
    glue::sim_stop();
    studio.sim.state.set(SimState::Off);
    studio.sim.telemetry.set(None);
    studio.sim.note(t!("Stopped from the panel"));
}

/// Starts the module loaded again (a reset of the board): its EEPROM settings stay
pub fn restart(studio: Studio) {
    let sim = studio.sim;
    if sim.module.get_untracked().is_none() {
        return;
    }
    sim.resets.update(|n| *n += 1);
    sim.state.set(SimState::Starting);
    sim.note(t!("Restarted from the panel"));
    glue::sim_restart();
}

/// Attaches the USB port of the simulator to the local helper, which offers it to the host
/// programs (TCP and WebSocket, and a serial device on Linux and macOS)
pub fn attach_relay(studio: Studio) {
    let Some(url) = studio.helper.sim_device_url() else { return };
    studio.sim.relay.set(RelayLink::Connecting);
    glue::sim_relay_attach(&url);
}

pub fn detach_relay(studio: Studio) {
    studio.sim.relay.set(RelayLink::Off);
    glue::sim_relay_detach();
}

fn size_text(n: u64) -> String {
    studio_core::helper::human_size(n)
}

/// The state line: a badge and what it means
fn state_badge(state: &SimState) -> (&'static str, String) {
    match state {
        SimState::Off => ("badge", t!("stopped")),
        SimState::Starting => ("badge badge-accent", t!("starting\u{2026}")),
        SimState::Running => ("badge badge-ok", t!("running")),
        SimState::Stopped(_) => ("badge badge-warn", t!("halted")),
        SimState::Crashed(_) => ("badge badge-error", t!("crashed")),
    }
}

/// The card of the Flash step for a module of the browser simulator: run it
#[component]
pub fn RunCard(name: String, bytes: Arc<Vec<u8>>) -> impl IntoView {
    let studio = use_studio();
    let sim = studio.sim;
    let size = bytes.len() as u64;
    let module = name.clone();
    let run = move |_| {
        start(studio, module.clone(), &bytes);
        studio.navigate(Route::step(Step::Simulator));
    };
    let same = {
        let name = name.clone();
        move || sim.module.with(|m| m.as_deref() == Some(name.as_str())) && sim.is_running()
    };
    view! {
        <section class="panel" id="section-method-0" data-spy>
            <header class="panel-head"><h2>{t!("Run it in the simulator")}</h2></header>
            <div class="panel-body">
                <dl class="facts">
                    <dt>{t!("Module")}</dt><dd><code>{name.clone()}</code></dd>
                    <dt>{t!("Size")}</dt><dd>{size_text(size)}</dd>
                </dl>
                <ol class="steps small">
                    <li>{t!("Run the module in the simulator (the button below): it starts in this browser, no hardware needed.")}</li>
                    <li>{t!("Its panel (the Simulator tab) shows the machine, the heaters and every pin as they change.")}</li>
                    <li>{t!("Connect with the board console below: it talks to the simulated USB port.")}</li>
                </ol>
                <div class="row-actions">
                    <button class="btn btn-primary" id="sim-run" on:click=run>
                        {move || if same() { t!("Run again (from the start)") } else { t!("Run in the simulator") }}
                    </button>
                    <RouteLink route=Route::step(Step::Simulator) class="btn">
                        {t!("Open the simulator panel \u{2192}")}
                    </RouteLink>
                </div>
            </div>
        </section>
    }
}

/// The Simulator step: the panel
#[component]
pub fn SimulatorPage() -> impl IntoView {
    let studio = use_studio();
    let sim = studio.sim;
    let entries = Signal::derive(move || {
        vec![
            IndexEntry::new("sim-state", t!("Simulator"), None),
            IndexEntry::new("sim-motion", t!("Motion"), None),
            IndexEntry::new("sim-tools", t!("Tools"), None),
            IndexEntry::new("sim-pins", t!("Pins"), None),
            IndexEntry::new("sim-serial", t!("Serial ports"), None),
            IndexEntry::new("sim-hosts", t!("Host programs"), None),
            IndexEntry::new("sim-port1", t!("Serial port 1"), None),
            IndexEntry::new("sim-log", t!("Firmware log"), None),
        ]
    });
    view! {
        <PageHead title=Step::Simulator.label() />
        <div class="with-index">
        <SectionIndex step=Step::Simulator entries=entries />
        <div class="sections sim">
            <StatePanel />
            <Show
                when=move || sim.telemetry.with(Option::is_some)
                fallback=move || view! {
                    <p class="muted small sim-waiting">
                        {move || if sim.is_running() {
                            t!("Waiting for the first report of the simulator\u{2026}")
                        } else {
                            t!("The state shows here while a module runs.")
                        }}
                    </p>
                }
            >
                <div class="sim-grid">
                    <MotionPanel />
                    <ToolsPanel />
                </div>
                <PinsPanel />
                <SerialPanel />
            </Show>
            <HostsPanel />
            <PortConsole />
            <LogPanel />
        </div>
        </div>
    }
}

#[component]
fn StatePanel() -> impl IntoView {
    let studio = use_studio();
    let sim = studio.sim;
    let telemetry = move || sim.telemetry.get();
    let badge = move || {
        let (class, text) = sim.state.with(state_badge);
        view! { <span class=class id="sim-state-badge">{text}</span> }
    };
    let message = move || {
        sim.state.with(|s| match s {
            SimState::Stopped(why) | SimState::Crashed(why) => Some(view! { <p class="small field-error">{why.clone()}</p> }),
            _ => None,
        })
    };
    let no_module = move || sim.module.with(Option::is_none);
    let flags = move || {
        let flags = telemetry().and_then(|t| t.firmware.as_ref().map(|f| f.flags.clone())).unwrap_or_default();
        flags
            .into_iter()
            .map(|flag| {
                let class = match flag.as_str() {
                    "SYS_ALARM" | "SYS_BOOT_FAILURE" => "sim-flag sim-flag-alarm",
                    "SYS_READY" | "ATX_ON" => "sim-flag sim-flag-ok",
                    _ => "sim-flag",
                };
                view! { <li class=class>{flag}</li> }
            })
            .collect_view()
    };
    let eeprom = move || sim.eeprom_bytes.get();
    let forget = move |_| {
        glue::sim_forget_eeprom(&eeprom_key());
        sim.eeprom_bytes.set(0);
        studio.notify(t!("The EEPROM settings of the simulator were forgotten: the next start uses the defaults"));
    };
    view! {
        <section class="panel" id="section-sim-state" data-spy>
            <header class="panel-head">
                <h2>{t!("Simulator")}</h2>
                {badge}
            </header>
            <div class="panel-body">
                {message}
                <Show
                    when=move || !no_module()
                    fallback=move || view! {
                        <p>{t!("No module loaded. Build the firmware of this configuration (Review & build), then run it from the Flash step.")}</p>
                        <RouteLink route=Route::step(Step::Flash) class="btn btn-primary">{t!("Go to Flash \u{2192}")}</RouteLink>
                    }
                >
                    <dl class="facts sim-facts">
                        <dt>{t!("Module")}</dt>
                        <dd><code>{move || sim.module.get().unwrap_or_default()}</code></dd>
                        <dt>{t!("Up")}</dt>
                        <dd id="sim-uptime">{move || telemetry().map(|t| duration(t.uptime_us / 1e6)).unwrap_or_else(|| "\u{2013}".into())}</dd>
                        <dt>{t!("Restarts")}</dt>
                        <dd>{move || sim.resets.get().to_string()}</dd>
                        <dt>{t!("Machine")}</dt>
                        <dd>{move || telemetry().map(|t| t.board.machine.clone()).unwrap_or_else(|| "\u{2013}".into())}</dd>
                        <dt>{t!("Memory")}</dt>
                        <dd>{move || telemetry().map(|t| {
                            let shared = t.firmware.as_ref().map(|f| f.static_bytes).unwrap_or(0);
                            t!("{memory} (module), {shared} of shared state", memory = size_text(t.board.memory_bytes), shared = size_text(shared))
                        }).unwrap_or_else(|| "\u{2013}".into())}</dd>
                        <dt>{t!("Step ticker")}</dt>
                        <dd>{move || telemetry().map(|t| {
                            let state = if t.ticker.running { t!("running") } else { t!("idle") };
                            t!("{state} at {hz} Hz, {ticks} ticks", state = state, hz = t.ticker.hz, ticks = t.ticker.ticks)
                        }).unwrap_or_else(|| "\u{2013}".into())}</dd>
                        <dt>{t!("Watchdog")}</dt>
                        <dd>{move || telemetry().map(|t| t!("{n} pets", n = t.board.watchdog_pets)).unwrap_or_else(|| "\u{2013}".into())}</dd>
                        <dt>{t!("EEPROM")}</dt>
                        <dd>{move || match eeprom() {
                            0 => t!("defaults (nothing saved with M500)"),
                            n => t!("{bytes} saved in this browser", bytes = size_text(u64::from(n))),
                        }}</dd>
                    </dl>
                    <ul class="sim-flags" id="sim-flags" aria-label=t!("Event flags")>{flags}</ul>
                    <div class="row-actions">
                        <Show
                            when=move || sim.is_running()
                            fallback=move || view! {
                                <button class="btn btn-primary" id="sim-start" on:click=move |_| restart(studio)>{t!("Start")}</button>
                            }
                        >
                            <button class="btn" id="sim-reset" on:click=move |_| restart(studio)>{t!("Reset")}</button>
                            <button class="btn" id="sim-stop" on:click=move |_| stop(studio)>{t!("Stop")}</button>
                        </Show>
                        <button
                            class="btn"
                            id="sim-forget-eeprom"
                            disabled=move || eeprom() == 0
                            title=move || if eeprom() == 0 {
                                t!("Nothing to forget: no settings were saved (M500) in this browser")
                            } else {
                                t!("Forget the settings saved with M500: the next start uses the defaults of the build")
                            }
                            on:click=forget
                        >
                            {t!("Forget the EEPROM")}
                        </button>
                        <label class="small">
                            {t!("Log ")}
                            <select
                                id="sim-log-level"
                                name="sim-log-level"
                                on:change=move |ev| {
                                    let level = event_target_value(&ev).parse().unwrap_or(3);
                                    sim.log_level.set(level);
                                    glue::sim_set_log_level(level);
                                }
                            >
                                {[(1u32, "error"), (2, "warn"), (3, "info"), (4, "debug"), (5, "trace")]
                                    .into_iter()
                                    .map(|(level, name)| view! {
                                        <option value=level.to_string() selected=move || sim.log_level.get() == level>{name}</option>
                                    })
                                    .collect_view()}
                            </select>
                        </label>
                    </div>
                </Show>
            </div>
        </section>
    }
}

#[component]
fn MotionPanel() -> impl IntoView {
    let sim = use_studio().sim;
    let motion = move || sim.telemetry.get().and_then(|t| t.firmware.as_ref().and_then(|f| f.motion.clone()));
    let mechanics = move || sim.telemetry.get().map(|t| t.machine.clone()).unwrap_or_default();
    // A top view of the bed: the head where it is, a ring where the planned moves end
    let top_view = move || {
        let m = motion()?;
        let get = |map: &BTreeMap<String, Option<f64>>, axis: &str| map.get(axis).copied().flatten();
        let (w, h) = (get(&m.bounds, "X").filter(|v| *v > 0.0)?, get(&m.bounds, "Y").filter(|v| *v > 0.0)?);
        let point = |map: &BTreeMap<String, Option<f64>>| Some((get(map, "X")?.clamp(0.0, w), h - get(map, "Y")?.clamp(0.0, h)));
        let r = w.max(h) / 40.0;
        let current = point(&m.current);
        let planned = point(&m.planned);
        Some(view! {
            <svg
                class="sim-top"
                viewBox=format!("{:.1} {:.1} {:.1} {:.1}", -r, -r, w + 2.0 * r, h + 2.0 * r)
                role="img"
                aria-label=t!("Top view of the bed: the head and where the planned moves end")
            >
                <rect class="sim-bed" x="0" y="0" width=format!("{w:.1}") height=format!("{h:.1}") />
                {planned.map(|(x, y)| view! { <circle class="sim-planned" cx=format!("{x:.2}") cy=format!("{y:.2}") r=format!("{:.2}", r * 1.4) /> })}
                {current.map(|(x, y)| view! { <circle class="sim-head" cx=format!("{x:.2}") cy=format!("{y:.2}") r=format!("{r:.2}") /> })}
            </svg>
        })
    };
    let rows = move || {
        let Some(m) = motion() else { return ().into_any() };
        let mech = mechanics();
        let names = m.axes();
        let row = move |(i, axis): (usize, String)| {
            let get = |map: &BTreeMap<String, Option<f64>>| map.get(&axis).copied().flatten();
            let endstop = mech.endstops.get(i).copied();
            let limit = match mech.limits.get(i) {
                Some([true, _]) => Some(t!("min")),
                Some([_, true]) => Some(t!("max")),
                _ => None,
            }
            .map(|bound| view! {
                <span class="badge" title=t!("At a bound of its travel (the world bounds): beyond it, the simulator raises a hard limit alarm")>{bound}</span>
            });
            let class = format!("axis-{}", axis.to_ascii_lowercase());
            view! {
                <tr>
                    <th scope="row" class=class>{axis.clone()}</th>
                    <td class="num">{number(get(&m.current), 2)}</td>
                    <td class="num">{number(get(&m.planned), 2)}</td>
                    <td class="num">{mech.motor_steps.get(i).map(|s| s.to_string()).unwrap_or_else(|| "\u{2013}".into())}</td>
                    <td>{match endstop {
                        Some(true) => view! { <span class="sim-led on" title=t!("triggered")></span> }.into_any(),
                        Some(false) => view! { <span class="sim-led" title=t!("open")></span> }.into_any(),
                        None => "\u{2013}".into_any(),
                    }}" "{limit}</td>
                </tr>
            }
        };
        let e_row = m.logical_e.map(|e| {
            let steps: i64 = mech.extruder_steps.iter().sum();
            view! {
                <tr>
                    <th scope="row" class="axis-e">"E"</th>
                    <td class="num">{number(Some(e), 2)}</td>
                    <td class="num">"\u{2013}"</td>
                    <td class="num">{steps.to_string()}</td>
                    <td>"\u{2013}"</td>
                </tr>
            }
        });
        let queue_share = if m.queue_size > 0 { f64::from(m.queued) / f64::from(m.queue_size) } else { 0.0 };
        view! {
            <table class="sim-table">
                <thead>
                    <tr>
                        <th scope="col">{t!("Axis")}</th>
                        <th scope="col" class="num">{t!("Now")}</th>
                        <th scope="col" class="num">{t!("Planned")}</th>
                        <th scope="col" class="num">{t!("Motor steps")}</th>
                        <th scope="col">{t!("End-stop")}</th>
                    </tr>
                </thead>
                <tbody>
                    {names.into_iter().enumerate().map(row).collect_view()}
                    {e_row}
                </tbody>
            </table>
            <div class="sim-meter" title=t!("Moves queued in the planner")>
                <span class="small">{t!("Queue {n}/{size}", n = m.queued, size = m.queue_size)}</span>
                <span class="sim-bar"><span style=bar_width(queue_share)></span></span>
            </div>
            <p class="muted small">
                {if m.absolute { t!("Absolute positioning (G90)") } else { t!("Relative positioning (G91)") }}
                {m.extruder.map(|e| format!(" \u{b7} T{e}"))}
            </p>
        }
        .into_any()
    };
    view! {
        <section class="panel" id="section-sim-motion" data-spy>
            <header class="panel-head"><h2>{t!("Motion")}</h2></header>
            <div class="panel-body sim-motion">
                {top_view}
                <div>{rows}</div>
            </div>
        </section>
    }
}

/// The state of the BLTouch of the simulator: a badge, and what it means
fn probe_badge(state: &str) -> (&'static str, String, String) {
    match state {
        "deployed" => ("badge badge-accent", t!("deployed"), t!("The pin down, ready to touch the bed")),
        "triggered" => ("badge badge-ok", t!("triggered"), t!("The pin touched the bed (until the next command)")),
        "self_test" => ("badge badge-warn", t!("self-test"), t!("Testing itself: the pin up and down")),
        "alarm" => ("badge badge-error", t!("alarm"), t!("It could not deploy (the pin blocked by the bed): its LED blinks until an alarm release")),
        _ => ("badge", t!("stowed"), t!("The pin up")),
    }
}

#[component]
fn ToolsPanel() -> impl IntoView {
    let sim = use_studio().sim;
    let tools_state = move || sim.telemetry.with(|t| t.as_ref().and_then(|t| t.firmware.as_ref()).and_then(|f| f.tools.clone()));
    let active = move || {
        let tools = tools_state()?;
        Some(view! {
            <p class="small" id="sim-active-tool">
                {t!("Active tool: {tool}", tool = format!("T{} \u{b7} {}", tools.active, tools.name(tools.active)))}
            </p>
        })
    };
    // The extruders, the laser/spindle, the coolant and the probe: the active tool marked
    let tools = move || {
        let t = sim.telemetry.get()?;
        let state = t.firmware.as_ref().and_then(|f| f.tools.clone());
        let active_badge = |tool: u32| {
            (state.as_ref().map(|s| s.active) == Some(tool)).then(|| view! { <span class="badge badge-accent">{t!("active")}</span> })
        };
        let mut rows: Vec<AnyView> = Vec::new();
        if let Some(s) = &state {
            for tool in 0..s.extruders.unwrap_or(0) {
                rows.push(
                    view! {
                        <tr>
                            <th scope="row">{format!("T{tool}")}</th>
                            <td>{s.name(tool)}</td>
                            <td>{active_badge(tool)}</td>
                            <td></td>
                        </tr>
                    }
                    .into_any(),
                );
            }
            if let Some(cutter) = &s.cutter {
                let (class, text) = match cutter.mode.as_str() {
                    "M3" => ("badge badge-ok", t!("constant power (M3), {power} %", power = cutter.power)),
                    "M4" => ("badge badge-ok", t!("dynamic power (M4), {power} %", power = cutter.power)),
                    _ => ("badge", t!("off")),
                };
                // What the output emits now (the motion scales it in M4, off over the rapids)
                let output = t.pwm.iter().find(|p| p.name == "LASER").and_then(|p| p.power).unwrap_or(0.0);
                rows.push(
                    view! {
                        <tr>
                            <th scope="row">{format!("T{}", cutter.tool)}</th>
                            <td>{t!("Laser/spindle")}</td>
                            <td><span class=class>{text}</span>" "{active_badge(cutter.tool)}</td>
                            <td>
                                <span class="sim-bar sim-bar-heat" title=t!("Output now: {power} %", power = format!("{:.0}", output * 100.0))>
                                    <span style=bar_width(output)></span>
                                </span>
                            </td>
                        </tr>
                    }
                    .into_any(),
                );
            }
            if let Some(coolant) = &s.coolant {
                let switch = |on: bool, text: String| {
                    view! { <span class=if on { "badge badge-ok" } else { "badge" } title=if on { t!("on") } else { t!("off") }>{text}</span> }
                };
                rows.push(
                    view! {
                        <tr>
                            <th scope="row">"\u{2013}"</th>
                            <td>{t!("Coolant")}</td>
                            <td>{switch(coolant.mist, t!("mist (M7)"))}" "{switch(coolant.flood, t!("flood (M8)"))}</td>
                            <td></td>
                        </tr>
                    }
                    .into_any(),
                );
            }
        }
        if let Some(probe) = &t.probe {
            let (class, text, meaning) = probe_badge(&probe.state);
            let pulse = if probe.pulse_us > 0 { t!("{us} µs", us = probe.pulse_us) } else { t!("no signal") };
            rows.push(
                view! {
                    <tr>
                        <th scope="row">"\u{2013}"</th>
                        <td>{t!("Probe (BLTouch)")}</td>
                        <td><span class=class title=meaning id="sim-probe-state">{text}</span></td>
                        <td class="num muted" title=t!("The width of its last servo pulse")>{pulse}</td>
                    </tr>
                }
                .into_any(),
            );
        }
        (!rows.is_empty()).then(|| view! {
            <table class="sim-table" id="sim-tools">
                <thead>
                    <tr>
                        <th scope="col">{t!("Tool")}</th>
                        <th scope="col">{t!("Name")}</th>
                        <th scope="col">{t!("State")}</th>
                        <th scope="col">{t!("Output")}</th>
                    </tr>
                </thead>
                <tbody>{rows}</tbody>
            </table>
        })
    };
    let heaters = move || {
        let t = sim.telemetry.get()?;
        let firmware = t.firmware.as_ref().map(|f| f.heaters.clone()).unwrap_or_default();
        Some(
            firmware
                .into_iter()
                .map(|h| {
                    // The simulated heater of the same name (its own temperature and the thermistor's)
                    let model = t.heaters.iter().find(|m| m.name == h.name).cloned();
                    let state = match (&h.fault, h.autotune, h.on) {
                        (Some(fault), _, _) => view! { <span class="badge badge-error">{fault.clone()}</span> }.into_any(),
                        (None, true, _) => view! { <span class="badge badge-accent">{t!("autotune")}</span> }.into_any(),
                        (None, false, true) => view! { <span class="badge badge-ok">{t!("on")}</span> }.into_any(),
                        (None, false, false) => view! { <span class="badge">{t!("off")}</span> }.into_any(),
                    };
                    let power = h.power.unwrap_or(0.0) / 100.0;
                    let target = h.target_c.filter(|t| *t > 0.0);
                    view! {
                        <tr>
                            <th scope="row">{h.name.clone()}</th>
                            <td class="num sim-temp">{number(h.temp_c, 1)}</td>
                            <td class="num">{target.map(|t| number(Some(t), 0)).unwrap_or_else(|| "\u{2013}".into())}</td>
                            <td>
                                <span class="sim-bar sim-bar-heat" title=format!("{:.0} %", power * 100.0)>
                                    <span style=bar_width(power)></span>
                                </span>
                            </td>
                            <td class="num muted">{model.map(|m| number(m.temp_c, 1)).unwrap_or_else(|| "\u{2013}".into())}</td>
                            <td>{state}</td>
                        </tr>
                    }
                })
                .collect_view(),
        )
    };
    // The other PWM channels (the fans...): not the probe nor the tools shown above
    let outputs = move || {
        let t = sim.telemetry.get()?;
        let state = t.firmware.as_ref().and_then(|f| f.tools.clone()).unwrap_or_default();
        let shown = |name: &str| match name {
            "PROBE" => true,
            "LASER" => state.cutter.is_some(),
            "COOLANT" => state.coolant.is_some(),
            _ => false,
        };
        let channels: Vec<PwmChannel> = t.pwm.iter().filter(|p| !shown(&p.name)).cloned().collect();
        if channels.is_empty() {
            return None;
        }
        Some(
            channels
                .iter()
                .map(|p| {
                    let power = p.power.unwrap_or(0.0);
                    view! {
                        <div class="sim-output">
                            <span class="small">{p.name.clone()}</span>
                            <span class="sim-bar"><span style=bar_width(power)></span></span>
                            <span class="small num">{format!("{:.0} %", power * 100.0)}</span>
                        </div>
                    }
                })
                .collect_view(),
        )
        .map(|outputs| view! {
            <h3 class="sim-sub">{t!("PWM outputs")}</h3>
            <div class="sim-outputs">{outputs}</div>
        })
    };
    view! {
        <section class="panel" id="section-sim-tools" data-spy>
            <header class="panel-head"><h2>{t!("Tools")}</h2></header>
            <div class="panel-body">
                {active}
                {tools}
                <table class="sim-table" id="sim-heaters">
                    <thead>
                        <tr>
                            <th scope="col">{t!("Heater")}</th>
                            <th scope="col" class="num">{t!("°C")}</th>
                            <th scope="col" class="num">{t!("Target")}</th>
                            <th scope="col">{t!("Power")}</th>
                            <th scope="col" class="num" title=t!("The temperature of the simulated heater (the thermistor lags it)")>{t!("Model")}</th>
                            <th scope="col">{t!("State")}</th>
                        </tr>
                    </thead>
                    <tbody>{heaters}</tbody>
                </table>
                {outputs}
            </div>
        </section>
    }
}

#[component]
fn PinsPanel() -> impl IntoView {
    let sim = use_studio().sim;
    let pins = move || {
        let t = sim.telemetry.get()?;
        Some(
            t.pins
                .iter()
                .map(|p| {
                    let on = p.level != 0;
                    view! {
                        <span class="sim-pin" class:on=on title=t!("Pin {pin}: {level}", pin = p.pin, level = if on { "1" } else { "0" })>
                            <span class="sim-led" class:on=on></span>
                            {p.name.clone()}
                        </span>
                    }
                })
                .collect_view(),
        )
    };
    view! {
        <section class="panel" id="section-sim-pins" data-spy>
            <header class="panel-head"><h2>{t!("Pins")}</h2></header>
            <div class="panel-body">
                <p class="muted small">
                    {t!("Every digital pin the firmware took, as it is now (lit: high). The step pins pulse within a tick: their steps are counted in Motion.")}
                </p>
                <div class="sim-pins" id="sim-pins">{pins}</div>
            </div>
        </section>
    }
}

#[component]
fn SerialPanel() -> impl IntoView {
    let sim = use_studio().sim;
    let rows = move || {
        let t = sim.telemetry.get()?;
        Some(
            t.serial
                .iter()
                .map(|s| {
                    let name = match s.port.as_str() {
                        "usb" => "USB".to_string(),
                        "serial1" => t!("Serial port 1"),
                        "serial2" => t!("Serial port 2"),
                        other => other.to_string(),
                    };
                    let dropped = s.dropped > 0;
                    view! {
                        <tr>
                            <th scope="row">{name}</th>
                            <td class="num">{t!("{bytes}, {lines} lines", bytes = size_text(s.rx_bytes), lines = s.rx_lines)}</td>
                            <td class="num">{t!("{bytes}, {lines} lines", bytes = size_text(s.tx_bytes), lines = s.tx_lines)}</td>
                            <td class="num">{size_text(s.pending)}</td>
                            <td class="num" class:field-error=dropped>{size_text(s.dropped)}</td>
                        </tr>
                    }
                })
                .collect_view(),
        )
    };
    view! {
        <section class="panel" id="section-sim-serial" data-spy>
            <header class="panel-head"><h2>{t!("Serial ports")}</h2></header>
            <div class="panel-body">
                <table class="sim-table">
                    <thead>
                        <tr>
                            <th scope="col">{t!("Port")}</th>
                            <th scope="col" class="num">{t!("Received")}</th>
                            <th scope="col" class="num">{t!("Sent")}</th>
                            <th scope="col" class="num" title=t!("Received, not read by the firmware yet")>{t!("Pending")}</th>
                            <th scope="col" class="num" title=t!("Received while the buffer was full")>{t!("Dropped")}</th>
                        </tr>
                    </thead>
                    <tbody>{rows}</tbody>
                </table>
            </div>
        </section>
    }
}

/// The host programs: where they reach the USB port of the simulator through the local helper
#[component]
fn HostsPanel() -> impl IntoView {
    let studio = use_studio();
    let sim = studio.sim;
    let connected = move || studio.helper.is_connected();
    let body = move || match sim.relay.get() {
        RelayLink::Attached(status) => {
            let address = status.address.clone();
            view! {
                <dl class="facts" id="sim-hosts-addresses">
                    {address.clone().map(|a| view! {
                        <dt>{t!("Pronterface")}</dt><dd><code>{a.clone()}</code></dd>
                        <dt>{t!("Universal G-code Sender")}</dt><dd><code>{format!("tcp://{a}")}</code>" \u{b7} "<code>{format!("ws://{a}")}</code></dd>
                    })}
                    {status.listen_error.clone().map(|e| view! { <dt>{t!("TCP")}</dt><dd class="field-error">{e}</dd> })}
                    {status.serial_device.clone().map(|d| view! {
                        <dt>{t!("Serial device")}</dt>
                        <dd><code>{d}</code>{status.serial_link.clone().map(|l| view! { " \u{b7} " <code>{l}</code> })}</dd>
                    })}
                    <dt>{t!("Connected")}</dt>
                    <dd>{t!("{n} program(s)", n = status.clients)}</dd>
                </dl>
                <p class="muted small">
                    {t!("They share the USB port with the board console: use one host at a time (the replies go to all of them).")}
                </p>
                <div class="row-actions">
                    <button class="btn" id="sim-relay-detach" on:click=move |_| detach_relay(studio)>{t!("Detach")}</button>
                </div>
            }
            .into_any()
        }
        link => {
            let (text, error) = match &link {
                RelayLink::Connecting => (t!("Attaching to the local helper\u{2026}"), false),
                RelayLink::Closed(why) => (t!("The helper is not relaying: {why}", why = why.clone()), true),
                _ => (t!("Not attached."), false),
            };
            let blocker = move || {
                if !connected() {
                    Some(t!("Connect the local helper first (Review & build \u{2192} Local helper)."))
                } else {
                    sim.stopped_reason()
                }
            };
            view! {
                <p class="small" class:field-error=error>{text}</p>
                <p class="muted small">
                    {t!("Through the local helper, Pronterface and Universal G-code Sender reach the USB port of the simulator: \
                     TCP and WebSocket at 127.0.0.1:8899, and a serial device on Linux and macOS (no socat needed).")}
                </p>
                <div class="row-actions">
                    <button
                        class="btn"
                        id="sim-relay-attach"
                        disabled=move || blocker().is_some() || link == RelayLink::Connecting
                        title=blocker
                        on:click=move |_| attach_relay(studio)
                    >
                        {t!("Attach")}
                    </button>
                    <Show when=move || !connected()>
                        <RouteLink route=Route::section(Step::Review, "build") class="btn">{t!("Local helper \u{2192}")}</RouteLink>
                    </Show>
                </div>
            }
            .into_any()
        }
    };
    view! {
        <section class="panel" id="section-sim-hosts" data-spy>
            <header class="panel-head"><h2>{t!("Host programs")}</h2></header>
            <div class="panel-body">{body}</div>
        </section>
    }
}

/// Serial port 1 of the simulator: a terminal of its own (the USB port is the board console's)
#[component]
fn PortConsole() -> impl IntoView {
    let studio = use_studio();
    let sim = studio.sim;
    let has_port = move || studio.has_feature("with-serial-port-1");
    let input = RwSignal::new(String::new());
    let send = move || {
        let text = input.get_untracked();
        if text.trim().is_empty() || !sim.is_running() {
            return;
        }
        sim.port_lines.push(0, format!("> {}", text.trim()));
        glue::sim_send_text(PANEL_PORT, &format!("{}\n", text.trim()));
        input.set(String::new());
    };
    let blocker = move || {
        if !has_port() {
            Some(t!("This build has no serial port 1 (with-serial-port-1)."))
        } else {
            sim.stopped_reason()
        }
    };
    view! {
        <section class="panel" id="section-sim-port1" data-spy>
            <header class="panel-head"><h2>{t!("Serial port 1")}</h2></header>
            <div class="panel-body">
                <p class="muted small">{t!("A second host on the UART of the simulated board. The USB port is the board console's.")}</p>
                <LogView
                    id="sim-port1-log"
                    class=SIM_LINES
                    label=t!("Serial port 1")
                    log=sim.port_lines
                    show=|line| (if line.kind == 0 { "log-cmd" } else { "" }, line.text.clone())
                />
                <CommandLine
                    id="sim-port1-command"
                    name="sim-port1-command"
                    placeholder=t!("G-code, e.g. M105")
                    label=t!("G-code for serial port 1")
                    button="sim-port1-send"
                    input=input
                    blocked=Signal::derive(blocker)
                    on_send=move |_| send()
                />
            </div>
        </section>
    }
}

#[component]
fn LogPanel() -> impl IntoView {
    let sim = use_studio().sim;
    view! {
        <section class="panel" id="section-sim-log" data-spy>
            <header class="panel-head">
                <h2>{t!("Firmware log")}</h2>
                <button class="btn btn-small" id="sim-log-clear" on:click=move |_| sim.log.clear()>{t!("Clear")}</button>
            </header>
            <div class="panel-body">
                <LogView
                    id="sim-log-lines"
                    class=SIM_LINES
                    label=t!("Firmware log")
                    log=sim.log
                    show=|line| {
                        let class = match line.kind {
                            0 => "log-faint",
                            1 => "log-error",
                            2 => "log-warn",
                            _ => "",
                        };
                        (class, line.text.clone())
                    }
                />
            </div>
        </section>
    }
}
