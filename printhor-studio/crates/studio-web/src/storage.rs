//! The workspace kept in the browser: the configuration being edited and the saved ones
//! (`localStorage`: small JSON documents). Every access tolerates a storage that is missing or
//! refuses (private windows): the app then works without persistence.

use leptos::prelude::WithUntracked;
use std::borrow::Cow;
use std::collections::BTreeMap;
use studio_core::BuildSpec;

/// The release channel of this build: `STUDIO_CHANNEL=beta` at build time (the beta published in
/// `/printhor/studio/beta/`), else the stable app
pub fn is_beta() -> bool {
    matches!(option_env!("STUDIO_CHANNEL"), Some("beta"))
}

/// The browser key of a setting. The beta shares its origin, so its `localStorage`, with the stable
/// app: its keys get a prefix of their own, so a change of format in the beta never reaches the
/// stable workspace (and the stable keys stay as they always were)
pub fn key(name: &'static str) -> Cow<'static, str> {
    if is_beta() { Cow::Owned(format!("beta.{name}")) } else { Cow::Borrowed(name) }
}

/// The machine of the configuration being edited, for the progress of its calibration (see
/// `BuildSpec::machine_key`): empty without one
pub fn machine_key(studio: crate::app::Studio) -> String {
    studio.spec.with_untracked(|s| s.as_ref().map(BuildSpec::machine_key).unwrap_or_default())
}

const CURRENT: &str = "printhor-studio.current";
const SAVED: &str = "printhor-studio.saved";

fn local() -> Option<web_sys::Storage> {
    web_sys::window()?.local_storage().ok()?
}

fn get(name: &'static str) -> Option<String> {
    local()?.get_item(&key(name)).ok()?
}

fn set(name: &'static str, value: &str) {
    if let Some(storage) = local() {
        let _ = storage.set_item(&key(name), value);
    }
}

fn remove(name: &'static str) {
    if let Some(storage) = local() {
        let _ = storage.remove_item(&key(name));
    }
}

pub fn load_current() -> Option<BuildSpec> {
    BuildSpec::from_json(&get(CURRENT)?).ok()
}

pub fn store_current(spec: Option<&BuildSpec>) {
    match spec {
        Some(spec) => set(CURRENT, &spec.to_json()),
        None => remove(CURRENT),
    }
}

/// Saved configurations, by name
pub fn load_saved() -> BTreeMap<String, BuildSpec> {
    get(SAVED).and_then(|json| serde_json::from_str(&json).ok()).unwrap_or_default()
}

pub fn store_saved(saved: &BTreeMap<String, BuildSpec>) {
    if let Ok(json) = serde_json::to_string(saved) {
        set(SAVED, &json);
    }
}

const LANG: &str = "printhor-studio.lang";
const ADVANCED: &str = "printhor-studio.advanced";

/// The language picked by the user (`None`: the browser's)
pub fn load_lang() -> Option<studio_core::i18n::Lang> {
    get(LANG).and_then(|code| studio_core::i18n::Lang::from_code(&code))
}

pub fn store_lang(lang: studio_core::i18n::Lang) {
    set(LANG, lang.code());
}

pub fn load_advanced() -> bool {
    get(ADVANCED).as_deref() == Some("1")
}

pub fn store_advanced(on: bool) {
    set(ADVANCED, if on { "1" } else { "0" });
}

const HELPER: &str = "printhor-studio.helper";

#[derive(serde::Serialize, serde::Deserialize, Default)]
struct HelperSettings {
    address: String,
    token: String,
}

/// The address and the token of the local helper (empty when never connected)
pub fn load_helper() -> (String, String) {
    let settings: HelperSettings = get(HELPER).and_then(|json| serde_json::from_str(&json).ok()).unwrap_or_default();
    (settings.address, settings.token)
}

pub fn store_helper(address: &str, token: &str) {
    if token.is_empty() {
        remove(HELPER);
    } else if let Ok(json) = serde_json::to_string(&HelperSettings { address: address.into(), token: token.into() }) {
        set(HELPER, &json);
    }
}

const VERIFY_DONE: &str = "printhor-studio.verify-done";

/// The sections of Verify and adjust marked done, by machine (the name of its configuration)
pub fn load_verify_done(machine: &str) -> std::collections::BTreeSet<String> {
    let all: BTreeMap<String, std::collections::BTreeSet<String>> =
        get(VERIFY_DONE).and_then(|json| serde_json::from_str(&json).ok()).unwrap_or_default();
    all.get(machine).cloned().unwrap_or_default()
}

pub fn store_verify_done(machine: &str, done: &std::collections::BTreeSet<String>) {
    let mut all: BTreeMap<String, std::collections::BTreeSet<String>> =
        get(VERIFY_DONE).and_then(|json| serde_json::from_str(&json).ok()).unwrap_or_default();
    if done.is_empty() {
        all.remove(machine);
    } else {
        all.insert(machine.to_string(), done.clone());
    }
    if let Ok(json) = serde_json::to_string(&all) {
        set(VERIFY_DONE, &json);
    }
}

const EXTRUSION: &str = "printhor-studio.extrusion";

/// The line of the extrusion calculator (Steps per mm, FDM), as typed: `None` is the default (the
/// line width: the nozzle; the filament: the one of the build). One for every machine: it is the
/// line the user prints, not a setting of the firmware
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, Default, PartialEq)]
pub struct ExtrusionLine {
    pub layer: Option<String>,
    pub width: Option<String>,
    pub nozzle: Option<String>,
    pub filament: Option<String>,
    /// The motion axis (`None`: X)
    #[serde(default)]
    pub axis: Option<String>,
    /// The lines to tune for (`straight`, `diagonal`; `None`: both)
    #[serde(default)]
    pub target: Option<String>,
}

pub fn load_extrusion() -> ExtrusionLine {
    get(EXTRUSION).and_then(|json| serde_json::from_str(&json).ok()).unwrap_or_default()
}

pub fn store_extrusion(line: &ExtrusionLine) {
    match serde_json::to_string(line) {
        Ok(json) if *line != ExtrusionLine::default() => set(EXTRUSION, &json),
        _ => remove(EXTRUSION),
    }
}

const RUN_CURRENT: &str = "printhor-studio.run-current";

/// The inputs of the run current calculator (Stepper drivers), as typed: `None` is the default.
/// One for every machine, by axis: what moves on it, the motor; the supply and the margin shared
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, Default, PartialEq)]
pub struct RunCurrentInputs {
    /// The motion axis shown (`None`: X)
    #[serde(default)]
    pub axis: Option<String>,
    #[serde(default)]
    pub supply: Option<String>,
    #[serde(default)]
    pub margin: Option<String>,
    #[serde(default)]
    pub axes: BTreeMap<String, RunCurrentAxis>,
}

/// The inputs of an axis of the run current calculator
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, Default, PartialEq)]
#[serde(default)]
pub struct RunCurrentAxis {
    pub mass: Option<String>,
    pub guide: Option<String>,
    pub friction: Option<String>,
    pub drive: Option<String>,
    pub diameter: Option<String>,
    pub motors: Option<String>,
    pub wiring: Option<String>,
    pub speed: Option<String>,
    pub accel: Option<String>,
    pub motor: Option<String>,
    pub steps: Option<String>,
    pub torque: Option<String>,
    pub current: Option<String>,
    pub resistance: Option<String>,
    pub inductance: Option<String>,
    pub inertia: Option<String>,
}

pub fn load_run_current() -> RunCurrentInputs {
    get(RUN_CURRENT).and_then(|json| serde_json::from_str(&json).ok()).unwrap_or_default()
}

pub fn store_run_current(inputs: &RunCurrentInputs) {
    match serde_json::to_string(inputs) {
        Ok(json) if *inputs != RunCurrentInputs::default() => set(RUN_CURRENT, &json),
        _ => remove(RUN_CURRENT),
    }
}

const PRINT_TESTS: &str = "printhor-studio.print-tests";

/// The settings of the calibration tests of a machine: the common ones and those of each test changed
/// from its defaults (by the id of the test)
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, Default, PartialEq)]
pub struct PrintTests {
    pub common: Option<studio_core::print_tests::Common>,
    pub setups: BTreeMap<String, studio_core::print_tests::TestSetup>,
    /// The tests the user marked done (by id)
    #[serde(default)]
    pub done: std::collections::BTreeSet<String>,
    /// The settings of the laser focus test, changed from its defaults (`with-laser-or-spindle`)
    #[serde(default)]
    pub laser: Option<studio_core::laser_tests::LaserSetup>,
    /// The settings of the laser power test, changed from its defaults
    #[serde(default)]
    pub laser_power: Option<studio_core::laser_tests::LaserPowerSetup>,
    /// The settings of the laser cut test on a print, changed from its defaults (a 3D printer with
    /// a laser)
    #[serde(default)]
    pub print_cut: Option<studio_core::print_cut::CutSetup>,
    /// What was measured on the ringing test: kept until the firmware has the input shaping to apply
    /// it
    #[serde(default)]
    pub ringing: Option<studio_core::print_tests::RingingMeasure>,
}

/// The settings of the calibration tests, by machine (the name of its configuration)
pub fn load_print_tests(machine: &str) -> PrintTests {
    let all: BTreeMap<String, PrintTests> = get(PRINT_TESTS).and_then(|json| serde_json::from_str(&json).ok()).unwrap_or_default();
    all.get(machine).cloned().unwrap_or_default()
}

pub fn store_print_tests(machine: &str, tests: &PrintTests) {
    let mut all: BTreeMap<String, PrintTests> = get(PRINT_TESTS).and_then(|json| serde_json::from_str(&json).ok()).unwrap_or_default();
    all.insert(machine.to_string(), tests.clone());
    if let Ok(json) = serde_json::to_string(&all) {
        set(PRINT_TESTS, &json);
    }
}

const BED_SCREWS: &str = "printhor-studio.bed-screws";

/// The leveling screws of the bed of a machine (the name of its configuration): their thread, the
/// way their knobs turn and where they are
pub fn load_bed_screws(machine: &str) -> studio_core::verify::BedScrews {
    let all: BTreeMap<String, studio_core::verify::BedScrews> = get(BED_SCREWS).and_then(|json| serde_json::from_str(&json).ok()).unwrap_or_default();
    all.get(machine).cloned().unwrap_or_default()
}

pub fn store_bed_screws(machine: &str, screws: &studio_core::verify::BedScrews) {
    let mut all: BTreeMap<String, studio_core::verify::BedScrews> = get(BED_SCREWS).and_then(|json| serde_json::from_str(&json).ok()).unwrap_or_default();
    all.insert(machine.to_string(), screws.clone());
    if let Ok(json) = serde_json::to_string(&all) {
        set(BED_SCREWS, &json);
    }
}

/// What is kept of a machine by the name of its configuration (the sections marked done, the
/// calibration tests, the bed screws) follows the configuration renamed: what the new name had
/// (one deleted) goes
pub fn rename_machine(old: &str, new: &str) {
    for name in [VERIFY_DONE, PRINT_TESTS, BED_SCREWS] {
        let Some(mut all) = get(name).and_then(|json| serde_json::from_str::<BTreeMap<String, serde_json::Value>>(&json).ok()) else {
            continue;
        };
        match all.remove(old) {
            Some(kept) => {
                all.insert(new.to_string(), kept);
            }
            None if all.remove(new).is_some() => {}
            None => continue,
        }
        if let Ok(json) = serde_json::to_string(&all) {
            set(name, &json);
        }
    }
}

const SYNCED: &str = "printhor-studio.synced";

/// What the last build and the board have of a configuration: the fingerprints
/// (`BuildSpec::fingerprint`) of the configuration last built and of the one last flashed; empty
/// when unknown (never built, a firmware of another origin)
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, Default, PartialEq)]
pub struct Synced {
    pub built: String,
    pub flashed: String,
}

/// [Synced] by configuration (its name; empty for one not saved yet)
pub fn load_synced() -> BTreeMap<String, Synced> {
    get(SYNCED).and_then(|json| serde_json::from_str(&json).ok()).unwrap_or_default()
}

pub fn store_synced(synced: &BTreeMap<String, Synced>) {
    if let Ok(json) = serde_json::to_string(synced) {
        set(SYNCED, &json);
    }
}

const PREBUILT_URL: &str = "printhor-studio.prebuilt-url";

/// Where the prebuilt firmwares are read from (ends with `/`): the `firmware-builds` branch of the
/// repository, or another address kept under `printhor-studio.prebuilt-url` (a fork, a local
/// server to try a publication)
pub fn prebuilt_base_url() -> String {
    match get(PREBUILT_URL).map(|u| u.trim().to_string()).filter(|u| !u.is_empty()) {
        Some(url) if url.ends_with('/') => url,
        Some(url) => format!("{url}/"),
        None => studio_core::prebuilt::PUBLISH_BASE_URL.to_string(),
    }
}
