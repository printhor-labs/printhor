//! The application shell: shared state, the routes, the header (always visible: brand, steps,
//! summary of the choices, 3D schematic) and the scrolling page below it.

use leptos::prelude::*;
use leptos::task::spawn_local;
use std::collections::BTreeMap;
use std::sync::Arc;
use studio_core::footprint::{self, Estimate, Footprint};
use studio_core::helper::BuildState;
use studio_core::i18n::{self, Lang};
use studio_core::machine::Purpose;
use studio_core::validate::Issue;
use studio_core::spec::ResolvedSpec;
use studio_core::validate::{self, Severity};
use studio_core::{BuildSpec, Catalog};

use crate::pages::{
    BoardPage, FeaturesPage, FlashPage, KinematicsPage, ParamsPage, PurposePage, ReviewPage, RouteLink, TestsPage, VerifyPage,
};
use crate::route::{Need, Route, Step};
use crate::console::{Console, ConsolePanel, ConsoleToggle};
use crate::helper::{self, Helper};
use crate::importer::ImportButton;
use crate::prebuilt::{LoadedPrebuilt, PrebuiltButton};
use crate::schematic::{Schematic, TestPreview};
use crate::{glue, storage, version};

/// The size of a real build of a configuration (the prebuilt firmware loaded, the build of the
/// helper): it prevails over the estimate while the configuration is the one built
#[derive(Clone, Debug, PartialEq)]
pub struct BuiltSize {
    /// [BuildSpec::fingerprint] of the configuration built
    pub fingerprint: String,
    /// The image from the application base (as the estimate)
    pub flash: u64,
    /// Where its code ends, from the application base: `None` for a BIN image without it in its
    /// build description
    pub code: Option<u64>,
    /// Static RAM (data + bss): `None` for a BIN image without its build description (a prebuilt
    /// firmware published before they told it)
    pub ram: Option<u64>,
    /// The firmware (its file name)
    pub name: String,
}

/// A firmware loaded for flashing
#[derive(Clone, Debug)]
pub struct LoadedFile {
    pub name: String,
    pub bytes: Arc<Vec<u8>>,
    /// [BuildSpec::fingerprint] of the configuration it was built from: known for the build of
    /// the helper and a prebuilt firmware, not for a file loaded by hand
    pub fingerprint: Option<String>,
}

/// The state shared by every page (cheap to copy: signals)
#[derive(Clone, Copy)]
pub struct Studio {
    pub catalog: RwSignal<Option<Arc<Catalog>>>,
    pub catalog_error: RwSignal<Option<String>>,
    /// Measured flash/RAM of builds (`footprint.json`, optional): the estimates
    pub footprint: RwSignal<Option<Arc<Footprint>>>,
    /// The configuration being edited (`None` until a board is picked)
    pub spec: RwSignal<Option<BuildSpec>>,
    pub saved: RwSignal<BTreeMap<String, BuildSpec>>,
    /// Where the app is (follows `location.hash`)
    pub route: RwSignal<Route>,
    /// Bumped to scroll to the current route again (a link to where we already are)
    pub scroll_seq: RwSignal<u32>,
    /// The section at the top of the page while scrolling (`section-<id>`)
    pub section: RwSignal<String>,
    /// The parameter under the pointer or the keyboard focus (highlighted in the schematic)
    pub hot: RwSignal<Option<String>>,
    /// The advanced view: the low-level options of every page (remembered)
    pub advanced: RwSignal<bool>,
    /// The language of the texts (the browser's, or the one picked)
    pub lang: RwSignal<Lang>,
    /// A new version of the app waits to be activated
    pub update_ready: RwSignal<bool>,
    /// The browser offers installing the app
    pub can_install: RwSignal<bool>,
    pub online: RwSignal<bool>,
    /// The height of the schematic in the header (px) set with its slider; `None`: the default of
    /// the screen (`--schematic-h` of the stylesheet)
    pub schematic_h: RwSignal<Option<f64>>,
    /// The 3D schematic shows in the header (the button at the right of the preferences; shown by
    /// default, remembered)
    pub schematic_shown: RwSignal<bool>,
    /// The board console shows in the sidebar at the right of the page (computers: its button in
    /// the header; hidden by default, remembered)
    pub console_shown: RwSignal<bool>,
    /// A phone: the page, the 3D schematic and the console on tabs (known once, at start: a narrow
    /// window of a computer keeps the layout of a computer)
    pub phone: bool,
    /// The tab shown on a phone
    pub phone_tab: RwSignal<PhoneTab>,
    /// The prints of the calibration tests whose eye is pressed (beside their titles): drawn in the
    /// schematic while their page is open (by key: the test, and its single result or its row)
    pub shown_tests: RwSignal<std::collections::BTreeSet<String>>,
    /// What those prints make, drawn in the schematic (kept by the page of the tests)
    pub previews: RwSignal<Vec<TestPreview>>,
    pub firmware: RwSignal<Option<LoadedFile>>,
    /// The prebuilt firmware loaded (see `crate::prebuilt`): a build of the configuration
    pub prebuilt: RwSignal<Option<LoadedPrebuilt>>,
    /// The size of the last real build of a configuration (see [Studio::built_size])
    pub built: RwSignal<Option<BuiltSize>>,
    /// What the last build and the board have of each configuration (see [Studio::modified])
    pub synced: RwSignal<BTreeMap<String, storage::Synced>>,
    pub notice: RwSignal<Option<String>>,
    /// The local build helper: connection, builds, log
    pub helper: Helper,
    /// The board console (Web Serial)
    pub console: Console,
    /// The browser simulator (the `wasm` board)
    pub sim: crate::sim::Simulator,
}

pub fn use_studio() -> Studio {
    expect_context::<Studio>()
}

impl Studio {
    /// Shows the board console: its sidebar on a computer, its tab on a phone
    pub fn show_console(&self) {
        match self.phone {
            true => self.phone_tab.set(PhoneTab::Console),
            false => self.console_shown.set(true),
        }
    }

    /// Runs `f` on the resolved configuration (tracks the catalog and the specification)
    pub fn with_resolved<R>(&self, f: impl FnOnce(&ResolvedSpec) -> R) -> Option<R> {
        let catalog = self.catalog.get()?;
        self.spec.with(|spec| {
            let spec = spec.as_ref()?;
            spec.resolve(&catalog).ok().map(|r| f(&r))
        })
    }

    pub fn update_spec(&self, f: impl FnOnce(&mut BuildSpec)) {
        self.spec.update(|spec| {
            if let Some(spec) = spec {
                f(spec);
            }
        });
    }

    /// Changes the configuration with the catalog at hand: the values set against the defaults of
    /// the build (`BuildSpec::set_value`)
    pub fn update_spec_with_catalog(&self, f: impl FnOnce(&mut BuildSpec, &Catalog)) {
        let Some(catalog) = self.catalog.get_untracked() else { return };
        self.update_spec(|s| f(s, &catalog));
    }

    /// Whether the build has a feature (tracks the configuration)
    pub fn has_feature(&self, feature: &str) -> bool {
        self.with_resolved(|r| r.has_feature(feature)).unwrap_or(false)
    }

    /// The estimated flash/RAM of the configuration (tracks it), `None` without measurements
    pub fn estimate(&self) -> Option<Estimate> {
        let footprint = self.footprint.get()?;
        self.with_resolved(|r| footprint::estimate(&footprint, r)).flatten()
    }

    /// The estimate of another specification (a choice not made yet)
    pub fn estimate_of(&self, spec: &BuildSpec) -> Option<Estimate> {
        let footprint = self.footprint.get()?;
        let catalog = self.catalog.get()?;
        let r = spec.resolve(&catalog).ok()?;
        footprint::estimate(&footprint, &r)
    }

    /// Whether the configuration changed since the last build (`Step::Review`) or since the
    /// firmware on the board (`Step::Flash`) (tracks both): what is left to do for the changes to
    /// reach the board
    pub fn modified(&self, step: Step) -> bool {
        let Some((key, fingerprint)) = self.spec.with(|s| s.as_ref().map(|s| (s.name.clone(), s.fingerprint()))) else { return false };
        self.synced.with(|m| {
            m.get(&key).is_some_and(|r| match step {
                Step::Review => r.built != fingerprint,
                Step::Flash => r.flashed != fingerprint,
                _ => false,
            })
        })
    }

    /// Changes what is known of the configuration being edited (a record is made if it has none:
    /// nothing known)
    fn update_synced(&self, f: impl FnOnce(&mut storage::Synced)) {
        let Some(key) = self.spec.with_untracked(|s| s.as_ref().map(|s| s.name.clone())) else { return };
        self.synced.update(|m| f(m.entry(key).or_default()));
    }

    /// The configuration with this fingerprint was built (by the helper, or a prebuilt firmware)
    pub fn mark_built(&self, fingerprint: String) {
        self.update_synced(|r| r.built = fingerprint);
    }

    /// The configuration being edited was built by hand (its "Mark done")
    pub fn mark_built_by_hand(&self) {
        if let Some(fingerprint) = self.spec.with_untracked(|s| s.as_ref().map(|s| s.fingerprint())) {
            self.mark_built(fingerprint);
        }
    }

    /// The board runs the configuration being edited, flashed by hand (its "Mark done"): built too
    pub fn mark_flashed_by_hand(&self) {
        if let Some(fingerprint) = self.spec.with_untracked(|s| s.as_ref().map(|s| s.fingerprint())) {
            self.update_synced(|r| {
                r.built = fingerprint.clone();
                r.flashed = fingerprint;
            });
        }
    }

    /// The app flashed the firmware loaded: the board runs the configuration it was built from,
    /// when known
    pub fn record_flash(&self) {
        if let Some(fingerprint) = self.firmware.with_untracked(|f| f.as_ref().and_then(|f| f.fingerprint.clone())) {
            self.update_synced(|r| r.flashed = fingerprint);
        }
    }

    /// The configuration being edited is new (another board, imported from another firmware):
    /// neither built nor on the board
    pub fn forget_synced(&self) {
        self.update_synced(|r| *r = storage::Synced::default());
    }

    /// Records the size of a real build (its firmware, `None` if not valid) of the configuration
    /// with this fingerprint
    pub fn record_build(&self, fingerprint: String, name: &str, firmware: Option<&studio_core::image::Firmware>) {
        self.mark_built(fingerprint.clone());
        let Some(memory) = self.with_resolved(|r| r.board.memory) else { return };
        self.built.set(firmware.map(|fw| {
            let report = fw.size_report(&memory);
            BuiltSize {
                fingerprint,
                flash: u64::from(report.flash_bytes),
                code: report.code_bytes.map(u64::from),
                ram: fw.static_ram_known().then_some(u64::from(report.ram_bytes)),
                name: name.to_string(),
            }
        }));
    }

    /// The size of the real build of the configuration being edited (tracks both): `None` without
    /// one, or once the configuration changed
    pub fn built_size(&self) -> Option<BuiltSize> {
        let current = self.spec.with(|s| s.as_ref().map(|s| s.fingerprint()))?;
        self.built.with(|b| b.clone().filter(|b| b.fingerprint == current))
    }

    /// The flash and RAM the board has for the firmware: (flash, RAM)
    pub fn capacity(&self) -> Option<(u32, u32)> {
        self.with_resolved(|r| (r.board.memory.app_capacity(), r.board.memory.ram_size))
    }

    /// The warnings of the size (flash, RAM, features that did not build, the code past the first
    /// flash bank of an STM32G0B1). The real build of the configuration, when there is one,
    /// prevails over the estimate: an estimate that is off warns of nothing the build does not have
    pub fn footprint_issues(&self) -> Vec<Issue> {
        let estimate = self.estimate();
        let built = self.built_size();
        let ((flash, code), mut issues) = match (estimate, &built) {
            (Some(mut e), Some(b)) => {
                e.flash = b.flash;
                // The estimate of the static RAM stands when the build does not tell it
                e.ram = b.ram.unwrap_or(e.ram);
                e.exact = true;
                // Not what the measured builds tell any more: the real one built
                e.failing.clear();
                ((b.flash, b.code), footprint::real_issues(&e))
            }
            (Some(e), None) => ((e.flash, e.code), footprint::issues(&e)),
            (None, Some(b)) => {
                let Some((flash_capacity, ram_capacity)) = self.capacity() else { return Vec::new() };
                ((b.flash, b.code), footprint::real_issues(&footprint::Estimate::built(b.flash, b.ram.unwrap_or(0), flash_capacity, ram_capacity)))
            }
            (None, None) => return Vec::new(),
        };
        if let Some(bank) = self.with_resolved(|r| validate::flash_bank_issue(r.board, flash, code)).flatten() {
            issues.push(bank);
        }
        issues
    }

    /// The purpose of the configuration (chosen, or inferred from an older configuration)
    pub fn purpose(&self) -> Option<Purpose> {
        let catalog = self.catalog.get()?;
        self.spec.with(|s| s.as_ref().and_then(|s| s.effective_purpose(&catalog)))
    }

    /// The board of the configuration is the browser simulator (tracks it)
    pub fn is_simulator_board(&self) -> bool {
        let Some(catalog) = self.catalog.get() else { return false };
        self.spec.with(|s| s.as_ref().and_then(|s| catalog.board(&s.board)).is_some_and(|b| b.is_simulator()))
    }

    /// The tab of the simulator panel shows: with the simulator board, or a module loaded
    pub fn simulator_shown(&self) -> bool {
        self.is_simulator_board() || self.sim.module.with(Option::is_some)
    }

    /// Whether the decisions a step needs are made
    pub fn step_enabled(&self, step: Step) -> bool {
        self.step_blocked(step).is_none()
    }

    /// Why a step cannot be opened yet, if it cannot (the tooltip of its link)
    pub fn step_blocked(&self, step: Step) -> Option<String> {
        match step.needs() {
            Need::Nothing => None,
            Need::Board => self.spec.with(|s| s.is_none()).then(|| t!("Pick a board first ({step}).", step = Step::Board.label())),
            Need::Purpose => self.purpose().is_none().then(|| t!("Pick what the machine is for first ({step}).", step = Step::Purpose.label())),
        }
    }

    /// Goes to a route: through the hash (history, back button), or scrolls again if already there
    pub fn navigate(&self, route: Route) {
        if let (Some(item), Some(catalog)) = (&route.item, self.catalog.get_untracked()) {
            // A hidden (advanced) parameter or feature is shown when something links to it
            let purpose = self.spec.with_untracked(|s| s.as_ref().and_then(|s| s.effective_purpose(&catalog)));
            let board = self.spec.with_untracked(|s| s.as_ref().and_then(|s| catalog.board(&s.board).cloned()));
            let hidden_feature = route.step == Step::Features
                && catalog.feature(item).is_some()
                && board.is_some_and(|b| studio_core::machine::feature_is_advanced(&b, purpose, item));
            if catalog.param(item).is_some_and(|p| p.advanced) || hidden_feature {
                self.advanced.set(true);
            }
        }
        let href = route.href();
        if glue::current_hash() == href {
            self.route.set(route);
            self.scroll_seq.update(|n| *n += 1);
        } else {
            glue::set_hash(&href);
        }
    }

    /// A notice (toast) that goes away by itself after 2 s (a newer one restarts the count)
    pub fn notify(&self, text: impl Into<String>) {
        let text = text.into();
        self.notice.set(Some(text.clone()));
        let notice = self.notice;
        leptos::prelude::set_timeout(
            move || {
                if notice.try_get_untracked().flatten().as_deref() == Some(text.as_str()) {
                    notice.set(None);
                }
            },
            std::time::Duration::from_secs(2),
        );
    }

    /// Copies a text to the clipboard, and says how it went (a notice)
    pub fn copy_and_notify(&self, text: String) {
        let studio = *self;
        spawn_local(async move {
            match glue::copy(&text).await {
                Ok(()) => studio.notify(t!("Copied to the clipboard")),
                Err(error) => studio.notify(t!("Copy failed: {error}", error = error)),
            }
        });
    }

    /// Adapts the configuration being edited to a catalog whose profiles changed (see
    /// `BuildSpec::adapt_to`), and says so
    pub fn adapt_spec(&self, catalog: &Catalog) {
        let Some(mut spec) = self.spec.get_untracked() else { return };
        let old = spec.profile.clone();
        // Features printhor no longer has: left out silently (the same firmware, the same
        // fingerprint)
        let retired = spec.drop_retired_features();
        if spec.adapt_to(catalog) {
            if spec.profile == old {
                // Only the bus of the SD card (a configuration saved before the board had its own)
                self.notify(t!("The SD card of this board is on its own bus: the features of the other bus were taken out of the configuration."));
            } else {
                self.notify(t!(
                    "The profile `{old}` no longer exists in the checkout: the configuration now uses `{new}` (its purpose, features and parameters are kept).",
                    old = old,
                    new = spec.profile
                ));
            }
            self.spec.set(Some(spec));
        } else if retired {
            self.spec.set(Some(spec));
        }
    }

    /// Forgets the configuration being edited (board, purpose, features, parameters) and the
    /// firmware loaded, back to the first step. The saved configurations, the helper connection and
    /// the preferences (language, advanced view) stay
    pub fn start_over(&self) {
        self.spec.set(None);
        self.firmware.set(None);
        self.prebuilt.set(None);
        self.built.set(None);
        self.helper.build.set(None);
        self.helper.log.clear();
        self.helper.refusal.set(None);
        self.helper.picotool_run.set(None);
        self.helper.probe_run.set(None);
        // The schematic too: its default size (and view, see `Schematic`)
        self.schematic_h.set(None);
        self.navigate(Route::step(Step::Board));
        self.notify(t!("Started over: pick your board."));
    }

    /// Persists the configuration being edited under a name, with a description (over a saved
    /// one of that name, if any), and asks once for persistent storage
    pub fn save_as(&self, name: &str, description: &str) {
        let Some(mut spec) = self.spec.get_untracked() else { return };
        spec.name = name.to_string();
        spec.description = description.to_string();
        self.spec.set(Some(spec.clone()));
        self.saved.update(|saved| {
            saved.insert(name.to_string(), spec);
        });
        storage::store_saved(&self.saved.get_untracked());
        spawn_local(async {
            glue::persist().await;
        });
        self.notify(t!("Saved \u{201c}{name}\u{201d} in this browser", name = name));
    }

    /// Renames the configuration being edited, a saved one (to a name no other has): its saved copy
    /// and what is kept of it by its name (built and flashed, the sections of Verify and adjust
    /// marked done, the calibration tests, the bed screws) follow, its changes not saved stay
    pub fn rename_current(&self, name: &str) {
        let Some(old) = self.spec.with_untracked(|s| s.as_ref().map(|s| s.name.clone())) else { return };
        if old.is_empty() || old == name || self.saved.with_untracked(|saved| !saved.contains_key(&old) || saved.contains_key(name)) {
            return;
        }
        self.saved.update(|saved| {
            if let Some(mut spec) = saved.remove(&old) {
                spec.name = name.to_string();
                saved.insert(name.to_string(), spec);
            }
        });
        storage::store_saved(&self.saved.get_untracked());
        // Before the configuration takes the name (a record of its own, see `App`)
        self.synced.update(|m| match m.remove(&old) {
            Some(record) => {
                m.insert(name.to_string(), record);
            }
            None => {
                m.remove(name);
            }
        });
        storage::rename_machine(&old, name);
        self.spec.update(|s| {
            if let Some(s) = s {
                s.name = name.to_string();
            }
        });
        self.notify(t!("Renamed \u{201c}{old}\u{201d} to \u{201c}{name}\u{201d}", old = old, name = name));
    }

    /// Changes the description of the configuration being edited, and of its saved copy if it is a
    /// saved one (its changes not saved stay)
    pub fn describe_current(&self, description: &str) {
        let Some(name) = self.spec.with_untracked(|s| s.as_ref().filter(|s| s.description != description).map(|s| s.name.clone())) else {
            return;
        };
        self.spec.update(|s| {
            if let Some(s) = s {
                s.description = description.to_string();
            }
        });
        if self.saved.with_untracked(|saved| saved.contains_key(&name)) {
            self.saved.update(|saved| {
                if let Some(spec) = saved.get_mut(&name) {
                    spec.description = description.to_string();
                }
            });
            storage::store_saved(&self.saved.get_untracked());
        }
    }

    /// Saves a copy of the configuration being edited (its changes included) under a new name,
    /// which is edited from then on: the original stays as saved. The name of the copy
    pub fn duplicate_current(&self) -> Option<String> {
        let (name, description) = self.spec.with_untracked(|s| s.as_ref().map(|s| (s.name.clone(), s.description.clone())))?;
        let taken = |copy: &String| self.saved.with_untracked(|saved| saved.contains_key(copy));
        let mut copy = t!("{name} (copy)", name = name);
        let mut n = 2;
        while taken(&copy) {
            copy = t!("{name} (copy {n})", name = name, n = n);
            n += 1;
        }
        self.save_as(&copy, &description);
        self.notify(t!("Copied to \u{201c}{name}\u{201d}: the copy is the one being edited.", name = copy));
        Some(copy)
    }

    /// Drops the changes of the configuration being edited: back to how it is saved
    pub fn discard_changes(&self) {
        let Some(name) = self.spec.with_untracked(|s| s.as_ref().map(|s| s.name.clone())) else { return };
        let Some(spec) = self.saved.with_untracked(|saved| saved.get(&name).cloned()) else { return };
        self.spec.set(Some(spec));
        self.notify(t!("Discarded the changes of \u{201c}{name}\u{201d}", name = name));
    }

    /// Edits a saved configuration (it replaces the one being edited)
    pub fn load_saved(&self, name: &str) {
        let Some(spec) = self.saved.with_untracked(|saved| saved.get(name).cloned()) else { return };
        self.spec.set(Some(spec));
        self.notify(t!("Loaded \u{201c}{name}\u{201d}", name = name));
    }

    /// Deletes a saved configuration (the one being edited stays)
    pub fn delete_saved(&self, name: &str) {
        self.saved.update(|saved| {
            saved.remove(name);
        });
        storage::store_saved(&self.saved.get_untracked());
        self.notify(t!("Deleted \u{201c}{name}\u{201d}", name = name));
    }

    /// Whether the configuration being edited is the one saved under its name, unchanged
    pub fn current_saved(&self) -> bool {
        self.spec.with(|s| s.as_ref().is_some_and(|s| !s.name.is_empty() && self.saved.with(|saved| saved.get(&s.name) == Some(s))))
    }
}

#[component]
pub fn App() -> impl IntoView {
    // The language chosen (remembered, else the browser's) is shown once its texts are in: the page
    // waits for them (see `show_lang`), in English meanwhile
    let wanted = storage::load_lang().unwrap_or_else(|| Lang::negotiate([glue::browser_languages().as_str()]));
    let texts_ready = RwSignal::new(i18n::has_table(wanted));
    let studio = Studio {
        catalog: RwSignal::new(None),
        catalog_error: RwSignal::new(None),
        footprint: RwSignal::new(None),
        spec: RwSignal::new(storage::load_current()),
        saved: RwSignal::new(storage::load_saved()),
        route: RwSignal::new(Route::parse(&glue::current_hash())),
        scroll_seq: RwSignal::new(0),
        section: RwSignal::new(String::new()),
        hot: RwSignal::new(None),
        advanced: RwSignal::new(storage::load_advanced()),
        lang: RwSignal::new(if texts_ready.get_untracked() { wanted } else { Lang::En }),
        update_ready: RwSignal::new(false),
        can_install: RwSignal::new(false),
        online: RwSignal::new(true),
        // A size below the default (the smallest of the slider) is not kept
        schematic_h: RwSignal::new(
            Some(glue::local_number(&storage::key(SCHEMATIC_H_KEY))).filter(|h| h.is_finite() && *h > glue::root_px("--schematic-h")),
        ),
        schematic_shown: RwSignal::new(glue::local_flag(&storage::key(SCHEMATIC_SHOWN_KEY), true)),
        console_shown: RwSignal::new(glue::local_flag(&storage::key(CONSOLE_SHOWN_KEY), false)),
        phone: glue::is_phone(),
        phone_tab: RwSignal::new(PhoneTab::Page),
        shown_tests: RwSignal::new(Default::default()),
        previews: RwSignal::new(Vec::new()),
        firmware: RwSignal::new(None),
        prebuilt: RwSignal::new(None),
        built: RwSignal::new(None),
        synced: RwSignal::new(storage::load_synced()),
        notice: RwSignal::new(None),
        helper: Helper::new(),
        console: Console::new(),
        sim: crate::sim::Simulator::new(),
    };
    provide_context(studio);
    crate::sim::init(studio);

    // The language of the texts: every text of the page follows it (the page is rebuilt below)
    i18n::set_lang(studio.lang.get_untracked());
    glue::set_language(studio.lang.get_untracked().code());
    Effect::new(move |_| {
        let lang = studio.lang.get();
        i18n::set_lang(lang);
        glue::set_language(lang.code());
    });
    Effect::new(move |_| storage::store_advanced(studio.advanced.get()));

    // The browser events the header shows: registered once (the header is rebuilt with the language)
    glue::on_service_worker_update(move || studio.update_ready.set(true));
    glue::on_install_available(move |available| studio.can_install.set(available));
    studio.online.set(glue::on_online_change(move |state| studio.online.set(state)));
    // Back online: a helper that could not be reached is tried again
    Effect::new(move |was_online: Option<bool>| {
        let now = studio.online.get();
        if now && was_online == Some(false) && matches!(studio.helper.link.get_untracked(), helper::Link::Unreachable(_)) {
            spawn_local(helper::connect(studio, true));
        }
        now
    });

    // The catalog: bundled with the app (and cached by the service worker for offline use). Fetched
    // along with the texts of the language, and applied after them (its notices are in that language)
    spawn_local(async move {
        let texts = async {
            if !texts_ready.get_untracked() {
                show_lang(studio, wanted).await;
                texts_ready.set(true);
            }
        };
        let ((), json) = futures::join!(texts, glue::fetch("catalog.json"));
        match json.and_then(|json| Catalog::from_json(&json).map_err(|e| e.to_string())) {
            Ok(catalog) => {
                // A saved configuration follows the profiles of this catalog (one renamed or removed);
                // one for a board it lacks is dropped
                studio.adapt_spec(&catalog);
                if studio.spec.with_untracked(|s| s.as_ref().is_some_and(|s| s.resolve(&catalog).is_err())) {
                    studio.spec.set(None);
                }
                studio.catalog.set(Some(Arc::new(catalog)));
                // A helper paired before: its checkout's catalog replaces the bundled one
                helper::connect(studio, true).await;
            }
            Err(error) => studio.catalog_error.set(Some(error)),
        }
    });

    // The measured footprints (optional: without them there are no estimates)
    spawn_local(async move {
        if let Ok(json) = glue::fetch("footprint.json").await
            && let Ok(footprint) = Footprint::from_json(&json)
        {
            studio.footprint.set(Some(Arc::new(footprint)));
        }
    });

    // The configuration being edited survives reloads
    Effect::new(move |_| studio.spec.with(|spec| storage::store_current(spec.as_ref())));
    // What the last build and the board have of it (see `Studio::modified`). A configuration seen
    // for the first time (one from before this was kept, one loaded) is taken as built and
    // flashed: only its changes from now on are marked. Renamed (saved under a name), it keeps
    // what it had
    Effect::new(move |previous: Option<Option<(String, String)>>| {
        let now = studio.spec.with(|s| s.as_ref().map(|s| (s.name.clone(), s.fingerprint())));
        if let Some((key, fingerprint)) = &now
            && !studio.synced.with_untracked(|m| m.contains_key(key))
        {
            studio.synced.update(|m| {
                let renamed = previous.flatten().filter(|(old, f)| old != key && f == fingerprint).and_then(|(old, _)| m.get(&old).cloned());
                let record = renamed.unwrap_or_else(|| storage::Synced { built: fingerprint.clone(), flashed: fingerprint.clone() });
                m.insert(key.clone(), record);
            });
        }
        now
    });
    Effect::new(move |_| studio.synced.with(storage::store_synced));
    Effect::new(move |_| glue::set_local_number(&storage::key(SCHEMATIC_H_KEY), studio.schematic_h.get().unwrap_or(f64::NAN)));
    Effect::new(move |_| glue::set_local_flag(&storage::key(SCHEMATIC_SHOWN_KEY), studio.schematic_shown.get()));
    Effect::new(move |_| glue::set_local_flag(&storage::key(CONSOLE_SHOWN_KEY), studio.console_shown.get()));

    // Toggling or editing something never moves it on screen (content added above it is compensated)
    glue::keep_interactions_in_place();

    // Routes: the hash drives the page; every route change scrolls to its target
    glue::on_hash_change(move |hash| studio.route.set(Route::parse(&hash)));
    let refresh_spy = StoredValue::new_local(glue::on_section_change(move |id| studio.section.set(id)));
    Effect::new(move |previous: Option<Step>| {
        let route = studio.route.get();
        studio.scroll_seq.track();
        let same_page = previous == Some(route.step);
        let targets = route.targets();
        glue::scroll_to(&targets, route.item.is_some(), same_page && !targets.is_empty());
        refresh_spy.with_value(|f| {
            let _ = f.call0(&wasm_bindgen::JsValue::NULL);
        });
        route.step
    });

    let step = Memo::new(move |_| studio.route.with(|r| r.step));
    let ready = Memo::new(move |_| studio.step_enabled(step.get()));
    // Whether a catalog is loaded: the page is not rebuilt (nor scrolled back to the top) when the
    // helper's catalog replaces the bundled one, since every page reads the catalog reactively
    let catalog_loaded = Memo::new(move |_| studio.catalog.with(|c| c.is_some()));

    // Phones: the page, the 3D schematic and the console on tabs, swiped between (see `PhoneTabs`)
    let phone_tab = studio.phone_tab;
    if studio.phone {
        glue::on_swipe(move |direction| phone_tab.update(|tab| *tab = tab.next(direction)));
        // A route (a part of the schematic, a link, the back button) shows the page it leads to
        Effect::new(move |seen: Option<()>| {
            studio.route.track();
            studio.scroll_seq.track();
            if seen.is_some() {
                phone_tab.set(PhoneTab::Page);
            }
        });
    }

    // A new language rebuilds the whole page (the state lives in the signals above)
    move || {
        if !texts_ready.get() {
            return ().into_any();
        }
        studio.lang.track();
        i18n::set_lang(studio.lang.get_untracked());
        let page = move || {
            if let Some(error) = studio.catalog_error.get() {
                return view! {
                    <section class="panel error-card">
                        <header class="panel-head">
                            <h2>{t!("The catalog could not be loaded")}</h2>
                        </header>
                        <div class="panel-body">
                            <p>{error}</p>
                            <p class="muted">
                                {t!("The catalog (catalog.json) describes the boards and parameters of printhor. \
                                 Generate it with studio-extract and rebuild the app.")}
                            </p>
                        </div>
                    </section>
                }
                    .into_any();
            }
            if !catalog_loaded.get() {
                return view! { <p class="muted loading">{t!("Loading the catalog\u{2026}")}</p> }.into_any();
            }
            let step = step.get();
            if !ready.get() {
                return view! { <Blocked step=step /> }.into_any();
            }
            match step {
                Step::Board => view! { <BoardPage /> }.into_any(),
                Step::Purpose => view! { <PurposePage /> }.into_any(),
                Step::Kinematics => view! { <KinematicsPage /> }.into_any(),
                Step::Features => view! { <FeaturesPage /> }.into_any(),
                Step::Parameters => view! { <ParamsPage /> }.into_any(),
                Step::Review => view! { <ReviewPage /> }.into_any(),
                Step::Flash => view! { <FlashPage /> }.into_any(),
                Step::Verify => view! { <VerifyPage /> }.into_any(),
                Step::Tests => view! { <TestsPage /> }.into_any(),
                Step::Simulator => view! { <crate::sim::SimulatorPage /> }.into_any(),
            }
        };
        if studio.phone {
            // The tabs side by side, the one shown in the window: they slide (following the finger
            // while swiped). The others are inert (no focus, no screen reader)
            let pane = move |tab: PhoneTab, content: AnyView| {
                view! {
                    <div
                        class=format!("pane pane-{}", tab.id())
                        id=format!("pane-{}", tab.id())
                        role="tabpanel"
                        aria-labelledby=format!("tab-{}", tab.id())
                        inert=move || phone_tab.get() != tab
                    >
                        {content}
                    </div>
                }
            };
            let page = view! {
                <Header />
                <main id="scroller">
                    <div class="page">{page}</div>
                </main>
            };
            return view! {
                <div class="app phone" data-tab=move || phone_tab.get().index().to_string() data-tabs=PhoneTab::ALL.len().to_string()>
                    <PhoneTabs />
                    <div class="pager">
                        <div class="pager-track">
                            {pane(PhoneTab::Page, page.into_any())}
                            {pane(PhoneTab::Schematic, view! { <div class="schematic-frame"><Schematic /></div> }.into_any())}
                            {pane(PhoneTab::Console, view! { <ConsolePanel /> }.into_any())}
                        </div>
                    </div>
                    <AppFooter />
                    <Notice />
                </div>
            }
            .into_any();
        }
        // The console beside the page, in the row of the page (the header and the footer span both)
        view! {
            <div
                class="app"
                class:console-open=move || studio.console_shown.get()
                style=move || studio.schematic_h.get().map(|h| format!("--schematic-h: {h:.0}px")).unwrap_or_default()
            >
                <Header />
                <main id="scroller">
                    <div class="page">{page}</div>
                </main>
                <Show when=move || studio.console_shown.get()>
                    <aside class="console-sidebar" id="console-sidebar" aria-label=t!("Board console")>
                        <ConsolePanel closable=true />
                    </aside>
                </Show>
                <AppFooter />
                <Notice />
            </div>
        }
        .into_any()
    }
}

/// Always visible: the summary of the configuration, and what the app is
#[component]
fn AppFooter() -> impl IntoView {
    view! {
        <footer class="app-footer">
            <Summary />
            <span class="footer-credits muted small">{version::line()}</span>
        </footer>
    }
}

/// The notice of [Studio::notify] (a click dismisses it)
#[component]
fn Notice() -> impl IntoView {
    let studio = use_studio();
    view! {
        <Show when=move || studio.notice.with(|n| n.is_some())>
            <div class="toast" role="status" on:click=move |_| studio.notice.set(None)>
                {move || studio.notice.get().unwrap_or_default()}
            </div>
        </Show>
    }
}

/// Phones: the tabs of the page and of the 3D schematic, also swiped between anywhere on the screen
/// (see `glue::on_swipe`). The bar under them follows the swipe
#[component]
fn PhoneTabs() -> impl IntoView {
    let studio = use_studio();
    let tab = move |tab: PhoneTab| {
        view! {
            <button
                type="button"
                role="tab"
                class="phone-tab"
                id=format!("tab-{}", tab.id())
                aria-controls=format!("pane-{}", tab.id())
                aria-selected=move || (studio.phone_tab.get() == tab).to_string()
                on:click=move |_| studio.phone_tab.set(tab)
            >
                <svg class="phone-tab-icon" viewBox="0 0 24 24" aria-hidden="true" inner_html=tab.icon()></svg>
                <span>{tab.label()}</span>
            </button>
        }
    };
    view! {
        <div class="phone-tabs" role="tablist" aria-label=t!("Views")>
            {PhoneTab::ALL.map(tab).collect_view()}
            <span class="phone-tab-indicator" aria-hidden="true"></span>
        </div>
    }
}

/// The tabs of a phone, in their order
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PhoneTab {
    /// The page of the route (the configuration, flashing, checks)
    Page,
    /// The 3D schematic (the header's on a computer)
    Schematic,
    /// The board console (the sidebar's on a computer)
    Console,
}

impl PhoneTab {
    pub const ALL: [PhoneTab; 3] = [PhoneTab::Page, PhoneTab::Schematic, PhoneTab::Console];

    pub fn index(self) -> usize {
        self as usize
    }

    /// The suffix of its ids (`tab-<id>`, `pane-<id>`) and of the class of its pane
    fn id(self) -> &'static str {
        match self {
            PhoneTab::Page => "config",
            PhoneTab::Schematic => "3d",
            PhoneTab::Console => "console",
        }
    }

    fn label(self) -> String {
        match self {
            PhoneTab::Page => t!("Configuration"),
            PhoneTab::Schematic => t!("3D view"),
            PhoneTab::Console => t!("Console"),
        }
    }

    /// Its icon (the inside of a 24×24 SVG): sliders, a cube, a terminal
    fn icon(self) -> &'static str {
        match self {
            PhoneTab::Page => {
                r#"<path d="M4 7h16M4 12h16M4 17h16"/><circle cx="9" cy="7" r="2.2"/><circle cx="16" cy="12" r="2.2"/><circle cx="7" cy="17" r="2.2"/>"#
            }
            PhoneTab::Schematic => r#"<path d="M12 2.5 20.5 7v10L12 21.5 3.5 17V7Z M3.5 7 12 11.5 20.5 7 M12 11.5v10"/>"#,
            PhoneTab::Console => r#"<path d="M3.5 5h17v14h-17Z M7 9.5l3 2.5-3 2.5 M12.5 15h4.5"/>"#,
        }
    }

    /// The tab a swipe leads to (`direction`: 1 the next, -1 the previous), this one past the ends
    fn next(self, direction: i32) -> PhoneTab {
        let at = (self.index() as i32 + direction.signum()).clamp(0, Self::ALL.len() as i32 - 1);
        Self::ALL[at as usize]
    }
}

/// A step whose earlier decisions are missing: says which one and links to it
#[component]
fn Blocked(step: Step) -> impl IntoView {
    let studio = use_studio();
    let (missing, target) = match step.needs() {
        Need::Board | Need::Nothing => (t!("a board"), Step::Board),
        Need::Purpose if studio.spec.with_untracked(|s| s.is_none()) => (t!("a board"), Step::Board),
        Need::Purpose => (t!("the purpose of the machine"), Step::Purpose),
    };
    view! {
        <div class="page-head">
            <h1>{step.label()}</h1>
        </div>
        <div class="panel blocked">
            <div class="panel-body">
                <p>{t!("{step} comes after choosing {missing}.", step = step.label(), missing = missing)}</p>
                <RouteLink route=Route::step(target) class="btn btn-primary">{t!("Go to {step}", step = target.label())}</RouteLink>
            </div>
        </div>
    }
}

/// Where the height of the schematic is kept
const SCHEMATIC_H_KEY: &str = "printhor-studio.schematic-h";
/// Where whether the schematic shows in the header is kept
const SCHEMATIC_SHOWN_KEY: &str = "printhor-studio.schematic-shown";
const CONSOLE_SHOWN_KEY: &str = "printhor-studio.console-shown";

/// The header: never scrolls away. `schematic`: with the 3D schematic (on phones it has a tab)
#[component]
fn Header() -> impl IntoView {
    let studio = use_studio();
    let (update_ready, can_install, online) = (studio.update_ready, studio.can_install, studio.online);
    let current = Memo::new(move |_| studio.route.with(|r| r.step));
    // The schematic and the console are beside the page on a computer (a phone has tabs for them)
    let computer = !studio.phone;
    // The schematic of the header, unless it was hidden
    let shown = move || computer && studio.schematic_shown.get();

    let step_link = move |step: Step| {
            let enabled = move || studio.step_enabled(step);
            let done = move || enabled() && step.index() < current.get().index() && studio.step_enabled(current.get());
            // The configuration changed since the last build, or since the firmware on the board
            let modified = move || matches!(step, Step::Review | Step::Flash) && enabled() && studio.modified(step);
            let title = move || match (modified(), step) {
                _ if !enabled() => format!("{}: {}", step.label(), studio.step_blocked(step).unwrap_or_default()),
                (true, Step::Review) => t!("{step}: the configuration changed since the last build", step = step.label()),
                (true, _) => t!("{step}: the board does not run this configuration yet", step = step.label()),
                (false, _) => step.label(),
            };
            view! {
                <a
                    class="step"
                    id=format!("step-{}", step.id())
                    // A step not reachable yet is a link without a destination (HTML: no `href`
                    // with `aria-disabled`)
                    href=move || enabled().then(|| Route::step(step).href())
                    class:current=move || current.get() == step
                    class:done=done
                    class:modified=modified
                    class:disabled=move || !enabled()
                    aria-disabled=move || (!enabled()).to_string()
                    aria-current=move || if current.get() == step { "step" } else { "false" }
                    title=title
                    on:click=move |ev| {
                        ev.prevent_default();
                        if enabled() {
                            studio.navigate(Route::step(step));
                        }
                    }
                >
                    <span class="step-number">{step.index() + 1}</span>
                    <span class="step-text">
                        <span class="step-label">{step.label()}</span>
                        {move || modified().then(|| view! { <span class="step-sub">{t!("modified")}</span> })}
                    </span>
                </a>
            }
    };
    // The configuration on the first line; flashing and verifying the machine after it
    let steps = Step::ALL[..Step::CONFIGURE].iter().map(|s| step_link(*s)).collect_view();
    // The simulator panel: with the browser simulator board, or while a module runs
    let finally = Step::ALL[Step::CONFIGURE..]
        .iter()
        .map(|s| match *s {
            Step::Simulator => view! { <Show when=move || studio.simulator_shown()>{step_link(Step::Simulator)}</Show> }.into_any(),
            s => step_link(s).into_any(),
        })
        .collect_view();

    view! {
        <header class="topbar" class:no-schematic=move || !shown()>
            <div class="topbar-main">
                // The brand, then the preferences (language, advanced view, install) at its right
                <div class="brand-row">
                    <RouteLink route=Route::step(Step::Board) class="brand">
                        <img src="icons/printhor-icon.svg" alt="" width="44" height="44" />
                        <span>
                            <span class="brand-name">
                                "Printhor Studio"
                                {storage::is_beta().then(|| view! { <span class="brand-channel">"beta"</span> })}
                            </span>
                            <span class="brand-source">{move || source_line(studio)}</span>
                        </span>
                    </RouteLink>
                    <div class="topbar-actions">
                        <LangPicker />
                        <AdvancedToggle />
                        <Show when=move || can_install.get()>
                            <button
                                class="btn btn-small"
                                on:click=move |_| {
                                    spawn_local(async move {
                                        if glue::install().await {
                                            can_install.set(false);
                                        }
                                    })
                                }
                            >
                                {t!("Install app")}
                            </button>
                        </Show>
                        {computer.then(|| view! { <SchematicToggle /> <ConsoleToggle /> })}
                        <Show when=move || !online.get()>
                            <span class="badge badge-warn" title=t!("Configuring and flashing still work offline")>
                                {t!("Offline")}
                            </span>
                        </Show>
                    </div>
                </div>
                <div class="start-over-row">
                    <StartOver />
                    <PrebuiltButton />
                    <ImportButton />
                    <crate::configs::ConfigsButton />
                </div>
                <nav class="stepper" aria-label=t!("Steps")>
                    <span class="stepper-preamble">{t!("First:")}</span>
                    {steps}
                </nav>
                <nav class="stepper stepper-finally" aria-label=t!("After building")>
                    <span class="stepper-preamble">{t!("Finally:")}</span>
                    {finally}
                </nav>
            </div>
            <Show when=shown>
                <div class="topbar-schematic">
                    <Schematic />
                </div>
            </Show>
            // Never in the middle of a serial session: the update reloads the page
            <Show when=move || update_ready.get() && !studio.console.is_open()>
                <div class="banner" role="status">
                    <span>{t!("A new version of Printhor Studio is ready.")}</span>
                    <button class="btn btn-primary btn-small" on:click=move |_| glue::apply_update()>
                        {t!("Reload to update")}
                    </button>
                </div>
            </Show>
        </header>
    }
}

/// Forgets every choice of the configuration (a second click confirms)
#[component]
fn StartOver() -> impl IntoView {
    let studio = use_studio();
    let asking = RwSignal::new(false);
    view! {
        <button
            class="btn btn-small start-over"
            id="start-over"
            class:btn-danger=move || asking.get()
            title=t!("Forget every choice of this configuration and start again from the board (saved configurations stay)")
            on:click=move |_| {
                if asking.get_untracked() {
                    asking.set(false);
                    studio.start_over();
                } else {
                    asking.set(true);
                }
            }
            on:blur=move |_| asking.set(false)
        >
            // A narrow header shows the short label, to keep the three buttons on one line
            {move || if asking.get() {
                view! {
                    <span class="label-long">{t!("Click again to start over")}</span>
                    <span class="label-short">{t!("Click again")}</span>
                }
                    .into_any()
            } else {
                t!("\u{21ba} Start over").into_any()
            }}
        </button>
    }
}

/// Shows the texts in `lang` (the page is rebuilt in it). The web app does not carry the translations:
/// the table of the language is fetched first (`Lang::table_file`, precached by the service worker
/// for offline use). Without it the texts stay in the language shown, and a notice says why. Whether
/// `lang` is shown
async fn show_lang(studio: Studio, lang: Lang) -> bool {
    if let Some(file) = lang.table_file().filter(|_| !i18n::has_table(lang))
        && let Err(error) = glue::fetch(file).await.and_then(|json| i18n::load_table(lang, &json))
    {
        studio.notify(t!("The texts in {lang} could not be loaded: {error}", lang = lang.name(), error = error));
        return false;
    }
    // A set rebuilds the page even with the same value
    if studio.lang.get_untracked() != lang {
        studio.lang.set(lang);
    }
    true
}

/// The language of the texts
#[component]
fn LangPicker() -> impl IntoView {
    let studio = use_studio();
    let options = Lang::ALL
        .into_iter()
        .map(|lang| view! { <option value=lang.code() selected=move || studio.lang.get() == lang>{lang.name()}</option> })
        .collect_view();
    view! {
        <label class="lang-label" for="lang-picker">{t!("Language")}</label>
        <select
            class="lang-picker"
            id="lang-picker"
            on:change=move |ev| {
                if let Some(lang) = Lang::from_code(&event_target_value(&ev)) {
                    storage::store_lang(lang);
                    spawn_local(async move {
                        // Not shown: the picker goes back to the language shown (the page is rebuilt)
                        if !show_lang(studio, lang).await {
                            studio.lang.notify();
                        }
                    });
                }
            }
        >
            {options}
        </select>
    }
}

/// The advanced view, for every page: the low-level options (features, parameters, loading a
/// firmware by hand)
#[component]
fn AdvancedToggle() -> impl IntoView {
    let studio = use_studio();
    view! {
        <label class="switch-label advanced-toggle" title=t!("Show the low-level options on every page")>
            <input
                type="checkbox"
                class="switch"
                id="advanced-toggle"
                prop:checked=move || studio.advanced.get()
                on:change=move |ev| studio.advanced.set(event_target_checked(&ev))
            />
            {t!("Advanced")}
        </label>
    }
}

/// Shows or hides the 3D schematic of the header
#[component]
fn SchematicToggle() -> impl IntoView {
    let studio = use_studio();
    let shown = studio.schematic_shown;
    view! {
        <button
            type="button"
            class="btn btn-small header-toggle schematic-toggle"
            class:active=move || shown.get()
            aria-pressed=move || shown.get().to_string()
            title=move || if shown.get() { t!("Hide the 3D schematic") } else { t!("Show the 3D schematic") }
            on:click=move |_| shown.update(|s| *s = !*s)
        >
            <svg class="header-toggle-icon" viewBox="0 0 24 24" aria-hidden="true">
                <path d="M12 2.5 20.5 7v10L12 21.5 3.5 17V7Z M3.5 7 12 11.5 20.5 7 M12 11.5v10" />
            </svg>
            "3D"
        </button>
    }
}

/// The choices so far, as links back to where each one is made
#[component]
fn Summary() -> impl IntoView {
    let studio = use_studio();
    let chip = move |text: String, route: Route, class: &'static str| {
        let title = text.clone();
        view! { <RouteLink route=route class=format!("chip {class}") title=title>{text}</RouteLink> }.into_any()
    };
    // `Flash 58 % · RAM 42 %` (the sizes in its tooltip), a warning color when it is tight
    let size_chip = move |e: &Estimate| {
        let warn = !footprint::issues(e).iter().all(|i| i.severity == Severity::Info);
        let about = if e.exact { "" } else { "\u{2248} " };
        let text = t!(
            "{about}Flash {flash} % \u{b7} RAM {ram} %",
            about = about,
            flash = format!("{:.0}", e.flash_ratio() * 100.0),
            ram = format!("{:.0}", e.ram_ratio() * 100.0)
        );
        view! {
            <RouteLink
                route=Route::section(Step::Review, "footprint")
                class=if warn { "chip chip-footprint chip-warn" } else { "chip chip-footprint" }
                title=t!(
                    "{about}{flash} of flash, {ram} of static RAM",
                    about = about,
                    flash = footprint::kb(e.flash as i64),
                    ram = footprint::kb(e.ram as i64)
                )
            >
                {text}
            </RouteLink>
        }
        .into_any()
    };
    move || {
        let catalog = studio.catalog.get()?;
        let spec = studio.spec.get();
        let Some(spec) = spec else {
            return Some(
                view! { <div class="summary"><span class="muted small">{t!("Start by picking your board.")}</span></div> }
                    .into_any(),
            );
        };
        let r = spec.resolve(&catalog).ok()?;
        let mut chips = Vec::new();
        chips.push(chip(r.board.label.clone(), Route::step(Step::Board), "chip-board"));
        match spec.effective_purpose(&catalog) {
            Some(purpose) => {
                chips.push(chip(purpose.label().to_string(), Route::step(Step::Purpose), "chip-purpose"));
                chips.push(chip(r.kinematics().label().to_string(), Route::step(Step::Kinematics), "chip-kin"));
                // The size right after the choices: it stays visible on a narrow header
                if let Some(e) = studio.estimate() {
                    chips.push(size_chip(&e));
                }
                // A build of the helper: running, or its firmware ready for this configuration
                match studio.helper.build.get() {
                    Some(b) if b.state == BuildState::Running => {
                        chips.push(chip(t!("Building\u{2026}"), Route::section(Step::Review, "build"), "chip-building"));
                    }
                    Some(b) if b.state == BuildState::Succeeded && b.fingerprint == spec.fingerprint() => {
                        chips.push(chip(t!("Firmware ready"), Route::step(Step::Flash), "chip-ready"));
                    }
                    _ if studio.prebuilt.get().is_some_and(|p| p.is_current(studio)) => {
                        chips.push(chip(t!("Firmware ready"), Route::step(Step::Flash), "chip-ready"));
                    }
                    _ => {}
                }
                let added = spec.extra_features.iter().filter(|f| !r.is_purpose_feature(f)).count();
                if added > 0 {
                    chips.push(chip(t!("+{n} feature(s)", n = added), Route::step(Step::Features), ""));
                }
                if !spec.overrides.is_empty() {
                    chips.push(chip(t!("{n} change(s)", n = spec.overrides.len()), Route::step(Step::Parameters), ""));
                }
                let mut issues = validate::validate(&catalog, &spec);
                issues.extend(studio.footprint_issues());
                let errors = issues.iter().filter(|i| i.severity == Severity::Error).count();
                let warnings = issues.iter().filter(|i| i.severity == Severity::Warning).count();
                if errors > 0 {
                    chips.push(chip(t!("{n} error(s)", n = errors), Route::section(Step::Review, "checks"), "chip-error"));
                } else if warnings > 0 {
                    chips.push(chip(t!("{n} warning(s)", n = warnings), Route::section(Step::Review, "checks"), "chip-warn"));
                }
            }
            None => chips.push(chip(t!("Choose the purpose \u{2192}"), Route::step(Step::Purpose), "chip-todo")),
        }
        // The chips scroll (and fade) on a narrow header; the button stays whole beside them
        Some(view! { <div class="summary">{chips}</div> }.into_any())
    }
}

fn source_line(studio: Studio) -> String {
    studio
        .catalog
        .with(|catalog| {
            catalog.as_ref().map(|c| {
                let rev = c.source.git_rev.as_deref().map(|r| format!(" \u{b7} {}", &r[..r.len().min(8)])).unwrap_or_default();
                let dirty = if c.source.dirty { t!(" (modified)") } else { String::new() };
                format!("printhor {}{}{}", c.source.version, rev, dirty)
            })
        })
        .unwrap_or_else(|| t!("Firmware configurator"))
}

/// A block of generated text with copy and download buttons
#[component]
pub fn CodeBlock(
    #[prop(into)] title: String,
    #[prop(into)] text: Signal<String>,
    #[prop(optional, into)] file_name: Option<String>,
) -> impl IntoView {
    let studio = use_studio();
    let copy = move |_| studio.copy_and_notify(text.get_untracked());
    let download = file_name.clone().map(|name| {
        view! {
            <button class="btn btn-small" on:click=move |_| glue::download_text(&name, &text.get_untracked())>
                {t!("Download")}
            </button>
        }
    });
    view! {
        <div class="code-block">
            <div class="code-head">
                <span>{title.clone()}</span>
                <span class="code-actions">
                    <button class="btn btn-small" on:click=copy>
                        {t!("Copy")}
                    </button>
                    {download}
                </span>
            </div>
            <pre tabindex="0" role="group" aria-label=title><code>{move || text.get()}</code></pre>
        </div>
    }
}
