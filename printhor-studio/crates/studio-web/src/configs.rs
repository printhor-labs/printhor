//! The configurations saved in this browser (`localStorage`, also offline), in a dialog opened from
//! the header. The one being edited is picked in the list (over changes not saved, a second click).
//! In the list, its name and its description are fields, taken as they are left (the saved one
//! renamed), and its changes are saved or discarded; it is duplicated, exported or deleted. One not
//! saved yet goes above the list, with the name to save it under. Each one tells its board and its
//! purpose

use leptos::portal::Portal;
use leptos::prelude::*;
use leptos::task::spawn_local;
use studio_core::catalog::Catalog;
use studio_core::spec::BuildSpec;
use wasm_bindgen::JsCast;

use crate::app::use_studio;
use crate::glue;

/// What waits for a second click (a click elsewhere forgets it)
#[derive(Clone, PartialEq)]
enum Ask {
    /// The one being edited, not saved yet, saved over a saved one (the name typed)
    SaveOver(String),
    /// Another one picked over changes not saved (its name)
    Switch(String),
    /// The changes of the one being edited dropped
    Discard,
    Delete(String),
}

/// The board and the purpose of a configuration
fn detail(catalog: Option<&Catalog>, spec: &BuildSpec) -> String {
    let board = catalog.and_then(|c| c.board(&spec.board)).map_or_else(|| spec.board.clone(), |b| b.label.clone());
    match catalog.and_then(|c| spec.effective_purpose(c)) {
        Some(purpose) => format!("{board} \u{b7} {}", purpose.label()),
        None => board,
    }
}

/// Downloads a configuration as a file (`<name>.printhor.json`), every value in it
fn export(catalog: Option<&Catalog>, spec: &BuildSpec) {
    let json = match catalog {
        Some(catalog) => spec.to_json_with_all_values(catalog),
        None => spec.to_json(),
    };
    let name = if spec.name.is_empty() { &spec.board } else { &spec.name };
    glue::download_text(&format!("{}.printhor.json", name.replace(' ', "-")), &json)
}

/// Focuses a text field once the page shows it (it may be rebuilt), its text selected or not
fn focus_field(id: String, select: bool) {
    request_animation_frame(move || {
        if let Some(input) = document().get_element_by_id(&id).and_then(|e| e.dyn_into::<web_sys::HtmlInputElement>().ok()) {
            let _ = input.focus();
            if select {
                input.select();
            }
        }
    });
}

/// The header button: the configurations, in a dialog
#[component]
pub fn ConfigsButton() -> impl IntoView {
    let open = RwSignal::new(false);
    let opener = NodeRef::<leptos::html::Button>::new();
    view! {
        <button
            class="btn btn-small configs-open"
            id="configs-open"
            node_ref=opener
            aria-haspopup="dialog"
            title=t!(
                "Your configurations, saved in this browser: pick the one to edit, rename it, save or discard its changes, duplicate, export or delete it"
            )
            on:click=move |_| open.set(true)
        >
            // A narrow header shows the short label, to keep the buttons on one line
            <span class="label-long">{t!("\u{2630} Configurations")}</span>
            <span class="label-short">{t!("\u{2630} Saved")}</span>
        </button>
        // In the body, not in the header (see the import dialog)
        <Show when=move || open.get()>
            <Portal>
                <ConfigsDialog open=open opener=opener />
            </Portal>
        </Show>
    }
}

#[component]
fn ConfigsDialog(open: RwSignal<bool>, opener: NodeRef<leptos::html::Button>) -> impl IntoView {
    let dialog = NodeRef::<leptos::html::Div>::new();
    // The focus goes into the dialog, and back to its button when it closes
    Effect::new(move |_| {
        if let Some(dialog) = dialog.get() {
            let _ = dialog.focus();
        }
    });
    let close = move || {
        // A field being edited (the name, the description) is taken first: it loses the focus
        if let Some(dialog) = dialog.get_untracked() {
            let _ = dialog.focus();
        }
        open.set(false);
        if let Some(button) = opener.get_untracked() {
            let _ = button.focus();
        }
    };
    view! {
        <div class="modal-backdrop" on:click=move |_| close()>
            <div
                class="modal panel configs-modal"
                id="configs-dialog"
                node_ref=dialog
                role="dialog"
                aria-modal="true"
                aria-labelledby="configs-title"
                tabindex="-1"
                on:click=|ev| ev.stop_propagation()
                on:keydown=move |ev| {
                    if ev.key() == "Escape" {
                        close();
                    }
                }
            >
                <div class="panel-head modal-head">
                    <h2 id="configs-title">{t!("Configurations")}</h2>
                    <button class="btn btn-small" aria-label=t!("Close") on:click=move |_| close()>"\u{2715}"</button>
                </div>
                <div class="panel-body configs-body">
                    <Configs prefix="configs-dialog" />
                </div>
            </div>
        </div>
    }
}

/// The one being edited when it is not saved yet (its name and its description to save it under),
/// and the saved ones, the one being edited among them (its name and its description as fields).
/// `prefix`: of the ids of its fields
#[component]
pub fn Configs(prefix: &'static str) -> impl IntoView {
    let studio = use_studio();
    // The name and the description in the fields of the one being edited: they follow it
    let name = RwSignal::new(String::new());
    let description = RwSignal::new(String::new());
    // Why the name typed is not taken (empty, the name of another one)
    let name_error = RwSignal::new(None::<String>);
    let asking = RwSignal::new(None::<Ask>);
    // Each field follows its own value: a description taken does not reset a name being typed (one
    // not saved yet: the name is only taken by Save)
    let spec_name = Memo::new(move |_| studio.spec.with(|s| s.as_ref().map(|s| s.name.clone()).unwrap_or_default()));
    let spec_description = Memo::new(move |_| studio.spec.with(|s| s.as_ref().map(|s| s.description.clone()).unwrap_or_default()));
    Effect::new(move |_| {
        name.set(spec_name.get());
        name_error.set(None);
    });
    Effect::new(move |_| description.set(spec_description.get()));
    let name_id = move || format!("{prefix}-name");
    let description_id = move || format!("{prefix}-description");

    let typed = move || name.with(|n| n.trim().to_string());
    let has_spec = move || studio.spec.with(|s| s.is_some());
    let editing = move || studio.spec.with(|s| s.as_ref().map(|s| s.name.clone()));
    // The one being edited is a saved one (its row in the list)
    let listed = move || editing().is_some_and(|n| studio.saved.with(|s| s.contains_key(&n)));
    // Its changes are not saved (one not saved yet: all of it)
    let dirty = move || has_spec() && !studio.current_saved();
    let current_detail = move || {
        let catalog = studio.catalog.get();
        studio.spec.with(|s| s.as_ref().map(|s| detail(catalog.as_deref(), s)).unwrap_or_default())
    };
    let forget = move |_| asking.set(None);
    // An action that takes away the control it was made with (another one picked, the changes saved
    // or discarded, one deleted): the focus stays in the list, not on the page (Escape still closes
    // the dialog, the keyboard goes on from there)
    let root = NodeRef::<leptos::html::Div>::new();
    let keep_focus = move || {
        request_animation_frame(move || {
            let lost = document().active_element().is_none_or(|e| e.tag_name() == "BODY");
            if let (true, Some(root)) = (lost, root.get_untracked()) {
                let _ = root.focus();
            }
        })
    };

    // A saved one: its name, taken as it is left (another one's, or none, is not)
    let rename = move || {
        let Some(old) = studio.spec.with_untracked(|s| s.as_ref().map(|s| s.name.clone())) else { return };
        let new = name.with_untracked(|n| n.trim().to_string());
        if new == old {
            name.set(old);
            name_error.set(None);
        } else if new.is_empty() {
            name_error.set(Some(t!("Give it a name: it keeps \u{201c}{name}\u{201d} until then.", name = old)));
        } else if studio.saved.with_untracked(|s| s.contains_key(&new)) {
            name_error.set(Some(t!("Another saved configuration is called \u{201c}{name}\u{201d}: pick another name.", name = new)));
        } else {
            studio.rename_current(&new);
        }
    };
    // Its description, taken as it is left (one not saved yet: saved with it)
    let describe = move || studio.describe_current(&description.with_untracked(|d| d.trim().to_string()));

    // Not saved yet: saved under the name typed (another one's: a second click, over it)
    let over_other = move || {
        let n = typed();
        !n.is_empty() && studio.saved.with(|s| s.contains_key(&n))
    };
    let save_blocked = move || typed().is_empty().then(|| t!("Give the configuration a name first."));
    let save_new = move || {
        if save_blocked().is_some() {
            return;
        }
        let n = typed();
        if over_other() && asking.get_untracked() != Some(Ask::SaveOver(n.clone())) {
            asking.set(Some(Ask::SaveOver(n)));
            return;
        }
        asking.set(None);
        studio.save_as(&n, &description.with_untracked(|d| d.trim().to_string()));
        keep_focus();
    };
    let save_label = move || {
        let n = typed();
        if asking.get() == Some(Ask::SaveOver(n.clone())) {
            t!("Click again to overwrite \u{201c}{name}\u{201d}", name = n)
        } else if over_other() {
            t!("Overwrite \u{201c}{name}\u{201d}", name = n)
        } else {
            t!("Save")
        }
    };
    let save_title = move || match save_blocked() {
        Some(why) => Some(why),
        None if over_other() => Some(t!(
            "A saved configuration has this name: overwrite it with the one being edited, or change the name to save a new one."
        )),
        None => None,
    };

    // The fields of the one being edited: `saved`, a saved one (its name and its description taken
    // as they are left), or not yet (saved under the name typed)
    let fields = move |saved: bool| {
        view! {
            <div class="saved-text saved-fields">
                <div class="saved-name-line">
                    <input
                        type="text"
                        class="saved-name-input"
                        id=name_id()
                        name=name_id()
                        aria-label=t!("Name")
                        placeholder=if saved { t!("Name") } else { t!("A name, to save it") }
                        autocomplete="off"
                        maxlength="80"
                        aria-invalid=move || name_error.with(Option::is_some).then_some("true")
                        prop:value=move || name.get()
                        on:input=move |ev| {
                            name.set(event_target_value(&ev));
                            name_error.set(None);
                            asking.set(None);
                        }
                        on:change=move |_| {
                            if saved {
                                rename();
                            }
                        }
                        on:keydown=move |ev| {
                            if ev.key() == "Enter" {
                                if saved {
                                    // Renamed, its row is rebuilt: the focus goes back to the field
                                    rename();
                                    focus_field(name_id(), false);
                                } else {
                                    save_new();
                                }
                            }
                        }
                    />
                    {if saved {
                        view! {
                            <Show when=dirty>
                                <span class="badge badge-warn">{t!("unsaved changes")}</span>
                            </Show>
                        }
                            .into_any()
                    } else {
                        view! { <span class="badge badge-warn">{t!("not saved")}</span> }.into_any()
                    }}
                </div>
                {move || name_error.get().map(|why| view! { <p class="field-error small" role="alert">{why}</p> })}
                <textarea
                    id=description_id()
                    name=description_id()
                    aria-label=t!("Description")
                    rows="2"
                    maxlength="400"
                    placeholder=t!("What it is for, what changes from the others (optional)")
                    prop:value=move || description.get()
                    on:input=move |ev| description.set(event_target_value(&ev))
                    on:change=move |_| describe()
                ></textarea>
                <p class="muted small">{current_detail}</p>
            </div>
        }
    };

    let import = move |ev: leptos::ev::Event| {
        let Some(input) = ev.target().and_then(|t| t.dyn_into::<web_sys::HtmlInputElement>().ok()) else { return };
        spawn_local(async move {
            match glue::read_file(&input).await {
                Ok(Some((file, bytes))) => match BuildSpec::from_json(&String::from_utf8_lossy(&bytes)) {
                    Ok(mut spec) => {
                        // The file keeps every value: only the changes remain overrides
                        if let Some(catalog) = studio.catalog.get_untracked() {
                            spec.drop_default_overrides(&catalog);
                        }
                        studio.spec.set(Some(spec));
                        studio.notify(t!("Imported {file}", file = file));
                    }
                    Err(error) => studio.notify(t!("{file} is not a configuration: {error}", file = file, error = error)),
                },
                Ok(None) => {}
                Err(error) => studio.notify(t!("Import failed: {error}", error = error)),
            }
            input.set_value("");
        });
    };

    // The one being edited, as it is (its changes too)
    let export_current = move || {
        let catalog = studio.catalog.get_untracked();
        studio.spec.with_untracked(|s| {
            if let Some(spec) = s {
                export(catalog.as_deref(), spec);
            }
        });
    };

    let rows = move || {
        let catalog = studio.catalog.get();
        studio
            .saved
            .get()
            .into_iter()
            .map(|(n, spec)| {
                let detail = detail(catalog.as_deref(), &spec);
                let n = StoredValue::new(n);
                let n = move || n.get_value();
                let active = move || editing() == Some(n());
                // Another one, picked: over changes not saved, a second click
                let pick = move |_| {
                    if dirty() && asking.get_untracked() != Some(Ask::Switch(n())) {
                        asking.set(Some(Ask::Switch(n())));
                        return;
                    }
                    asking.set(None);
                    studio.load_saved(&n());
                    keep_focus();
                };
                let switch_warning = move || {
                    if listed() {
                        t!(
                            "Click again to switch: the changes of \u{201c}{name}\u{201d} are not saved, they are lost.",
                            name = editing().unwrap_or_default()
                        )
                    } else {
                        t!("Click again to switch: the configuration being edited is not saved, it is lost.")
                    }
                };
                let save_changes = move |_| {
                    if let Some((n, d)) = studio.spec.with_untracked(|s| s.as_ref().map(|s| (s.name.clone(), s.description.clone()))) {
                        studio.save_as(&n, &d);
                        keep_focus();
                    }
                };
                let discard = move |_| {
                    if asking.get_untracked() != Some(Ask::Discard) {
                        asking.set(Some(Ask::Discard));
                        return;
                    }
                    asking.set(None);
                    studio.discard_changes();
                    keep_focus();
                };
                let duplicate = move |_| {
                    asking.set(None);
                    // The copy, being edited: its name to change, selected
                    if studio.duplicate_current().is_some() {
                        focus_field(name_id(), true);
                    }
                };
                let delete = move |_| {
                    if asking.get_untracked() != Some(Ask::Delete(n())) {
                        asking.set(Some(Ask::Delete(n())));
                        return;
                    }
                    asking.set(None);
                    studio.delete_saved(&n());
                    keep_focus();
                };
                let about = StoredValue::new(spec.description.clone());
                let detail = StoredValue::new(detail);
                // The one being edited as it is (its changes too), another one as it is saved
                let export_row = move |_| {
                    if active() {
                        export_current();
                    } else {
                        export(studio.catalog.get_untracked().as_deref(), &spec);
                    }
                };
                view! {
                    <li class="saved-row" class:saved-active=active aria-current=move || active().then_some("true")>
                        {move || {
                            if active() {
                                fields(true).into_any()
                            } else {
                                view! {
                                    <button type="button" class="saved-text saved-pick" on:click=pick on:blur=forget>
                                        <span class="saved-name">{n()}</span>
                                        {(!about.get_value().is_empty())
                                            .then(|| view! { <span class="saved-description">{about.get_value()}</span> })}
                                        <span class="muted small">{detail.get_value()}</span>
                                        <Show when=move || asking.get() == Some(Ask::Switch(n()))>
                                            <span class="saved-warn small">{switch_warning}</span>
                                        </Show>
                                    </button>
                                }
                                    .into_any()
                            }
                        }}
                        <span class="row-actions">
                            <Show when=move || active() && dirty()>
                                <button class="btn btn-small btn-primary" title=t!("Save its changes in this browser") on:click=save_changes>
                                    {t!("Save")}
                                </button>
                                <button
                                    class="btn btn-small"
                                    class:btn-danger=move || asking.get() == Some(Ask::Discard)
                                    title=t!("Drop its changes: back to how it is saved")
                                    on:click=discard
                                    on:blur=forget
                                >
                                    {move || if asking.get() == Some(Ask::Discard) { t!("Click again to discard") } else { t!("Discard") }}
                                </button>
                            </Show>
                            <Show when=active>
                                <button
                                    class="btn btn-small"
                                    title=t!("Save a copy under a new name, its changes included, and edit the copy (this one stays as saved)")
                                    on:click=duplicate
                                >
                                    {t!("Duplicate")}
                                </button>
                            </Show>
                            <button class="btn btn-small" title=t!("Download it as a file (.printhor.json), to share it or back it up") on:click=export_row>
                                {t!("Export")}
                            </button>
                            <button
                                class="btn btn-small"
                                class:btn-danger=move || asking.get() == Some(Ask::Delete(n()))
                                title=move || {
                                    if active() {
                                        t!("Delete it from this browser: it stays open here, not saved")
                                    } else {
                                        t!("Delete it from this browser (the one being edited stays)")
                                    }
                                }
                                on:click=delete
                                on:blur=forget
                            >
                                {move || if asking.get() == Some(Ask::Delete(n())) { t!("Click again to delete") } else { t!("Delete") }}
                            </button>
                        </span>
                    </li>
                }
            })
            .collect_view()
    };

    let import_id = format!("{prefix}-import");
    view! {
        <div class="configs" node_ref=root tabindex="-1">
            <Show when=move || !has_spec()>
                <p class="muted small">{t!("Nothing to save yet: pick a board first.")}</p>
            </Show>
            <Show when=move || has_spec() && !listed()>
                <div class="configs-current">
                    <h3>{t!("The one being edited")}</h3>
                    <ul class="saved">
                        <li class="saved-row saved-active" aria-current="true">
                            {fields(false)}
                            <span class="row-actions">
                                <button
                                    class="btn btn-small"
                                    class:btn-primary=move || !matches!(asking.get(), Some(Ask::SaveOver(_)))
                                    class:btn-danger=move || matches!(asking.get(), Some(Ask::SaveOver(_)))
                                    prop:disabled=move || save_blocked().is_some()
                                    title=save_title
                                    on:click=move |_| save_new()
                                    on:blur=move |_| {
                                        if matches!(asking.get_untracked(), Some(Ask::SaveOver(_))) {
                                            asking.set(None);
                                        }
                                    }
                                >
                                    {save_label}
                                </button>
                                <button
                                    class="btn btn-small"
                                    title=t!("Download it as a file (.printhor.json), to share it or back it up")
                                    on:click=move |_| export_current()
                                >
                                    {t!("Export")}
                                </button>
                            </span>
                        </li>
                    </ul>
                </div>
            </Show>
            <div class="configs-saved">
                <h3>
                    {move || t!("Saved in this browser ({count})", count = studio.saved.with(|s| s.len()))}
                </h3>
                <Show
                    when=move || studio.saved.with(|s| !s.is_empty())
                    fallback=|| view! { <p class="muted small">{t!("No saved configurations yet.")}</p> }
                >
                    <ul class="saved">{rows}</ul>
                </Show>
            </div>
            <div class="row-actions configs-actions">
                // The input is out of sight, not out of the keyboard (see `.import-pick`)
                <label class="btn import-pick configs-import">
                    <input type="file" id=import_id.clone() name=import_id accept=".json,application/json" on:change=import />
                    {t!("Import a file\u{2026}")}
                </label>
            </div>
        </div>
    }
}
