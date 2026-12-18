//! The pieces the calculators under the parameters share (the extrusion per step, the run current):
//! their head and help, their inputs, their segmented pickers, their errors and notes, and the
//! button that applies what they propose.

use leptos::prelude::*;

use crate::ui::{info_button, reset_button};

/// The head of a calculator: its name (`id`, which labels the calculator), its badge, the button of
/// its help (`open`), what it computes (`summary`), and back to the defaults while `changed`
#[component]
pub fn CalcHead(
    id: &'static str,
    name: String,
    badge: &'static str,
    summary: String,
    open: RwSignal<bool>,
    #[prop(into)] changed: Signal<bool>,
    #[prop(into)] reset: Callback<()>,
) -> impl IntoView {
    view! {
        <div class="xcalc-head">
            <span class="p-title">
                <span class="p-name" id=id>{name}</span>
                <span class="badge">{badge}</span>
                <span class="badge">{t!("calculator")}</span>
                {info_button(open)}
            </span>
            <span class="muted small">{summary}</span>
            <Show when=move || changed.get()>{reset_button("reset-btn xcalc-reset", t!("Back to the defaults"), move || reset.run(()))}</Show>
        </div>
    }
}

/// The help of a calculator, while it is open: a paragraph each
pub fn calc_help(open: RwSignal<bool>, paragraphs: Vec<String>) -> impl IntoView {
    move || {
        open.get().then(|| {
            view! { <div class="p-help">{paragraphs.iter().map(|p| view! { <p>{p.clone()}</p> }).collect_view()}</div> }
        })
    }
}

/// A figure typed in a calculator (`id`: its id and name): `label`, its tooltip `title`; `value`
/// shown (`placeholder`, its default), `changed` from it, `invalid`; `set` takes what is typed
pub struct CalcInput<V, P, C, I> {
    pub id: &'static str,
    pub label: String,
    pub title: String,
    pub value: V,
    pub placeholder: P,
    pub changed: C,
    pub invalid: I,
}

/// A [CalcInput]: its label above it
pub fn calc_input<V, P, C, I>(input: CalcInput<V, P, C, I>, set: impl Fn(String) + 'static) -> impl IntoView
where
    V: Fn() -> String + Send + Sync + 'static,
    P: Fn() -> String + Send + Sync + 'static,
    C: Fn() -> bool + Send + Sync + 'static,
    I: Fn() -> bool + Send + Sync + 'static,
{
    let CalcInput { id, label, title, value, placeholder, changed, invalid } = input;
    view! {
        <label class="xcalc-field" class:changed=changed title=title>
            <span>{label}</span>
            <input
                id=id
                name=id
                type="text"
                inputmode="decimal"
                class:invalid=invalid
                placeholder=placeholder
                prop:value=value
                on:change=move |ev| set(event_target_value(&ev))
            />
        </label>
    }
}

/// A segmented picker of a calculator, `label` above it (`label_id`), its buttons
/// ([segment_button]) in a group it names
pub fn segmented(label_id: &'static str, label: String, buttons: impl IntoView) -> impl IntoView {
    view! {
        <div class="xcalc-field">
            <span id=label_id>{label}</span>
            <div class="segmented xcalc-axes" role="group" aria-labelledby=label_id>
                {buttons}
            </div>
        </div>
    }
}

/// A button of a [segmented] picker: pressed while `active`
pub fn segment_button(active: bool, title: String, label: String, pick: impl Fn() + 'static) -> impl IntoView {
    view! {
        <button class:active=active aria-pressed=active.to_string() title=title on:click=move |_| pick()>
            {label}
        </button>
    }
}

/// Applies what a calculator proposes: when it is set already (`current`: the tooltip saying so,
/// and its label, ticked), disabled; else `apply` with its tooltip `title`
pub fn apply_button(current: Option<(String, String)>, title: String, label: String, apply: impl Fn() + 'static) -> AnyView {
    match current {
        Some((why, label)) => view! {
            <button class="btn btn-small" disabled=true title=why>
                {format!("{label} \u{2713}")}
            </button>
        }
        .into_any(),
        None => view! {
            <button class="btn btn-small btn-primary" title=title on:click=move |_| apply()>
                {label}
            </button>
        }
        .into_any(),
    }
}

/// What is wrong with the figures of a calculator
pub fn calc_error(error: String) -> impl IntoView {
    view! { <p class="xcalc-error" role="status">{error}</p> }
}

/// A note beside a result of a calculator: `warn`, a warning
pub fn calc_note(text: String, warn: bool) -> impl IntoView {
    view! { <span class="xcalc-note" class:xcalc-warn=warn>{text}</span> }
}
