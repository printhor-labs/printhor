//! Small pieces of the UI shared by the pages

use leptos::prelude::*;

use crate::app::Studio;

/// A message under an action: (ok, text)
pub type Note = RwSignal<Option<(bool, String)>>;

/// The message under an action, if any: a success or an error
pub fn note_view(note: Note) -> impl IntoView {
    move || {
        note.get().map(|(ok, text)| {
            view! { <p class=if ok { "ok small verify-note" } else { "field-error small verify-note" }>{text}</p> }
        })
    }
}

/// A button that starts something that runs a while: disabled while `blocked` says why (its
/// tooltip), labelled `busy_label` while it runs (`busy`)
#[component]
pub fn ActButton(
    #[prop(into)] class: String,
    id: &'static str,
    #[prop(into)] label: String,
    #[prop(into)] busy_label: String,
    #[prop(into)] busy: Signal<bool>,
    #[prop(into)] blocked: Signal<Option<String>>,
    #[prop(into)] on_click: Callback<()>,
) -> impl IntoView {
    view! {
        <button class=class id=id disabled=move || blocked.with(Option::is_some) title=move || blocked.get() on:click=move |_| on_click.run(())>
            {move || if busy.get() { busy_label.clone() } else { label.clone() }}
        </button>
    }
}

/// One answer among others (`btn-small`, `selected` while it is the one picked): `pick` takes it
pub fn choice_button(
    id: Option<String>,
    selected: impl Fn() -> bool + Send + Sync + 'static,
    pick: impl Fn() + 'static,
    label: String,
) -> impl IntoView {
    view! { <button class="btn btn-small" id=id class:selected=selected on:click=move |_| pick()>{label}</button> }
}

/// The answer `value` of a question (`answer`, `None` while not answered): a [choice_button]
pub fn answer_button<T: Copy + PartialEq + Send + Sync + 'static>(
    id: Option<String>,
    answer: RwSignal<Option<T>>,
    value: T,
    label: String,
) -> impl IntoView {
    choice_button(id, move || answer.get() == Some(value), move || answer.set(Some(value)), label)
}

/// A target temperature (°C), `min` to `max` (the limit of the heater), `fallback` when what is
/// typed is not a number; `name`: its form name, `label`: its accessible name
pub fn temperature_input(
    name: &'static str,
    label: String,
    min: &'static str,
    max: impl Fn() -> f64 + Send + Sync + 'static,
    value: RwSignal<f64>,
    fallback: f64,
) -> impl IntoView {
    view! {
        <input
            class="verify-number"
            type="number"
            name=name
            aria-label=label
            min=min
            max=move || max().to_string()
            prop:value=move || value.get().to_string()
            on:change=move |ev| value.set(event_target_value(&ev).parse().unwrap_or(fallback))
        />
        <span class="small">"\u{b0}C"</span>
    }
}

/// The button that shows or hides the explanation of a row (`open`)
pub fn info_button(open: RwSignal<bool>) -> impl IntoView {
    view! {
        <button class="info-btn" title=t!("Explain") aria-expanded=move || open.get().to_string() on:click=move |_| open.update(|o| *o = !*o)>
            "i"
        </button>
    }
}

/// Back to the default(s) (`↺`): `class` (`reset-btn`, and more), `title` its tooltip
pub fn reset_button(class: &'static str, title: String, reset: impl Fn() + 'static) -> impl IntoView {
    view! {
        <button class=class title=title on:click=move |_| reset()>
            "\u{21ba}"
        </button>
    }
}

/// The reset column of a row of a matrix: [reset_button] while the row is `changed`
pub fn matrix_reset(
    changed: impl Fn() -> bool + Send + Sync + 'static,
    title: String,
    reset: impl Fn() + Clone + Send + Sync + 'static,
) -> impl IntoView {
    view! {
        <div class="mx-reset">
            <Show when=changed>{reset_button("reset-btn", title.clone(), reset.clone())}</Show>
        </div>
    }
}

/// The parameter under the pointer or the focus (`studio.hot`, what the schematic shows): the
/// handlers of its row, entering and leaving
pub fn hot_handlers(studio: Studio, name: String) -> (impl Fn() + Clone + 'static, impl Fn() + Clone + 'static) {
    let enter = {
        let name = name.clone();
        move || studio.hot.set(Some(name.clone()))
    };
    let leave = move || {
        if studio.hot.with_untracked(|h| h.as_deref() == Some(name.as_str())) {
            studio.hot.set(None);
        }
    };
    (enter, leave)
}

/// A matrix of parameters, a column per axis (`n` of them): its header cells and its rows
pub fn matrix(n: usize, header: impl IntoView, rows: impl IntoView) -> impl IntoView {
    view! {
        <div class="matrix-wrap">
            <div class="matrix" style=format!("--mx-n: {n}")>
                <div class="mx-row mx-header">
                    <div class="mx-label"></div>
                    {header}
                    <div></div>
                </div>
                {rows}
            </div>
        </div>
    }
}

/// A cell of a matrix with nothing to set
pub fn empty_cell() -> impl IntoView {
    view! { <div class="mx-cell mx-empty">"\u{2014}"</div> }
}

/// What a text cell of a matrix holds: its input (`id`, its accessible name, its tooltip, its
/// placeholder), changed from its default or invalid
pub struct CellInput<V, T, C, I> {
    pub id: String,
    pub label: String,
    pub title: T,
    pub placeholder: Option<String>,
    pub value: V,
    pub changed: C,
    pub invalid: I,
}

/// A text cell of a matrix (`mx-cell col-<column>`): `set` takes what is typed; `after`, beside
/// the input
pub fn matrix_input<V, T, C, I>(column: String, cell: CellInput<V, T, C, I>, set: impl Fn(String) + 'static, after: impl IntoView) -> impl IntoView
where
    V: Fn() -> String + Send + Sync + 'static,
    T: Fn() -> String + Send + Sync + 'static,
    C: Fn() -> bool + Send + Sync + 'static,
    I: Fn() -> bool + Send + Sync + 'static,
{
    let CellInput { id, label, title, placeholder, value, changed, invalid } = cell;
    view! {
        <div class=format!("mx-cell col-{column}") class:changed=changed class:invalid=invalid>
            <input
                id=id
                type="text"
                inputmode="decimal"
                aria-label=label
                title=title
                placeholder=placeholder
                prop:value=value
                on:change=move |ev| set(event_target_value(&ev))
            />
            {after}
        </div>
    }
}

/// A dialog over the page (`<name>-dialog`), titled `title` (`<name>-title`, which labels it):
/// a click outside it (on its backdrop, `backdrop` its classes), Esc or its ✕ close it
/// (`on_close`), a field being edited taken first. The focus goes into it when it opens. `class`:
/// its classes; `body`: those of its body, `children`; `footer`: below the body
#[component]
pub fn Modal(
    name: &'static str,
    #[prop(into)] title: String,
    class: &'static str,
    #[prop(default = "modal-backdrop")] backdrop: &'static str,
    #[prop(default = "panel-body")] body: &'static str,
    #[prop(into)] on_close: Callback<()>,
    #[prop(optional)] footer: Option<AnyView>,
    children: Children,
) -> impl IntoView {
    let dialog = NodeRef::<leptos::html::Div>::new();
    Effect::new(move |_| {
        if let Some(dialog) = dialog.get() {
            let _ = dialog.focus();
        }
    });
    // A field being edited (a name, a description) loses the focus first: its change is taken
    let close = move || {
        if let Some(dialog) = dialog.get_untracked() {
            let _ = dialog.focus();
        }
        on_close.run(());
    };
    view! {
        <div class=backdrop on:click=move |_| close()>
            <div
                class=class
                id=format!("{name}-dialog")
                node_ref=dialog
                role="dialog"
                aria-modal="true"
                aria-labelledby=format!("{name}-title")
                tabindex="-1"
                on:click=|ev| ev.stop_propagation()
                on:keydown=move |ev| {
                    if ev.key() == "Escape" {
                        close();
                    }
                }
            >
                <div class="panel-head modal-head">
                    <h2 id=format!("{name}-title")>{title}</h2>
                    <button class="btn btn-small" aria-label=t!("Close") on:click=move |_| close()>"\u{2715}"</button>
                </div>
                <div class=body>{children()}</div>
                {footer}
            </div>
        </div>
    }
}

/// A button of the header that opens a dialog (`dialog`, given its open state): `id`, `class`,
/// its tooltip `title`, its label (`short` on a narrow header, to keep the buttons on one line).
/// The dialog goes in the body, not in the header: the stacking context of the header (and, on a
/// phone, the transform of the pager it is in) would put it under the footer bar. The focus comes
/// back to the button when it closes
#[component]
pub fn HeaderDialogButton<F, V>(
    id: &'static str,
    class: &'static str,
    #[prop(into)] title: String,
    #[prop(into)] long: String,
    #[prop(into)] short: String,
    dialog: F,
) -> impl IntoView
where
    F: Fn(RwSignal<bool>) -> V + Clone + Send + Sync + 'static,
    V: IntoView + 'static,
{
    let open = RwSignal::new(false);
    let opener = NodeRef::<leptos::html::Button>::new();
    Effect::new(move |was: Option<bool>| {
        let now = open.get();
        if was == Some(true)
            && !now
            && let Some(button) = opener.get_untracked()
        {
            let _ = button.focus();
        }
        now
    });
    let portal = move || {
        let dialog = dialog.clone();
        view! {
            <leptos::portal::Portal>
                {
                    let dialog = dialog.clone();
                    move || dialog(open)
                }
            </leptos::portal::Portal>
        }
    };
    view! {
        <button class=class id=id node_ref=opener aria-haspopup="dialog" title=title on:click=move |_| open.set(true)>
            <span class="label-long">{long}</span>
            <span class="label-short">{short}</span>
        </button>
        <Show when=move || open.get()>{portal.clone()}</Show>
    }
}
