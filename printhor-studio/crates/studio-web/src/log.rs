//! The logs of the studio (the board console, the firmware log and the serial port of the
//! simulator, the build of the local helper): a buffer of lines kept to a cap ([LogBuffer]), its
//! view, kept at its newest line ([LogView]), and the command line under a console
//! ([CommandLine]).

use leptos::prelude::*;

use crate::glue;

/// A line of a log: its key in the view (increasing: the oldest lines go at the cap), what it is
/// (how it is shown) and its text
#[derive(Clone, Debug, PartialEq)]
pub struct LogLine<K> {
    pub id: u64,
    pub kind: K,
    pub text: String,
}

/// The lines of a log, kept to a cap (signals: cheap to copy). Rolling, the oldest tenth goes at
/// the cap; else what comes past it is not shown ([LogBuffer::extend])
pub struct LogBuffer<K: Send + Sync + 'static> {
    pub lines: RwSignal<Vec<LogLine<K>>>,
    next_id: StoredValue<u64>,
    cap: usize,
    rolling: bool,
}

impl<K: Send + Sync + 'static> Clone for LogBuffer<K> {
    fn clone(&self) -> Self {
        *self
    }
}

impl<K: Send + Sync + 'static> Copy for LogBuffer<K> {}

impl<K: Clone + Send + Sync + 'static> LogBuffer<K> {
    /// A log that keeps its newest `cap` lines (about)
    pub fn rolling(cap: usize) -> Self {
        LogBuffer { lines: RwSignal::new(Vec::new()), next_id: StoredValue::new(0), cap, rolling: true }
    }

    /// A log that keeps its first `cap` lines (a build: how it went is at its end, its errors
    /// first)
    pub fn capped(cap: usize) -> Self {
        LogBuffer { rolling: false, ..Self::rolling(cap) }
    }

    fn next_id(&self) -> u64 {
        let id = self.next_id.get_value();
        self.next_id.set_value(id + 1);
        id
    }

    /// Adds a line (a rolling log drops its oldest tenth at the cap)
    pub fn push(&self, kind: K, text: impl Into<String>) {
        let line = LogLine { id: self.next_id(), kind, text: text.into() };
        let (cap, rolling) = (self.cap, self.rolling);
        self.lines.update(|lines| {
            if rolling && lines.len() >= cap {
                lines.drain(..cap / 10);
            }
            lines.push(line);
        });
    }

    /// Adds lines up to the cap: past it, the last one that fits says that the rest is not shown
    /// (`rest`)
    pub fn extend(&self, kind: K, mut texts: Vec<String>, rest: impl FnOnce() -> String) {
        let room = self.cap.saturating_sub(self.lines.with_untracked(Vec::len));
        if texts.len() > room && room > 0 {
            texts.truncate(room - 1);
            texts.push(rest());
        } else {
            texts.truncate(room);
        }
        let lines: Vec<LogLine<K>> = texts.into_iter().map(|text| LogLine { id: self.next_id(), kind: kind.clone(), text }).collect();
        self.lines.update(|l| l.extend(lines));
    }

    pub fn clear(&self) {
        self.lines.set(Vec::new());
    }
}

/// A log (`id`, its classes `class`), kept at its newest line while lines come. With a `label`
/// (its accessible name) it is focusable, to scroll it with the keys. `show`: the class and the
/// text of each line
#[component]
pub fn LogView<K: Clone + Send + Sync + 'static>(
    id: &'static str,
    class: &'static str,
    #[prop(optional)] label: Option<String>,
    log: LogBuffer<K>,
    show: fn(&LogLine<K>) -> (&'static str, String),
) -> impl IntoView {
    let node = NodeRef::<leptos::html::Div>::new();
    Effect::new(move |_| {
        if let Some(element) = node.get() {
            glue::follow_tail(&element);
        }
    });
    let lines = log.lines;
    view! {
        <div class=class id=id node_ref=node role="log" tabindex=label.is_some().then_some("0") aria-label=label>
            <For
                each=move || lines.with(|l| l.iter().map(|line| line.id).collect::<Vec<_>>())
                key=|id| *id
                children=move |id| {
                    let (class, text) =
                        lines.with_untracked(|l| l.binary_search_by_key(&id, |line| line.id).ok().map(|n| show(&l[n])).unwrap_or_default());
                    view! { <div class=class>{text}</div> }
                }
            />
        </div>
    }
}

/// The command line under a console: what is typed (`input`, its id `id`, its `name`, its
/// placeholder and its accessible name `label`), sent with its button (`button`: its id) or the
/// Enter key (`on_send`); both disabled while `blocked` says why. `on_key`: the other keys (the
/// history)
#[component]
pub fn CommandLine(
    id: &'static str,
    #[prop(optional)] name: Option<&'static str>,
    #[prop(into)] placeholder: String,
    #[prop(into)] label: String,
    button: &'static str,
    input: RwSignal<String>,
    #[prop(into)] blocked: Signal<Option<String>>,
    #[prop(into)] on_send: Callback<()>,
    #[prop(optional)] on_key: Option<Callback<leptos::ev::KeyboardEvent>>,
) -> impl IntoView {
    view! {
        <form
            class="inline-form console-input"
            on:submit=move |ev| {
                ev.prevent_default();
                on_send.run(());
            }
        >
            <input
                type="text"
                id=id
                name=name
                placeholder=placeholder
                aria-label=label
                spellcheck="false"
                autocomplete="off"
                disabled=move || blocked.with(Option::is_some)
                title=move || blocked.get()
                prop:value=move || input.get()
                on:input=move |ev| input.set(event_target_value(&ev))
                on:keydown=move |ev| {
                    if let Some(on_key) = on_key {
                        on_key.run(ev);
                    }
                }
            />
            <button class="btn" type="submit" id=button disabled=move || blocked.with(Option::is_some) title=move || blocked.get()>
                {t!("Send")}
            </button>
        </form>
    }
}
