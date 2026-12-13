//! Step 1: pick the board; the saved configurations of the workspace.

use leptos::prelude::*;
use studio_core::BuildSpec;
use studio_core::flash::method_label;

use crate::app::use_studio;
use crate::pages::{ChoiceCard, NextButton, PageHead};
use crate::route::Step;

#[component]
pub fn BoardPage() -> impl IntoView {
    let studio = use_studio();
    let select = move |board: String| {
        let mut new = false;
        studio.spec.update(|spec| match spec {
            // Same board: keep everything
            Some(spec) if spec.board == board => {}
            _ => {
                let profile = studio
                    .catalog
                    .get_untracked()
                    .and_then(|c| c.board(&board).and_then(|b| b.profiles.first().map(|p| p.id.clone())))
                    .unwrap_or_default();
                *spec = Some(BuildSpec::new(&board, &profile));
                new = true;
            }
        });
        // A new configuration: neither built nor on the board
        if new {
            studio.forget_synced();
        }
    };
    let boards = move || {
        let catalog = studio.catalog.get()?;
        Some(
            catalog
                .boards
                .iter()
                // A board in draft only in the advanced view (or when it is the one chosen)
                .filter(|board| {
                    studio.advanced.get()
                        || board.status != studio_core::catalog::Maturity::Draft
                        || studio.spec.with(|s| s.as_ref().is_some_and(|s| s.board == board.id))
                })
                .map(|board| {
                    let board_id = board.id.clone();
                    let is_board = {
                        let id = board.id.clone();
                        move || studio.spec.with(|s| s.as_ref().is_some_and(|s| s.board == id))
                    };
                    let memory = board.memory;
                    let flash = board.flash.iter().map(method_label).collect::<Vec<_>>().join(" \u{b7} ");
                    let profiles = board.profiles.iter().map(|p| studio_core::i18n::tr(&p.label)).collect::<Vec<_>>().join(" \u{b7} ");
                    let status_class = format!("badge status-{:?}", board.status).to_lowercase();
                    let (label, status) = (board.label.clone(), board.status.label());
                    let identity = format!("{} \u{b7} {} \u{b7} {}", board.vendor, board.mcu, board.core);
                    view! {
                        <ChoiceCard
                            id=format!("board-{}", board.id)
                            class="card board"
                            selected=Signal::derive(is_board.clone())
                            on_pick=move || select(board_id.clone())
                        >
                            <span class="board-head">
                                <span class="board-name">{label}</span>
                                <span class=status_class>{status}</span>
                            </span>
                            <span class="muted small">{identity}</span>
                            <dl class="facts">
                                <dt>{t!("Flash")}</dt>
                                <dd>{t!("{kb} KB for the firmware", kb = memory.app_capacity() / 1024)}</dd>
                                <dt>"RAM"</dt>
                                <dd>{format!("{} KB", memory.ram_size / 1024)}</dd>
                                <dt>{t!("Flashing")}</dt>
                                <dd>{flash}</dd>
                                <dt>{t!("Profiles")}</dt>
                                <dd>{profiles}</dd>
                            </dl>
                        </ChoiceCard>
                    }
                })
                .collect_view(),
        )
    };

    view! {
        <PageHead title=Step::Board.label()>
            <NextButton from=Step::Board />
        </PageHead>
        <section class="panel" id="section-boards" data-spy>
            <header class="panel-head">
                <h2>{t!("Pick your board")}</h2>
            </header>
            <div class="panel-body">
                <p class="muted intro">
                    {t!("The controller board running printhor. Its machine profile follows from the purpose, chosen next.")}
                </p>
                <div class="grid">{boards}</div>
            </div>
        </section>
        <Workspace />
    }
}

/// Saved configurations: the same as the dialog of the header (see [crate::configs])
#[component]
fn Workspace() -> impl IntoView {
    view! {
        <section class="panel" id="section-workspace" data-spy>
            <header class="panel-head">
                <h2>{t!("Workspace")}</h2>
            </header>
            <div class="panel-body">
            <p class="muted small">
                {t!("Configurations are kept in this browser (also offline). Export them to share or back them up.")}
            </p>
            <crate::configs::Configs prefix="workspace" />
            </div>
        </section>
    }
}
