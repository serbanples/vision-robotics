//! The console's own panels (M1 §5.7): drawn from a [`ConsoleState`], returning the [`Action`]s the operator asked
//! for, so they are tested with `egui_kittest` without the viewer. STOP ALL is in Vision's top bar, outside the
//! viewer's layout, so no viewer layout can hide it.

use std::collections::VecDeque;

use vision_viewer::egui;

use crate::input::{Action, JogKey};

/// How many lines the event list keeps.
pub const LOG_LINES: usize = 50;

/// What the panels show.
#[derive(Debug, Clone, Default)]
pub struct ConsoleState {
    /// Where the console is connected (in M1 step 1, the Rerun URL the viewer follows).
    pub connection: String,
    /// The jog key held, if any.
    pub held: Option<JogKey>,
    /// Whether a jog is open.
    pub active: bool,
    /// Heartbeats sent in the current jog.
    pub heartbeats: u64,
    /// The latest events, newest last.
    pub log: VecDeque<String>,
}

impl ConsoleState {
    /// Adds a line to the event list, dropping the oldest past [`LOG_LINES`].
    pub fn log(&mut self, line: impl Into<String>) {
        self.log.push_back(line.into());
        while self.log.len() > LOG_LINES {
            self.log.pop_front();
        }
    }
}

/// Draws the top bar and the side panel, and returns what the operator asked for.
pub fn panels(ui: &mut egui::Ui, state: &ConsoleState) -> Vec<Action> {
    let mut actions = Vec::new();
    egui::Panel::top("console-bar").show(ui, |ui| {
        ui.horizontal(|ui| {
            ui.strong("VISION");
            ui.label(&state.connection);
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                let stop = egui::Button::new(egui::RichText::new("STOP ALL").strong().color(egui::Color32::WHITE))
                    .fill(egui::Color32::from_rgb(200, 30, 30));
                if ui.add(stop).clicked() {
                    actions.push(Action::StopAll);
                }
            });
        });
    });
    egui::Panel::left("console-side").show(ui, |ui| {
        ui.heading("Jog");
        let held = state.held.map_or_else(|| "none".to_owned(), |k| k.to_string());
        ui.label(format!("Held: {held}"));
        ui.label(format!("Jog: {}", if state.active { "open" } else { "closed" }));
        ui.label(format!("Heartbeats: {}", state.heartbeats));
        ui.small("Hold ←/→, ↓/↑, PgDn/PgUp to jog X, Y, Z. Esc is STOP ALL.");
        ui.separator();
        ui.heading("Events");
        egui::ScrollArea::vertical().stick_to_bottom(true).show(ui, |ui| {
            for line in &state.log {
                ui.monospace(line);
            }
        });
    });
    actions
}
