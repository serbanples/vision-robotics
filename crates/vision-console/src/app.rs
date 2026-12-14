//! The console around the viewer: the jog keys taken in the raw-input hook, the frame-driven heartbeats, the panels,
//! and the I/O bridge.
//!
//! In M1 step 1 the bridge's worker is a recorder: it logs what the console would send, because there is no core
//! yet. Steps 6 and 8 replace it with the gRPC client.

use vision_viewer::{Around, Target, egui};

use crate::bridge::{Bridge, Inbox, Publisher, Received};
use crate::input::{Action, JogInput};
use crate::panels::{ConsoleState, panels};

/// What the recorder worker has seen: one line per message, newest last.
pub type Recorded = Vec<String>;

/// The recorder worker: publishes a line for every STOP and command, in the order it takes them.
pub async fn recorder(mut inbox: Inbox<Action>, publisher: Publisher<Recorded>) {
    while let Some(message) = inbox.next().await {
        let line = match message {
            Received::Stop(a) => format!("would send STOP: {a:?}"),
            Received::Command(a) => format!("would send: {a:?}"),
        };
        publisher.modify(|lines| lines.push(line));
    }
}

/// The console: Vision's panels and the jog keys, around the viewer.
pub struct Console {
    input: JogInput,
    bridge: Bridge<Action, Recorded>,
    state: ConsoleState,
    seen: usize,
}

impl Console {
    /// A console whose panels say it follows `connection`, with its I/O thread started.
    pub fn new(ctx: &egui::Context, connection: &str) -> std::io::Result<Console> {
        let bridge = Bridge::start(ctx.clone(), Vec::new(), recorder)?;
        let state = ConsoleState { connection: connection.to_owned(), ..ConsoleState::default() };
        Ok(Console { input: JogInput::new(), bridge, state, seen: 0 })
    }

    /// Sends an action: STOP ALL through the STOP channel, everything else through the queue.
    fn dispatch(&mut self, action: Action) {
        match action {
            Action::JogStart(_) => self.state.heartbeats = 0,
            Action::Heartbeat => self.state.heartbeats += 1,
            Action::StopAll => self.input.stop_all(),
            Action::JogEnd(_) => {}
        }
        let sent = match action {
            Action::StopAll => self.bridge.stop(action),
            _ => self.bridge.send(action),
        };
        if let Err(e) = sent {
            self.state.log(format!("{action:?} not sent: {e}"));
        }
        self.state.held = self.input.held();
        self.state.active = self.input.is_active();
    }
}

impl Around for Console {
    fn raw_input_hook(&mut self, ctx: &egui::Context, raw: &mut egui::RawInput) {
        let text_focus = ctx.egui_wants_keyboard_input();
        for action in self.input.take(raw, text_focus) {
            self.dispatch(action);
        }
    }

    fn logic(&mut self, ctx: &egui::Context) {
        let now = ctx.input(|i| i.time);
        if let Some(action) = self.input.frame(now) {
            self.dispatch(action);
        }
        if let Some(after) = self.input.repaint_after() {
            ctx.request_repaint_after(after);
        }
        self.state.held = self.input.held();
        self.state.active = self.input.is_active();
        let new: Vec<String> = self.bridge.state(|lines| lines.iter().skip(self.seen).cloned().collect());
        self.seen += new.len();
        for line in new {
            // Heartbeats are counted in the side panel rather than listed.
            if !line.ends_with("Heartbeat") {
                self.state.log(line);
            }
        }
    }

    fn panels(&mut self, ui: &mut egui::Ui) {
        for action in panels(ui, &self.state) {
            self.dispatch(action);
        }
    }
}

/// Opens the console, with the viewer following `rerun_url`, and returns when its window closes. Must run on the main
/// thread.
pub fn run(rerun_url: &str) -> anyhow::Result<()> {
    let url = rerun_url.to_owned();
    vision_viewer::run_with(&Target::Connect(url.clone()), "vision-console", move |cc| {
        Console::new(&cc.egui_ctx, &url).map_err(|e| anyhow::anyhow!("the console's I/O thread didn't start: {e}"))
    })
}
