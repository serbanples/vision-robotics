//! The jog keys: from egui's raw input to what the console sends (M1 §5.7, decision 0006). Plain Rust, with time
//! passed in, so every rule is tested without a window.
//!
//! The rules are megatron's (`useJogControls.ts`):
//! - ←/→, ↓/↑ and PageDown/PageUp jog X, Y and Z, minus and plus. A held key is the deadman.
//! - **Esc is STOP ALL,** even while a text field has focus.
//! - **Ignored:** a key repeat, a press with Alt, Ctrl or Command, a press while a text field has focus, and a press
//!   while a jog key is already held.
//! - **Released by:** the key-up of any jog key, the window losing focus, the window being minimised, a pointer
//!   release or the pointer leaving, and [`JogInput::release`] (a change of arm or speed).
//! - **Heartbeats** every 80 ms while the jog is active, driven by the frame loop: [`JogInput::frame`] runs once per
//!   frame, and [`JogInput::repaint_after`] keeps frames coming every 40 ms while a key is held. If the frame loop
//!   stalls for more than 250 ms the console ends the jog itself (`Stalled`); the core has stopped it already.
//! - After a stop that the key didn't cause (a stall, or Esc), the press stays latched: the jog resumes only after the
//!   key is released and pressed again.

use std::time::Duration;

use vision_viewer::egui::{Event, Key, Modifiers, RawInput, ViewportId};

/// The heartbeat period while jogging (megatron's 80 ms).
pub const HEARTBEAT_S: f64 = 0.080;

/// A gap between frames longer than this ends the jog (the core's 250 ms watchdog).
pub const STALL_S: f64 = 0.250;

/// How often frames are requested while a jog key is held.
pub const REPAINT: Duration = Duration::from_millis(40);

/// A station axis.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Axis {
    /// Station X.
    X,
    /// Station Y.
    Y,
    /// Station Z.
    Z,
}

/// A jog key: an axis and a direction (−1 or +1).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct JogKey {
    /// The axis.
    pub axis: Axis,
    /// −1 or +1.
    pub dir: i8,
}

impl std::fmt::Display for JogKey {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{:?}{}", self.axis, if self.dir < 0 { '−' } else { '+' })
    }
}

/// The jog key `key` is, if any.
pub fn jog_key(key: Key) -> Option<JogKey> {
    let (axis, dir) = match key {
        Key::ArrowLeft => (Axis::X, -1),
        Key::ArrowRight => (Axis::X, 1),
        Key::ArrowDown => (Axis::Y, -1),
        Key::ArrowUp => (Axis::Y, 1),
        Key::PageDown => (Axis::Z, -1),
        Key::PageUp => (Axis::Z, 1),
        _ => return None,
    };
    Some(JogKey { axis, dir })
}

/// Why a jog ended.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EndReason {
    /// A jog key was released.
    Released,
    /// The window lost focus.
    FocusLost,
    /// The window was minimised.
    Hidden,
    /// A pointer was released, or left the window.
    Pointer,
    /// The frame loop stalled for more than [`STALL_S`].
    Stalled,
    /// The arm or the speed changed.
    Changed,
}

/// What the console sends.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Action {
    /// Open a jog.
    JogStart(JogKey),
    /// Keep the open jog alive.
    Heartbeat,
    /// Close the open jog.
    JogEnd(EndReason),
    /// Stop every arm.
    StopAll,
}

/// The jog keys' state.
#[derive(Debug, Default, Clone)]
pub struct JogInput {
    /// The key held down, latched until its release.
    held: Option<JogKey>,
    /// Whether a jog is open (heartbeats are being sent).
    active: bool,
    /// The time of the last frame while active.
    last_frame: f64,
    /// The time of the last heartbeat (or of the start).
    last_heartbeat: f64,
}

impl JogInput {
    /// A state with no key held.
    pub fn new() -> JogInput {
        JogInput::default()
    }

    /// The key held down, if any (latched even while no jog is open).
    pub fn held(&self) -> Option<JogKey> {
        self.held
    }

    /// Whether a jog is open.
    pub fn is_active(&self) -> bool {
        self.active
    }

    /// Takes the jog keys and Esc out of `raw.events`, so nothing after this sees them, and returns what they and the
    /// frame's focus, minimise and pointer events mean. With `text_focus`, jog keys are left for the text field (Esc
    /// is still taken). Other events are left in place.
    pub fn take(&mut self, raw: &mut RawInput, text_focus: bool) -> Vec<Action> {
        let now = raw.time.unwrap_or(self.last_frame);
        let mut out = Vec::new();
        let events = std::mem::take(&mut raw.events);
        for event in events {
            match &event {
                Event::Key { key: Key::Escape, pressed, repeat, .. } => {
                    if *pressed && !*repeat {
                        self.stop_all();
                        out.push(Action::StopAll);
                    }
                    continue; // taken, with or without text focus
                }
                Event::Key { key, pressed, repeat, modifiers, .. } => {
                    if let Some(jog) = jog_key(*key) {
                        if *pressed {
                            if !text_focus && !*repeat && !held_modifier(modifiers) && self.held.is_none() {
                                self.held = Some(jog);
                                self.active = true;
                                self.last_frame = now;
                                self.last_heartbeat = now;
                                out.push(Action::JogStart(jog));
                            }
                        } else {
                            out.extend(self.end(EndReason::Released));
                        }
                        if !text_focus {
                            continue; // taken
                        }
                    }
                }
                Event::WindowFocused(false) => out.extend(self.end(EndReason::FocusLost)),
                Event::PointerButton { pressed: false, .. } | Event::PointerGone => {
                    out.extend(self.end(EndReason::Pointer));
                }
                _ => {}
            }
            raw.events.push(event);
        }
        if !raw.focused {
            out.extend(self.end(EndReason::FocusLost));
        }
        if raw.viewports.get(&ViewportId::ROOT).and_then(|v| v.minimized) == Some(true) {
            out.extend(self.end(EndReason::Hidden));
        }
        out
    }

    /// Runs once per frame, at time `now` (seconds): a heartbeat every [`HEARTBEAT_S`] while the jog is open, or the
    /// jog's end if the frame loop stalled for more than [`STALL_S`]. After a stall the key stays latched.
    pub fn frame(&mut self, now: f64) -> Option<Action> {
        if !self.active {
            return None;
        }
        let gap = now - self.last_frame;
        self.last_frame = now;
        if gap > STALL_S {
            self.active = false;
            return Some(Action::JogEnd(EndReason::Stalled));
        }
        if now - self.last_heartbeat >= HEARTBEAT_S {
            self.last_heartbeat = now;
            return Some(Action::Heartbeat);
        }
        None
    }

    /// Releases the key and ends the open jog, if any: for a change of arm or speed ([`EndReason::Changed`]).
    pub fn release(&mut self, reason: EndReason) -> Option<Action> {
        self.end(reason)
    }

    /// STOP ALL was sent (Esc or the button): the open jog ends without a `JogEnd`, since the STOP ends it, and the
    /// key stays latched until it is released.
    pub fn stop_all(&mut self) {
        self.active = false;
    }

    /// When the next frame is needed: every [`REPAINT`] while a jog is open, so heartbeats keep coming.
    pub fn repaint_after(&self) -> Option<Duration> {
        self.active.then_some(REPAINT)
    }

    fn end(&mut self, reason: EndReason) -> Option<Action> {
        self.held = None;
        if self.active {
            self.active = false;
            Some(Action::JogEnd(reason))
        } else {
            None
        }
    }
}

/// Alt, Ctrl or Command: a press with any of these is a shortcut, not a jog.
fn held_modifier(m: &Modifiers) -> bool {
    m.alt || m.ctrl || m.command || m.mac_cmd
}
