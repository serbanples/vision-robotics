//! The jog keys' rules (M1 step 1, decision 0006), without a window: each rule has a case that fails without it.

use vision_console::egui::{Event, Key, Modifiers, PointerButton, Pos2, RawInput, ViewportId, ViewportInfo};
use vision_console::input::{Action, Axis, EndReason, HEARTBEAT_S, JogInput, JogKey, REPAINT, STALL_S, jog_key};

fn key(key: Key, pressed: bool) -> Event {
    Event::Key { key, physical_key: None, pressed, repeat: false, modifiers: Modifiers::default() }
}

fn raw(time: f64, events: Vec<Event>) -> RawInput {
    RawInput { time: Some(time), events, ..RawInput::default() }
}

/// Runs `take` on one frame's events, without text focus.
fn take(input: &mut JogInput, time: f64, events: Vec<Event>) -> Vec<Action> {
    input.take(&mut raw(time, events), false)
}

/// A jog on X+ started at t = 0.
fn jogging() -> JogInput {
    let mut input = JogInput::new();
    assert_eq!(take(&mut input, 0.0, vec![key(Key::ArrowRight, true)]), vec![Action::JogStart(x_plus())]);
    input
}

fn x_plus() -> JogKey {
    JogKey { axis: Axis::X, dir: 1 }
}

#[test]
fn each_key_starts_its_axis_and_direction() {
    let cases = [
        (Key::ArrowLeft, Axis::X, -1),
        (Key::ArrowRight, Axis::X, 1),
        (Key::ArrowDown, Axis::Y, -1),
        (Key::ArrowUp, Axis::Y, 1),
        (Key::PageDown, Axis::Z, -1),
        (Key::PageUp, Axis::Z, 1),
    ];
    for (k, axis, dir) in cases {
        let mut input = JogInput::new();
        assert_eq!(take(&mut input, 0.0, vec![key(k, true)]), vec![Action::JogStart(JogKey { axis, dir })], "{k:?}");
        assert!(input.is_active());
    }
    assert_eq!(jog_key(Key::A), None);
    assert_eq!(jog_key(Key::Space), None);
}

#[test]
fn a_repeat_is_ignored() {
    let mut input = JogInput::new();
    let repeat = Event::Key {
        key: Key::ArrowRight,
        physical_key: None,
        pressed: true,
        repeat: true,
        modifiers: Modifiers::default(),
    };
    assert_eq!(take(&mut input, 0.0, vec![repeat]), vec![]);
    assert!(!input.is_active());
}

#[test]
fn a_press_with_alt_ctrl_or_command_is_ignored() {
    for modifiers in [Modifiers::ALT, Modifiers::CTRL, Modifiers::COMMAND, Modifiers::MAC_CMD] {
        let mut input = JogInput::new();
        let press = Event::Key { key: Key::ArrowRight, physical_key: None, pressed: true, repeat: false, modifiers };
        assert_eq!(take(&mut input, 0.0, vec![press]), vec![], "{modifiers:?}");
    }
    // Shift alone is not a shortcut.
    let mut input = JogInput::new();
    let press = Event::Key {
        key: Key::ArrowRight,
        physical_key: None,
        pressed: true,
        repeat: false,
        modifiers: Modifiers::SHIFT,
    };
    assert_eq!(take(&mut input, 0.0, vec![press]), vec![Action::JogStart(x_plus())]);
}

#[test]
fn with_text_focus_a_press_is_ignored_and_left_for_the_field() {
    let mut input = JogInput::new();
    let mut frame = raw(0.0, vec![key(Key::ArrowRight, true)]);
    assert_eq!(input.take(&mut frame, true), vec![]);
    assert_eq!(frame.events, vec![key(Key::ArrowRight, true)]);
    assert!(!input.is_active());
}

#[test]
fn releasing_the_held_key_ends_the_jog() {
    let mut input = jogging();
    assert_eq!(take(&mut input, 0.1, vec![key(Key::ArrowRight, false)]), vec![Action::JogEnd(EndReason::Released)]);
    assert!(!input.is_active());
    assert_eq!(input.held(), None);
}

#[test]
fn releasing_another_jog_key_ends_the_jog_too() {
    let mut input = jogging();
    assert_eq!(take(&mut input, 0.1, vec![key(Key::PageUp, false)]), vec![Action::JogEnd(EndReason::Released)]);
}

#[test]
fn a_second_key_while_one_is_held_is_ignored() {
    let mut input = jogging();
    assert_eq!(take(&mut input, 0.05, vec![key(Key::ArrowUp, true)]), vec![]);
    assert_eq!(input.held(), Some(x_plus()));
}

#[test]
fn focus_loss_ends_the_jog() {
    let mut input = jogging();
    assert_eq!(take(&mut input, 0.1, vec![Event::WindowFocused(false)]), vec![Action::JogEnd(EndReason::FocusLost)]);

    let mut input = jogging();
    let mut frame = raw(0.1, vec![]);
    frame.focused = false;
    assert_eq!(input.take(&mut frame, false), vec![Action::JogEnd(EndReason::FocusLost)]);
}

#[test]
fn minimising_ends_the_jog() {
    let mut input = jogging();
    let mut frame = raw(0.1, vec![]);
    frame.viewports.insert(ViewportId::ROOT, ViewportInfo { minimized: Some(true), ..ViewportInfo::default() });
    assert_eq!(input.take(&mut frame, false), vec![Action::JogEnd(EndReason::Hidden)]);
}

#[test]
fn a_pointer_release_or_the_pointer_leaving_ends_the_jog() {
    let release = Event::PointerButton {
        pos: Pos2::ZERO,
        button: PointerButton::Primary,
        pressed: false,
        modifiers: Modifiers::default(),
    };
    for event in [release, Event::PointerGone] {
        let mut input = jogging();
        assert_eq!(take(&mut input, 0.1, vec![event.clone()]), vec![Action::JogEnd(EndReason::Pointer)], "{event:?}");
    }
}

#[test]
fn a_change_of_arm_or_speed_ends_the_jog() {
    let mut input = jogging();
    assert_eq!(input.release(EndReason::Changed), Some(Action::JogEnd(EndReason::Changed)));
    assert_eq!(input.held(), None);
    assert_eq!(input.release(EndReason::Changed), None);
}

#[test]
fn esc_is_stop_all_with_or_without_text_focus_and_ends_the_jog() {
    let mut input = jogging();
    assert_eq!(take(&mut input, 0.1, vec![key(Key::Escape, true)]), vec![Action::StopAll]);
    assert!(!input.is_active());

    let mut input = JogInput::new();
    let mut frame = raw(0.0, vec![key(Key::Escape, true)]);
    assert_eq!(input.take(&mut frame, true), vec![Action::StopAll]);
    assert!(frame.events.is_empty(), "Esc is taken even with text focus");
}

#[test]
fn after_esc_the_key_stays_latched_until_pressed_again() {
    let mut input = jogging();
    take(&mut input, 0.1, vec![key(Key::Escape, true)]);
    assert_eq!(take(&mut input, 0.2, vec![key(Key::ArrowRight, true)]), vec![], "still held: no new jog");
    assert_eq!(take(&mut input, 0.3, vec![key(Key::ArrowRight, false)]), vec![], "the jog was already closed");
    assert_eq!(take(&mut input, 0.4, vec![key(Key::ArrowRight, true)]), vec![Action::JogStart(x_plus())]);
}

#[test]
fn the_stop_all_button_ends_the_jog_and_keeps_the_key_latched() {
    let mut input = jogging();
    input.stop_all();
    assert!(!input.is_active());
    assert_eq!(input.frame(0.1), None, "no heartbeat after STOP ALL");
    assert_eq!(input.held(), Some(x_plus()));
    assert_eq!(take(&mut input, 0.2, vec![key(Key::ArrowRight, true)]), vec![], "still held: no new jog");
}

#[test]
fn jog_keys_and_esc_are_taken_and_everything_else_is_left() {
    let mut input = JogInput::new();
    let kept = vec![
        key(Key::A, true),
        key(Key::Space, true),
        Event::Text("a".to_owned()),
        Event::PointerMoved(Pos2::new(1.0, 2.0)),
    ];
    let mut events = vec![key(Key::ArrowRight, true), key(Key::Escape, true), key(Key::PageUp, false)];
    events.extend(kept.clone());
    events.push(key(Key::ArrowLeft, false));
    let mut frame = raw(0.0, events);
    input.take(&mut frame, false);
    assert_eq!(frame.events, kept);
    for event in &frame.events {
        if let Event::Key { key, .. } = event {
            assert!(jog_key(*key).is_none() && *key != Key::Escape, "{key:?} reached the viewer");
        }
    }
}

/// Runs frames every `dt` from `from` to `to` (exclusive) and returns the heartbeats' times.
fn heartbeats(input: &mut JogInput, from: f64, to: f64, dt: f64) -> Vec<f64> {
    let mut out = Vec::new();
    let mut t = from;
    while t < to {
        match input.frame(t) {
            Some(Action::Heartbeat) => out.push(t),
            None => {}
            Some(other) => panic!("unexpected {other:?} at {t}"),
        }
        t += dt;
    }
    out
}

#[test]
fn heartbeats_come_every_80_ms_while_held() {
    let mut input = jogging();
    let beats = heartbeats(&mut input, 0.016, 1.0, 0.016);
    assert!((11..=12).contains(&beats.len()), "{} heartbeats in 1 s", beats.len());
    for pair in beats.windows(2) {
        let gap = pair[1] - pair[0];
        assert!((HEARTBEAT_S - 1e-9..HEARTBEAT_S + 0.016 + 1e-9).contains(&gap), "gap {gap}");
    }
    assert_eq!(input.repaint_after(), Some(REPAINT));
}

#[test]
fn no_heartbeats_and_no_repaints_when_nothing_is_held() {
    let mut input = JogInput::new();
    assert_eq!(heartbeats(&mut input, 0.0, 1.0, 0.016), Vec::<f64>::new());
    assert_eq!(input.repaint_after(), None);

    let mut input = jogging();
    take(&mut input, 0.1, vec![key(Key::ArrowRight, false)]);
    assert_eq!(heartbeats(&mut input, 0.1, 1.0, 0.016), Vec::<f64>::new());
    assert_eq!(input.repaint_after(), None);
}

#[test]
fn a_stalled_frame_loop_ends_the_jog_and_keeps_the_key_latched() {
    let mut input = jogging();
    assert_eq!(heartbeats(&mut input, 0.016, 0.2, 0.016).len(), 2);
    // No frames for 300 ms: nothing is sent while stalled, and the next frame ends the jog.
    let last = 0.192;
    assert_eq!(input.frame(last + 0.3), Some(Action::JogEnd(EndReason::Stalled)));
    assert!(!input.is_active());
    assert_eq!(input.frame(last + 0.35), None);
    // Still held: no new jog until a release and a fresh press.
    assert_eq!(take(&mut input, 0.6, vec![key(Key::ArrowRight, true)]), vec![]);
    take(&mut input, 0.7, vec![key(Key::ArrowRight, false)]);
    assert_eq!(take(&mut input, 0.8, vec![key(Key::ArrowRight, true)]), vec![Action::JogStart(x_plus())]);
}

#[test]
fn a_gap_up_to_the_stall_bound_keeps_the_jog() {
    let mut input = jogging();
    assert_eq!(input.frame(STALL_S - 0.01), Some(Action::Heartbeat));
    assert!(input.is_active());
}

#[test]
fn an_idle_console_does_not_stall_its_first_jog() {
    // egui doesn't repaint while idle: a press after seconds of no frames starts a normal jog.
    let mut input = JogInput::new();
    assert_eq!(input.frame(0.0), None);
    assert_eq!(take(&mut input, 10.0, vec![key(Key::ArrowRight, true)]), vec![Action::JogStart(x_plus())]);
    assert_eq!(input.frame(10.0), None);
    assert_eq!(input.frame(10.08), Some(Action::Heartbeat));
}
