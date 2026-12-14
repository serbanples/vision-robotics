//! The console's panels with `egui_kittest` (M1 step 1), without the viewer.

use std::cell::RefCell;

use egui_kittest::Harness;
use egui_kittest::kittest::Queryable;
use vision_console::input::{Action, Axis, JogKey};
use vision_console::panels::{ConsoleState, LOG_LINES, panels};

fn harness(state: ConsoleState, actions: &RefCell<Vec<Action>>) -> Harness<'_> {
    // The viewer's fonts, as in the console: egui is built without its own.
    Harness::builder()
        .with_context_setup(vision_viewer::apply_style)
        .build_ui(move |ui| actions.borrow_mut().extend(panels(ui, &state)))
}

#[test]
fn stop_all_returns_stop_all() {
    let actions = RefCell::new(Vec::new());
    let mut h = harness(ConsoleState::default(), &actions);
    h.run();
    assert!(actions.borrow().is_empty());
    h.get_by_label("STOP ALL").click();
    h.run();
    assert_eq!(*actions.borrow(), vec![Action::StopAll]);
}

#[test]
fn the_side_panel_shows_the_jog() {
    let state = ConsoleState {
        connection: "rerun+http://127.0.0.1:9876/proxy".to_owned(),
        held: Some(JogKey { axis: Axis::Z, dir: -1 }),
        active: true,
        heartbeats: 7,
        ..ConsoleState::default()
    };
    let actions = RefCell::new(Vec::new());
    let mut h = harness(state, &actions);
    h.run();
    h.get_by_label("Held: Z−");
    h.get_by_label("Jog: open");
    h.get_by_label("Heartbeats: 7");
    h.get_by_label("rerun+http://127.0.0.1:9876/proxy");
}

#[test]
fn the_panels_draw_an_empty_state() {
    let actions = RefCell::new(Vec::new());
    let mut h = harness(ConsoleState::default(), &actions);
    h.run();
    h.get_by_label("Held: none");
    h.get_by_label("Jog: closed");
}

#[test]
fn the_event_list_keeps_the_latest_lines() {
    let mut state = ConsoleState::default();
    for n in 0..LOG_LINES + 5 {
        state.log(format!("line {n}"));
    }
    assert_eq!(state.log.len(), LOG_LINES);
    assert_eq!(state.log.front().map(String::as_str), Some("line 5"));
    assert_eq!(state.log.back().map(String::as_str), Some(format!("line {}", LOG_LINES + 4)).as_deref());
}
