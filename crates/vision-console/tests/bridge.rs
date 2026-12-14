//! The console's I/O bridge (M1 step 1): commands in order, state back with a repaint, STOP never behind the queue.

use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::{Duration, Instant};

use vision_console::bridge::{Bridge, BridgeError, Inbox, Publisher, QUEUE, Received};
use vision_console::egui;

/// Waits up to 5 s for `f` to hold.
fn eventually(what: &str, f: impl Fn() -> bool) {
    let start = Instant::now();
    while !f() {
        assert!(start.elapsed() < Duration::from_secs(5), "timed out waiting for {what}");
        std::thread::yield_now();
    }
}

type Seen = Vec<Received<u32>>;
type Worker = std::pin::Pin<Box<dyn Future<Output = ()> + Send>>;

/// A worker that waits for a go signal, then records every message it receives.
fn recorder(go: tokio::sync::oneshot::Receiver<()>) -> impl FnOnce(Inbox<u32>, Publisher<Seen>) -> Worker {
    move |mut inbox, publisher| {
        Box::pin(async move {
            let _ = go.await;
            while let Some(m) = inbox.next().await {
                publisher.modify(|seen| seen.push(m));
            }
        })
    }
}

/// A bridge whose recorder waits for `go`. The fields drop in order, so `go` is dropped (releasing the worker) before
/// the bridge waits for it, even when a test panics.
struct Paused {
    go: Option<tokio::sync::oneshot::Sender<()>>,
    bridge: Bridge<u32, Seen>,
}

impl Paused {
    fn new() -> Paused {
        let (go, wait) = tokio::sync::oneshot::channel();
        let bridge = Bridge::start(egui::Context::default(), Vec::new(), recorder(wait)).unwrap();
        Paused { go: Some(go), bridge }
    }

    fn go(&mut self) {
        if let Some(go) = self.go.take() {
            let _ = go.send(());
        }
    }
}

#[test]
fn commands_arrive_in_order_and_state_asks_for_a_repaint() {
    let ctx = egui::Context::default();
    let repaints = Arc::new(AtomicUsize::new(0));
    let counter = repaints.clone();
    ctx.set_request_repaint_callback(move |_| {
        counter.fetch_add(1, Ordering::SeqCst);
    });
    let (go, wait) = tokio::sync::oneshot::channel();
    let bridge = Bridge::start(ctx.clone(), Vec::new(), recorder(wait)).unwrap();
    go.send(()).unwrap();
    for n in 0..5 {
        bridge.send(n).unwrap();
    }
    eventually("5 commands", || bridge.state(Vec::len) == 5);
    let seen = bridge.state(Clone::clone);
    assert_eq!(seen, (0..5).map(Received::Command).collect::<Vec<_>>());
    // egui merges requests while one is pending, so the callback counts at least one, not five. The worker asks
    // right after publishing, so wait for it.
    eventually("a repaint request", || repaints.load(Ordering::SeqCst) >= 1);

    // Once frames have run and nothing is pending, one more update leaves a repaint pending.
    while ctx.has_requested_repaint() {
        ctx.run_ui(egui::RawInput::default(), |_| {}).textures_delta.clear();
    }
    bridge.send(5).unwrap();
    eventually("the sixth command", || bridge.state(Vec::len) == 6);
    eventually("the update after a frame to ask for a repaint", || ctx.has_requested_repaint());
}

#[test]
fn a_stop_is_taken_before_every_queued_command() {
    let mut p = Paused::new();
    // The worker is paused: fill the queue, then STOP.
    for n in 0..QUEUE as u32 {
        p.bridge.send(n).unwrap();
    }
    p.bridge.stop(99).unwrap();
    p.go();
    eventually("all messages", || p.bridge.state(Vec::len) == QUEUE + 1);
    let seen = p.bridge.state(Clone::clone);
    assert_eq!(seen.first(), Some(&Received::Stop(99)), "{seen:?}");
}

#[test]
fn a_full_queue_refuses_the_command_and_a_stop_still_goes() {
    let p = Paused::new();
    for n in 0..QUEUE as u32 {
        p.bridge.send(n).unwrap();
    }
    assert_eq!(p.bridge.send(8), Err(BridgeError::Full));
    assert_eq!(p.bridge.stop(99), Ok(()));
}

#[test]
fn dropping_the_bridge_stops_its_thread() {
    let finished = Arc::new(AtomicUsize::new(0));
    let flag = finished.clone();
    let bridge =
        Bridge::start(egui::Context::default(), (), move |mut inbox: Inbox<u32>, _p: Publisher<()>| async move {
            while inbox.next().await.is_some() {}
            flag.fetch_add(1, Ordering::SeqCst);
        })
        .unwrap();
    assert!(bridge.is_running());
    drop(bridge);
    assert_eq!(finished.load(Ordering::SeqCst), 1, "the worker returned before drop finished");
}

#[test]
fn a_stopped_worker_is_reported() {
    let bridge = Bridge::start(egui::Context::default(), (), |_inbox: Inbox<u32>, _p: Publisher<()>| async {}).unwrap();
    eventually("the worker to return", || !bridge.is_running());
    assert_eq!(bridge.send(1), Err(BridgeError::Closed));
    assert_eq!(bridge.stop(1), Err(BridgeError::Closed));
}
