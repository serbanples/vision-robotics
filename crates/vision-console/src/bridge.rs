//! The console's I/O thread (M1 §5.7): a tokio runtime on its own thread, with channels to the UI.
//!
//! - **Commands** go through a bounded queue of [`QUEUE`]. A full queue is an error the caller sees
//!   ([`BridgeError::Full`]); nothing is dropped silently.
//! - **STOP** has its own channel, and [`Inbox::next`] always takes it first, so a STOP never waits behind queued
//!   commands (invariant 4, on the client's side).
//! - **State** comes back through a latest-value channel ([`tokio::sync::watch`]), read by the UI without blocking.
//!   Every update asks egui for a repaint.
//!
//! The worker, the async function that does the I/O, is passed in: in M1 step 1 a local recorder, later the gRPC
//! client.

use std::future::Future;
use std::thread::JoinHandle;

use tokio::sync::{mpsc, watch};
use vision_viewer::egui;

/// The command queue's capacity (M1 §5.1's 8).
pub const QUEUE: usize = 8;

/// Why a command wasn't sent.
#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
pub enum BridgeError {
    /// The command queue is full; the command was not sent.
    #[error("the command queue is full ({QUEUE}); the command was not sent")]
    Full,
    /// The I/O thread has stopped.
    #[error("the console's I/O thread has stopped")]
    Closed,
}

/// What the worker receives, in priority order.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Received<C> {
    /// A STOP: taken before any queued command.
    Stop(C),
    /// A queued command.
    Command(C),
}

/// The worker's side of the channels.
pub struct Inbox<C> {
    stop: mpsc::UnboundedReceiver<C>,
    commands: mpsc::Receiver<C>,
}

impl<C> Inbox<C> {
    /// The next message: a waiting STOP first, then the oldest command. `None` once the bridge is dropped and both
    /// channels are empty.
    pub async fn next(&mut self) -> Option<Received<C>> {
        tokio::select! {
            biased;
            Some(c) = self.stop.recv() => Some(Received::Stop(c)),
            Some(c) = self.commands.recv() => Some(Received::Command(c)),
            else => None,
        }
    }
}

/// The worker's way to publish state: the UI sees the latest value, and is asked to repaint.
pub struct Publisher<S> {
    tx: watch::Sender<S>,
    ctx: egui::Context,
}

impl<S> Publisher<S> {
    /// Replaces the state the UI sees, and asks for a repaint.
    pub fn publish(&self, state: S) {
        self.tx.send_replace(state);
        self.ctx.request_repaint();
    }

    /// Changes the state in place, and asks for a repaint.
    pub fn modify(&self, f: impl FnOnce(&mut S)) {
        self.tx.send_modify(f);
        self.ctx.request_repaint();
    }
}

/// The UI's side: send commands and STOPs, read the latest state.
pub struct Bridge<C, S> {
    stop: Option<mpsc::UnboundedSender<C>>,
    commands: Option<mpsc::Sender<C>>,
    state: watch::Receiver<S>,
    thread: Option<JoinHandle<()>>,
}

impl<C: Send + 'static, S: Send + Sync + 'static> Bridge<C, S> {
    /// Starts the I/O thread (`console-io`), running `worker` on a tokio runtime until it returns. `initial` is the
    /// state the UI sees until the worker publishes.
    pub fn start<F, Fut>(ctx: egui::Context, initial: S, worker: F) -> std::io::Result<Bridge<C, S>>
    where
        F: FnOnce(Inbox<C>, Publisher<S>) -> Fut + Send + 'static,
        Fut: Future<Output = ()>,
    {
        let (stop_tx, stop_rx) = mpsc::unbounded_channel();
        let (cmd_tx, cmd_rx) = mpsc::channel(QUEUE);
        let (state_tx, state_rx) = watch::channel(initial);
        let runtime = tokio::runtime::Builder::new_current_thread().enable_all().build()?;
        let thread = std::thread::Builder::new().name("console-io".to_owned()).spawn(move || {
            let inbox = Inbox { stop: stop_rx, commands: cmd_rx };
            let publisher = Publisher { tx: state_tx, ctx };
            runtime.block_on(worker(inbox, publisher));
        })?;
        Ok(Bridge { stop: Some(stop_tx), commands: Some(cmd_tx), state: state_rx, thread: Some(thread) })
    }

    /// Queues a command. A full queue returns [`BridgeError::Full`] and the command is not sent.
    pub fn send(&self, command: C) -> Result<(), BridgeError> {
        let tx = self.commands.as_ref().ok_or(BridgeError::Closed)?;
        tx.try_send(command).map_err(|e| match e {
            mpsc::error::TrySendError::Full(_) => BridgeError::Full,
            mpsc::error::TrySendError::Closed(_) => BridgeError::Closed,
        })
    }

    /// Sends a STOP. It never waits behind queued commands, and is never refused for a full queue.
    pub fn stop(&self, command: C) -> Result<(), BridgeError> {
        let tx = self.stop.as_ref().ok_or(BridgeError::Closed)?;
        tx.send(command).map_err(|_| BridgeError::Closed)
    }

    /// The latest state, read without blocking the I/O thread for longer than a copy.
    pub fn state<R>(&self, f: impl FnOnce(&S) -> R) -> R {
        f(&self.state.borrow())
    }

    /// Whether the I/O thread is still running.
    pub fn is_running(&self) -> bool {
        self.thread.as_ref().is_some_and(|t| !t.is_finished())
    }
}

impl<C, S> Drop for Bridge<C, S> {
    /// Closes both channels, so the worker's [`Inbox::next`] returns `None`, and waits for the thread.
    fn drop(&mut self) {
        self.stop = None;
        self.commands = None;
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}
