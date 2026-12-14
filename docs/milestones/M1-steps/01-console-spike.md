# M1 · Step 1: Console spike, and decision 0006

**Status:** planned 2026-12-08, built 2026-12-09, without waiting for approval as you chose at M1's check-in. Review it
with the Results. The hand check is yours.
**Milestone plan:** [M1 §6, row 1](../M1-operator-console.md#6-work-breakdown), [§5.7](../M1-operator-console.md#57-console-vision-console-egui)
(console), [§9](../M1-operator-console.md#9-risks-and-spikes) (timebox 2 days),
[decision 0005](../../decisions/0005-viewer-embedding.md) (the embedding M0 proved).

## Goal

Answer the console's open questions about egui and the viewer before any console feature is built, and record the
answers in decision 0006. Done when:
- **A `vision-console` binary** shows Vision's panels around the embedded viewer. The viewer follows a Rerun stream
  with the blueprint the stream carries.
- **The jog keys' input logic** is plain Rust, tested without a window, and decides from egui's events what the
  console would send. That covers key down, key up, focus loss, the window being hidden, pointer release, Esc, repeat,
  modifiers, text focus, and a stalled frame loop.
- **Jog keys are taken from egui's input** before the viewer sees them.
- **The tokio bridge:** a runtime on a background thread, with channels to the UI, a STOP path that never waits
  behind other commands, and `request_repaint` on new state.
- **An `egui_kittest` harness** drives the console's panels without the viewer.
- **Decision 0006** records the API facts, each confirmed or with its workaround.

There is no core yet (it starts in step 3), and no gRPC (step 2). In this step the console records what it would send
in its event panel. Steps 6 and 8 connect it.

## What reading the sources found (before any code)

Read in the registry sources of `eframe`, `egui`, `egui-winit` and `egui_kittest` 0.37.0, and `re_viewer` 0.43.2.
- **Taking keys before the viewer:** `eframe::App::raw_input_hook(&mut self, &Context, &mut RawInput)` runs before
  `logic` and `ui`. `re_viewer::App` doesn't override it. The console's hook removes the jog keys from
  `raw_input.events`, so neither egui's widgets nor the viewer's shortcuts see them.
- **Key events:** `Event::Key { key, pressed, repeat, modifiers, .. }`, so repeats and modifiers are visible.
- **Focus:** `Event::WindowFocused(bool)` and `RawInput.focused`.
- **Minimise:** `ViewportInfo.minimized` exists, but egui-winit 0.37 **doesn't update it at runtime on macOS**
  (`egui-winit/src/lib.rs`, egui issue 3494; it is read only when the window is created).
  - Workaround: on macOS minimising takes the focus away, and focus loss releases the jog.
  - Also: eframe stops calling `ui` for a hidden window, so the frame loop stops, and the stall rule below ends the
    heartbeats.
- **`egui_kittest` 0.37.0** is already in the lockfile through Rerun. It uses egui with default features off, so it
  turns on no egui feature and adds no viewer rebuild. `Harness::new_ui` runs a UI closure, and
  `key_down`/`key_up`/`event`/`input_mut` inject input. It doesn't call `raw_input_hook`, so the hook's filtering is
  tested directly on a `RawInput`.

## megatron's rules (read in `megatron/src/components/useJogControls.ts`, read-only)

- ←/→, ↓/↑ and PageDown/PageUp are X, Y and Z, minus and plus.
- **Esc stops,** even in a text field.
- **Ignored:** a repeat, a press with Alt, Ctrl or Meta, a press while a text field has focus, and a press while
  another jog key is held.
- **Release:** the key-up of any jog key; window blur; the window being hidden; pointer-up; pointer-cancel; a change of
  arm or speed.
- **Heartbeat** every 80 ms, only while the window has focus and is visible.
- After a solver stop the press stays latched: a fresh press is needed. The core's half comes in step 4; the
  console's in step 8.

## Design

**`crates/vision-viewer` becomes the one module with every viewer call** (§5.7; decision 0005 said the console builds
on it). It exports:
- `pub use re_viewer::external::{eframe, egui}`;
- `trait Around`, the panels an app draws around the viewer: `raw_input_hook(&mut RawInput)`,
  `logic(&Context)`, `panels(&mut Ui)` (drawn before the viewer takes the rest of the window), `title()`;
- `ViewerApp<A: Around>`, which forwards every `eframe::App` method to `re_viewer::App` and calls `A`'s hooks first;
- `run_with(target, app_name, make: impl FnOnce(&CreationContext) -> A)`.

`vision-viewer`'s own binary uses an `Around` with its one-line bar, and behaves as in M0.

**`crates/vision-console`** (library + thin `main.rs`):
- **`input.rs`, `JogInput`:** megatron's rules as a state machine, with time passed in.
  - `take(&mut RawInput, text_focus) -> Vec<Action>` removes the jog keys and Esc from the events and acts on them,
    on focus events, on the root viewport's `minimized`, and on pointer release or `PointerGone`.
  - `frame(now) -> Option<Action>` runs once per frame. It gives a heartbeat every 80 ms while a key is held. If the
    last frame was more than 250 ms ago, it ends the jog (`Stalled`) and keeps the press latched.
  - `release(reason)` handles a change of arm or speed.
  - `repaint_after()` is 40 ms while a key is held, so frames keep coming.
  - `Action` is `JogStart { axis, dir }`, `Heartbeat`, `JogEnd(EndReason)` or `StopAll`. `EndReason` is `Released`,
    `FocusLost`, `Hidden`, `Pointer`, `Stalled` or `Changed`.
- **`bridge.rs`, `Bridge<Cmd, State>`:** a tokio runtime on a thread named `console-io`.
  - Commands go through a bounded channel of 8. A full queue returns `BridgeError::Full`, so nothing is dropped
    silently.
  - STOP goes through its own channel. The worker's `select!` is `biased` toward it, so STOP never waits behind
    queued commands (invariant 4, on the client's side).
  - State comes back through `tokio::sync::watch` and is read by the UI without blocking. Every update calls
    `Context::request_repaint`.
  - The worker is an async function that the caller passes in. In this step it is a local recorder; in steps 6 and 8
    it is the gRPC client.
- **`panels.rs`:** the top bar (Vision, the connection, a STOP ALL button) and a side panel (the jog state, the
  held key, the heartbeat count, the last actions). They draw from a `ConsoleState` and return the `Action`s they
  produce, so `egui_kittest` tests them without the viewer.
- **`app.rs`, `Console`:** implements `Around`. Its `raw_input_hook` calls `JogInput::take`, with text focus from
  `ctx.wants_keyboard_input()`. Its `logic` calls `frame`, sends the actions through the bridge, and requests the
  next repaint. Its `panels` draws the panels.
- **`main.rs`:** `vision-console [--rerun <url>]`. The default is telemetry's local server, and arguments are checked
  as `vision-viewer` checks them.

**Dependencies:** `vision-viewer` (path), `tokio` (`rt-multi-thread`, `sync`, `macros`), `thiserror`, `anyhow`;
dev-dependency `egui_kittest =0.37.0` (no default features). No new Rerun crate, so the viewer stack is shared with
`vision-viewer`.

**Decision 0006** (`docs/decisions/0006-console-input-and-embedding.md`, `proposed`):
- each API fact above, confirmed or with its workaround;
- the input rules and where each is enforced;
- what is left to the window check by hand.

**Plan updates** (the milestone plan wins, so M1-operator-console.md is fixed in this step):
- **§2:** decision 0005 chose option A.
- **§5.4:** with Menagerie's proxies the saved poses are collision-free (M0 step 18's bench asserts it). Pairs in
  contact at a motion's start still don't block.
- **§5.7:** egui and eframe come through `re_viewer`'s re-exports. The console builds on `vision-viewer`.
  macOS doesn't report minimising, so focus loss and the frame-loop stall cover it.
- **§6 row 2:** codegen with `protox` (pure Rust; `protoc` isn't installed), and tonic 0.14.9 and prost 0.14.6, which
  Rerun already uses.
- **§10:** there is no second machine yet (2026-12-08). Step 11's LAN check waits for one, and the VPN question stays
  open.

## Tests

**`vision-console/tests/input.rs`** (no window). Each rule has a case that would fail without it:
- **Keys:** a press of each of the 6 keys starts the right axis and direction. A repeat is ignored. A press with Alt,
  Ctrl or Command is ignored. A press while text has focus is ignored and left in the events.
- **Release:** the key-up of the held key ends the jog (`Released`). So does the key-up of another jog key.
  - A second jog key pressed while one is held is ignored.
  - `WindowFocused(false)`, `RawInput.focused == false`, `minimized == Some(true)`, a pointer release and
    `PointerGone` each end the jog with their reason. `release(Changed)` ends it too.
- **Esc:** gives `StopAll` with or without text focus, and ends a held jog.
- **Taking keys:** after `take`, the events hold no jog key and no Esc. Every other event (letters, Space, text,
  pointer) is left in place.
- **Heartbeats** (frames 16 ms apart, with time passed in): one every 80 ms while held, none when not held.
  `repaint_after` is 40 ms while held, and `None` otherwise.
- **Stall:** with frames stopped, no heartbeats. A frame 300 ms after the last one ends the jog (`Stalled`), and the
  press stays latched: no new `JogStart` until a key-up and a fresh press.

**`vision-console/tests/bridge.rs`:**
- Commands reach the worker in order. State updates reach the UI and call `request_repaint`, counted with
  `Context::set_request_repaint_callback`.
- **STOP doesn't queue:** with the worker paused and the command queue full, a STOP is received before any queued
  command.
- A ninth command with the queue full returns `Full`.
- Dropping the bridge stops its thread.

**`vision-console/tests/panels.rs`** (`egui_kittest`):
- Clicking STOP ALL returns `StopAll`.
- The side panel shows the held axis and the heartbeat count.
- The panels draw with an empty state.

**`vision-console/tests/args.rs`:** the same checks as `vision-viewer`'s, for `--rerun`.

**`vision-viewer/tests/`:** M0's tests still pass. `ViewerApp<A>` calls `A::raw_input_hook` before the viewer: tested
with an `Around` that records the calls, through a `RawInput` passed to the hook function.

**By hand** (not a hardware check): run `vision-console`, hold → and watch the side panel. Check:
- holding gives `JogStart`, then heartbeats;
- releasing gives `JogEnd(Released)`;
- clicking another app gives `FocusLost`;
- minimising gives `FocusLost` on macOS;
- the viewer doesn't react to the arrow keys.

The terminal I work from can't see other apps' windows (M0 step 16), so this check is yours. Decision 0006 says
which facts depend on it.

**Hand checks** (mutations):
- `take` leaving the jog keys in the events;
- the repeat check removed;
- the stall bound at 2.5 s instead of 250 ms;
- STOP sent through the command queue.

## Done when

- [x] `vision-console` builds and runs on the shared viewer stack, without a second copy of `re_viewer`.
- [x] Every input rule above has a passing test, and the mutations turn tests red.
- [x] Decision 0006 is written (`proposed`), and the plan updates are in M1-operator-console.md.
- [x] `cargo xtask check` is green; Results filled in; one commit on `m1`.

## Results

Built 2026-12-09 on branch `m1`.

**What was built:**
- **`vision-viewer`** is now the one module with every viewer call. It has:
  - `egui` and `eframe` re-exported;
  - `trait Around`, with `raw_input_hook`, `logic` and `panels`;
  - `ViewerApp<A>`, which calls `A`'s hook before each matching `re_viewer::App` method;
  - `run_with`, `check_url` and `apply_style`.

  Its own binary is `ViewerApp` with M0's bar, and M0's tests still pass.
- **`vision-console`** (library and a thin `main.rs`):
  - `input.rs` (`JogInput`): megatron's rules.
  - `bridge.rs` (`Bridge`, `Inbox`, `Publisher`): the I/O thread.
  - `panels.rs`: a top bar with STOP ALL, and a side panel with the held key, the jog state, the heartbeat count and
    the last 50 events.
  - `app.rs` (`Console`, which implements `Around`): a recorder worker that logs what would be sent.
- **Decision 0006**, `proposed`.
- **Plan updates** in M1-operator-console.md: §2, §5.4, §5.7, §6 row 2 and §10, as planned.
- **Other docs:** [M1-steps/README.md](README.md) (the index and handover), an AGENTS.md row for `vision-console`,
  and the M0 handover's stale "not pushed" line.

**Different from the plan, and why:**
- **`Around` has no `title()`.** The window title is `run_with`'s `app_name` argument.
- **tokio uses `rt`, not `rt-multi-thread`.** The bridge runs a current-thread runtime on its own thread; nothing needs
  more (decision 0006).
- **Text focus comes from `Context::egui_wants_keyboard_input`.** That is egui 0.37's name for it.
- **New: `vision_viewer::apply_style`.** Rerun builds egui without `default_fonts`, so the panel tests panicked with no
  glyphs. They now install `re_ui`'s style first, as Rerun's own UI tests do. Turning on egui's `default_fonts` would
  have built another copy of the viewer stack.
- **New: `JogInput::stop_all`.** While reviewing `app.rs` I found that the STOP ALL button sent the STOP but left the
  console's jog open, so heartbeats would have continued. Esc and the button now both close it and keep the key
  latched, with a test.
- **The repaint test checks what egui guarantees.** egui merges repaint requests while one is pending and calls the
  callback only when the requested delay goes down. So the test doesn't count one callback per update. It checks
  that, after frames have cleared every pending repaint, the next update leaves one pending.
- **The hook-order test for `ViewerApp` isn't written.** A `re_viewer::App` needs an `eframe::CreationContext`, which
  only eframe's window creates. The order is visible in `ViewerApp`'s code and is part of the hand check below.
- **Two test bugs found while building.** A test that holds the worker paused deadlocked when the bridge dropped first,
  because the drop waits for the worker. Paused bridges now sit in a struct that drops the go signal first, even when
  the test panics. Decision 0006 records that dropping the bridge waits for the worker.

**Verification:**
- **`vision-console` tests:**

  | File | Tests |
  |---|---:|
  | `input.rs` | 20 |
  | `bridge.rs` | 5 |
  | `panels.rs` | 4 |
  | `args.rs` | 3 |

  `vision-viewer`'s tests pass unchanged.
- **Mutations:** each one, applied by hand, turns tests red.

  | Mutation | Failing tests |
  |---|---|
  | `take` leaves the jog keys in the events | `jog_keys_and_esc_are_taken_and_everything_else_is_left` |
  | The repeat check removed | `a_repeat_is_ignored` |
  | The stall bound at 2.5 s | `a_stalled_frame_loop_ends_the_jog_and_keeps_the_key_latched` |
  | STOP sent through the command queue | `a_stop_is_taken_before_every_queued_command`, `a_full_queue_refuses_the_command_and_a_stop_still_goes` |
  | `stop_all` doing nothing | the STOP ALL button test and both Esc tests |

- **Start-up:** the gate-built `target/debug/vision-console` ran for 10 s with no Rerun server, and its log had no
  panic and no error (2026-12-09). The window itself is part of your hand check.
- **Gate:** `cargo xtask check` green: 492 tests (460 in M0, plus 32), in 5 min 41 s warm.
- **Disk:** `target/` is 21 GB. The narrow `-p vision-console -p vision-viewer` runs built their own copy of the viewer
  stack (6 GB) next to the gate's.

**For you, by hand** (not run, and not a hardware check):
1. Run `cargo run -p vision-console`.
2. Hold →. The side panel should show "Held: X+", "Jog: open", and the heartbeats counting up.
3. Release →. The jog should close, with `JogEnd(Released)` in the events.
4. Click another app while holding →. Expect `FocusLost`.
5. Minimise while holding → (macOS). Expect `FocusLost`.
6. Check that the viewer doesn't move its camera or selection on the arrow keys.
7. Press Esc, or click STOP ALL. Expect "would send STOP: StopAll".

Without a Rerun server the viewer shows its connection error, and the panels still work.
