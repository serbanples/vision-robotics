# 0006: The console's input, I/O bridge and embedding

**Status:** proposed
**Related:** [M1 §5.7](../milestones/M1-operator-console.md#57-console-vision-console-egui),
[M1 step 1](../milestones/M1-steps/01-console-spike.md), [0005](0005-viewer-embedding.md) (the embedding this builds
on), [0002](0002-egui-console-with-embedded-viewer.md)

## Context

M1's console (§5.7) puts Vision's panels around Rerun's viewer, in one egui window and one process, and turns held
keys into jogs. Before any console feature is built, the spike (§6 row 1) had to answer:
- can jog keys be taken from egui's input before the viewer's shortcuts see them;
- does egui report key-up, focus loss and minimising, as megatron's jog rules need;
- how a tokio gRPC client runs beside egui's frame loop, with a STOP that never queues;
- how the console's panels are tested without a window.

Read in the registry sources of `eframe`, `egui`, `egui-winit` and `egui_kittest` 0.37.0 and `re_viewer` 0.43.2, and
built and tested in step 1:
- **`eframe::App::raw_input_hook(&mut self, &Context, &mut RawInput)`** runs before `logic` and `ui`.
  `re_viewer::App` doesn't override it. Events removed there reach neither egui's widgets nor the viewer.
- **Keys:** `Event::Key { key, pressed, repeat, modifiers, .. }`. Key-up arrives as `pressed: false`; repeats and
  modifiers are visible on every event.
- **Focus:** `Event::WindowFocused(bool)` and `RawInput.focused`.
- **Minimise:** `ViewportInfo.minimized` exists, but egui-winit 0.37 reads it only when the window is created and
  never updates it on macOS (egui issue 3494).
- **Repaints:** `Context::request_repaint` may be called from any thread. While a repaint is pending, egui merges
  further requests and calls the repaint callback only when the requested delay goes down. The bridge's test checks
  that an update after a frame leaves a repaint pending, not that every update calls the callback.
- **Fonts:** Rerun builds egui without `default_fonts`. `re_viewer::App` installs `re_ui`'s fonts and style at start.
  A UI drawn without the viewer (a test harness) must call `re_ui::apply_style_and_install_loaders` first, as Rerun's
  own UI tests do. Turning on egui's `default_fonts` instead would build a second copy of the viewer stack.
- **`egui_kittest` 0.37.0** is already in the lockfile through Rerun, with egui's default features off. It adds no
  feature to egui. `Harness::builder().with_context_setup(..).build_ui(..)` draws the console's panels, and
  `get_by_label(..).click()` drives them.
- **`re_viewer::App` can't be built in a test:** `App::new` needs an `eframe::CreationContext`, which only eframe's
  window creates.

## Options

**Taking the jog keys:**
- **A. In `raw_input_hook`,** before egui and the viewer run. The keys never reach them.
- **B. Remap the jog keys** to keys the viewer doesn't use. Breaks megatron's layout, which operators know.

**Minimise on macOS:**
- **A. Focus loss and the frame-loop stall:** minimising takes the focus away, and eframe stops calling `ui` for a
  hidden window, so the heartbeats stop and the console ends the jog after 250 ms without frames.
- **B. Patch egui-winit** to report it. A fork of a pinned dependency, against the exact-pin rule.

**The I/O bridge:**
- **A. A current-thread tokio runtime on its own thread,** with a bounded command channel, a separate STOP channel
  taken first, and a latest-value state channel.
- **B. A multi-thread runtime.** Nothing in the console needs more than one I/O thread; it adds threads on an 8 GB
  machine for no gain.

## Decision

**A in all three.**

**`vision-viewer` holds every viewer call** (the one module §5.7 asks for). It exports `egui` and `eframe` (Rerun's
re-exports), `trait Around` (an app's `raw_input_hook`, `logic` and `panels`), `ViewerApp<A: Around>`, which calls
`A`'s hooks before forwarding each `eframe::App` method to `re_viewer::App`, `run_with`, and `apply_style`. Its own
binary is `ViewerApp` with M0's one-line bar.

**The jog input rules** (`vision-console/src/input.rs`, plain Rust with time passed in), megatron's
`useJogControls.ts`:

| Rule | Enforced by |
|---|---|
| ←/→, ↓/↑, PageDown/PageUp jog X, Y, Z; a held key is the deadman | `jog_key`, `JogInput::take` |
| Esc is STOP ALL, also with a text field focused | `take` (Esc is always taken) |
| Ignored: repeat; Alt, Ctrl or Command; text focus; a second key while one is held | `take` |
| Jog keys and Esc never reach the viewer | `take` removes them from `RawInput.events` in `raw_input_hook` |
| Released by: key-up of any jog key, focus loss (event or flag), minimise (where reported), pointer release or leaving, a change of arm or speed | `take`, `JogInput::release` |
| Heartbeat every 80 ms, from the frame loop; a frame every 40 ms while jogging | `JogInput::frame`, `repaint_after` |
| No frame for more than 250 ms ends the jog (`Stalled`) | `frame` |
| After a stop the key didn't cause (Esc, stall), the press stays latched until released | `take`, `frame` |

The core's 250 ms watchdog (step 4) stays the safety net: the console's own stall rule only keeps it from sending a
late heartbeat into a jog the core has already ended.

**The bridge** (`vision-console/src/bridge.rs`): commands through a bounded queue of 8, where a full queue is an
error the caller sees (`BridgeError::Full`); STOP through an unbounded channel that the worker's `biased` `select!`
takes first; state through `tokio::sync::watch`, each update followed by `request_repaint`. The worker is an async
function passed in: a local recorder in step 1, the gRPC client from step 6.

## Consequences

- **Steps 6 and 8** replace the recorder with the gRPC client, and the side panel with §5.7's layout. The input rules
  and the bridge don't change.
- **Not testable automatically,** so checked by hand (step 1's Results record it):
  - `ViewerApp` calling `A::raw_input_hook` before the viewer's (no `re_viewer::App` in a test);
  - the real window's key-up, focus loss and minimise events on macOS;
  - the viewer not reacting to the arrow keys.
- **Dropping the bridge waits for the worker.** A worker that never returns would block the console's exit; the gRPC
  worker must return when its inbox closes (step 6 tests it).
- **A Rerun upgrade** touches `vision-viewer` only, and re-checks: `raw_input_hook` still not overridden by
  `re_viewer::App`, `ViewportInfo.minimized` on macOS, and `re_ui`'s style function.
- **Reopen** if egui starts reporting minimise on macOS (then `Hidden` covers it directly), or if operators need the
  arrow keys in the viewer.
