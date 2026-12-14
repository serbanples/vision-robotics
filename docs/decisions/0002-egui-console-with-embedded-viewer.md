# 0002: egui console with the Rerun viewer embedded

**Status:** accepted 2026-12-03
**Related:** [VISION.md](../VISION.md) (decisions: operator UI; risks 1, 3 and 4),
[M1 plan](../milestones/M1-operator-console.md) (§5.7 console), [M0 plan](../milestones/M0-foundations.md)
(§5.8 `vision-viewer`)

## Context

- The operator console needs:
  - an arm list showing each arm's backend, source, freshness and armed state;
  - a jog pad with a held-key deadman, so it must see key-down, key-up and loss of window focus;
  - move forms, saved poses, an event timeline, and a STOP that is always visible.
  It talks to `vision-core` over gRPC, so it also works from a second machine.
- The simulation (the station, the arms, ghost targets, collisions) and all telemetry are rendered by Rerun. Rerun's
  viewer (`re_viewer`) is built on egui and wgpu: its 3D views are Rerun's own wgpu renderer, drawn inside egui
  panels. Its API changes between Rerun versions, so Vision pins one exact version (VISION.md risk 3).
- Rerun 0.43.2, the pinned version, ships an example, `extend_viewer_ui`: an eframe app that holds a `re_viewer::App`,
  draws its own egui side panel, and gives the rest of the window to the viewer. The viewer receives data over Rerun's
  gRPC stream. Its README calls it "really basic", and says nothing about the stability of the `re_viewer` API.
- The dev Mac has 8 GB of memory, and `re_viewer` is a large build (risk 4).
- Electron, megatron's stack, is out of scope.
- On 2026-12-03 the user first accepted a GPUI console on one condition: **it must not affect the simulation
  rendering.** The user then chose egui, so that the console and the simulation share **one window**.

## Options

**(a) Controls as a custom view inside Rerun's viewer** (Rerun's `custom_view` example adds view classes).
- For: one window, and nothing outside the viewer.
- Against: the controls would be part of the viewer's layout, so a layout change could hide the STOP button. They
  would also depend on the viewer's internals more deeply than any other option.

**(b) An egui console that embeds the viewer,** as in `extend_viewer_ui`: Vision's own eframe app draws the controls
in its own panels, and the viewer fills the rest of the window.
- For: one window and one UI framework. The simulation is rendered by Rerun's viewer exactly as Rerun renders it. The
  controls are Vision's own panels, outside the viewer's layout, so STOP is always visible. Rerun shows this pattern at
  the pinned version.
- Against: the console depends on `re_viewer`'s API, which may change with each Rerun upgrade. It is one process, so if
  the viewer stalls, the controls stall too. Console builds link the whole viewer.

**(c) A GPUI console, with the viewer in a separate window** (the first choice, reviewed above).
- For: the console doesn't depend on Rerun's API, and the viewer can fail without affecting the controls.
- Against: two windows and two UI frameworks (GPUI, plus egui inside the viewer). A 3D view inside the console would
  need a young interop crate. GPUI 0.2 and gpui-component are young, and their APIs change.

**(d) A web UI** (Tauri).
- Against: the console's front end would be JavaScript, while Vision is Rust everywhere.

## Decision

**(b): the console is an egui app (`eframe`) that embeds Rerun's viewer, in one window.** The simulation is rendered
only by Rerun's viewer, exactly as before, so the user's condition still holds. The controls live in Vision's own
panels around it.

## Consequences

- `vision-console` holds a `re_viewer::App`. Each frame it draws its own panels (a top bar with STOP ALL, the station
  list and arm panel, the event timeline) and gives the rest of the window to the viewer. The viewer follows the core's
  Rerun stream.
- `egui` and `eframe` are pinned to the exact versions `re_viewer` 0.43.2 uses. They move only when Rerun moves.
- **A stalled frame loop must stop motion.** Jog heartbeats are driven by the UI's frame loop. While a jog key is held,
  the console asks for a new frame at least every 40 ms, and a heartbeat goes out only if a frame saw the key held
  within the last 80 ms. If the viewer (or anything else) freezes the frame loop, the heartbeats stop and the core ends
  the jog within 250 ms (invariant 4). STOP and the watchdog live in the core and don't depend on the console. On a
  real arm, the hardware e-stop remains (M3).
- The console takes its jog keys out of egui's input before the viewer runs each frame, so the viewer's own shortcuts
  never see them.
- `vision-viewer` (M0 step 16) stays: it is the standalone viewer for `.rrd` files and the M0 demo. Its option A
  wraps `re_viewer::App` in exactly this way, so step 16 also records the embedding API the console will use.
- M1 drops the 3D-in-GPUI spike. Its first step is a console spike that confirms the embedding, key-up and focus-loss
  handling, jog keys versus the viewer's shortcuts, and the test harness (decision 0006). Rerun's LAN exposure stays
  decision 0007.
- **Fallback:** if embedding fails (step 16 has to fall back to option B, or M1's spike finds a blocker), the egui
  console runs beside the standalone `vision-viewer` in its own window, under a new record.
- **Reopen if** Rerun stops supporting a wrapped viewer, or keeping up with its API costs more than a second window
  would.
