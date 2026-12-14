# M0 · Step 16: `vision-viewer` spike, and decision 0005

**Status:** planned 2026-12-07 and built without waiting for approval, as you asked during step 15. Review it with
the Results.
**Milestone plan:** [M0 §6, row 16](../M0-foundations.md#6-work-breakdown), [§5.8](../M0-foundations.md#58-vision-viewer),
[§9](../M0-foundations.md#9-risks-and-spikes) (timebox 0.5 day), [decision 0002](../../decisions/0002-egui-console-with-embedded-viewer.md),
and the carry-overs in the [step index](README.md).

## Goal

A `vision-viewer` binary that shows Vision's recordings with Rerun's viewer at exactly the SDK's version, and decision
0005 recording how it embeds the viewer. Done when:
- **Opens:** the viewer opens an `.rrd`, or connects to a local gRPC server, and shows the recording with the
  blueprint the recording carries.
- **Decision 0005:** written, naming the embedding API the M1 console will use.

§6 row 16's "opens the demo `.rrd`" needs step 17's demo. This step opens step 15's test recording, and step 17
re-checks it with the demo.

## What reading `re_viewer` 0.43.2 found (before any code)

Read in the registry sources of `re_viewer`, `re_build_info` and `eframe` 0.37.
- **Option A works on paper:**
  - `re_viewer::App` is public. `App::new(MainThreadToken, BuildInfo, AppEnvironment, StartupOptions,
    &CreationContext, Option<ConnectionRegistryHandle>, AsyncRuntimeHandle)` builds one inside an eframe creator.
  - `App::open_url_or_file(&str)` opens an `.rrd` path or a `rerun+http://…/proxy` URL.
  - `App` implements `eframe::App` (`logic`, `ui`, `save`, `clear_color`, `persist_egui_memory`), so an outer eframe
    app can hold it and draw its own egui panels around it. That is decision 0002's console.
  - `re_viewer::run_native_app(MainThreadToken, AppCreator, Option<&str>)` runs an eframe window on the main thread.
- **Versions:** `re_viewer =0.43.2` uses `eframe`/`egui` 0.37.0. Vision pins those exactly too, since the embedding
  passes egui types across the boundary.
- **Features:** `re_viewer`'s defaults add analytics, audio and a map view. Vision turns defaults off: no analytics
  (nothing phones home), no audio, no maps.
- **The cost** is the build: `re_viewer` pulls in wgpu, egui and Rerun's whole viewer stack. §9 accepts that on the
  8 GB Mac with 4 jobs. The step measures the build time and peak memory.

## Design

**Crate `crates/vision-viewer`:** a small library and a thin `main.rs` (AGENTS.md: binaries are testable libraries).
- **Dependencies:**
  - `re_viewer = { version = "=0.43.2", default-features = false }`;
  - `eframe = "=0.37.0"` (no default features beyond what `re_viewer` needs);
  - `re_build_info =0.43.2`, `re_log =0.43.2`, `anyhow`, `thiserror`.
- **`Target`:** what to open. `Target::File(PathBuf)` or `Target::Connect(String)`.
- **`parse_args(&[String]) -> Result<Target, ArgsError>`:**
  - no argument: connect to `rerun+http://127.0.0.1:9876/proxy` (telemetry's default server);
  - a path ending in `.rrd`: open it, after checking it exists;
  - `--connect <url>`: connect, only to `rerun+http://` or `rerun+https://` URLs.
  - Anything else is refused with a sentence that says what to pass.
- **`ViewerApp`:** an eframe app holding `re_viewer::App`.
  - It forwards every `eframe::App` method, and draws a one-line top bar: "Vision · <what is open>".
  - This is the console's skeleton: M1 adds panels in the same place.
- **`run(Target) -> anyhow::Result<()>`:** builds the app with `App::new` and opens the target with
  `open_url_or_file`, inside `run_native_app`.
- **Invariants:** the viewer only reads Rerun data. It never opens a robot connection (invariant 1), and it connects
  nowhere on startup except the local Rerun server it was given (invariant 7).

**Option B** (fallback, §5.8): `rerun` with `run` and `native_viewer`, calling its CLI entry point. Used only if option
A doesn't build or doesn't show the recording.

**Decision 0005** (`docs/decisions/0005-viewer-embedding.md`, `proposed`):
- the option chosen;
- the API it relies on, and what the console does with it;
- the measured build cost;
- what reopens it.

## Tests

**`tests/args.rs`:**
- **Defaults:** no arguments connect to the local server.
- **Files:** an existing `.rrd` opens. A missing `.rrd` and a non-`.rrd` file are refused, each naming the path.
- **URLs:** `--connect` takes a `rerun+http(s)://` URL. `http://…`, a bare host and a missing URL are refused.
- **Extra arguments** are refused.

**`tests/startup.rs`:**
- with `cargo run -p vision-viewer -- <missing.rrd>`, the binary exits 2 with the refusal on stderr, before any window
  opens. The binary path comes from `CARGO_BIN_EXE_vision-viewer`.

**By hand:** the window itself can't be checked by an automated test without a display. The window check is done by
hand: launch the binary on step 15's test recording, take a screenshot, and check that the window shows:
- the station;
- the arms' meshes;
- the "Station" and "Collision proxies" tabs;
- the per-arm plots and the events.

It is recorded in Results with the date, and it isn't a hardware check.

**Hand checks** (mutations):
- `parse_args` accepting an `http://` URL;
- the default not being the local server.

## Done when

- [x] `vision-viewer` builds in the workspace. The build time and peak memory are measured.
- [x] The window shows the recording with its blueprint (checked by hand by you, 2026-12-08: see Results).
- [x] Decision 0005 is written (`proposed`); `cargo xtask check` is green; Results filled in; one commit on `m0`.

## Not in this step

- The demo recording (step 17), and the M1 console's panels.

## Results

Built 2026-12-07 with option A.

**What was built:**
- **`crates/vision-viewer`:**
  - `parse_args`, `Target`, `ArgsError`;
  - `ViewerApp`, which holds `re_viewer::App` and forwards every `eframe::App` method, under a one-line "Vision" bar;
  - `run`;
  - a thin `main.rs` that exits 2 on bad arguments.
- **Decision 0005** (`proposed`), linked from the decisions index.

**Measured:**

| What | Result |
|---|---|
| First build of `vision-viewer` (debug, 4 jobs, Rerun's SDK already built) | 350 s wall, 865 s user CPU |
| Largest process during that build | 1.84 GB resident (`/usr/bin/time -l`) |
| The binary | 744 MB (debug) |
| The viewer on `runs/demo/station.rrd` (step 17) | ran with no errors on stderr; 350 MB resident and 144% CPU after 21 s, loading |

- **Tests:** `args.rs` 4 and `startup.rs` 1, all passing.

**Hand checks:** see the table at the end of step 17's Results. One run covered both steps.

**The window check** was done by you on 2026-12-08, on step 17's demo (`runs/demo/station.rrd`): you confirmed the
window is as expected. That closes it, and §8's viewer box. How it got there:
- The viewer was launched on step 17's demo recording, and a screenshot was taken with `screencapture` after the
  process had been running for 15 s.
- The screenshot shows only the desktop. The terminal that ran it can't capture other apps' windows (most likely it
  lacks macOS's Screen Recording permission), so whether the window shows the station, the arms, the tabs and the
  plots couldn't be checked.
- **To close it:** run `cargo run -p vision-viewer -- runs/demo/station.rrd` (after `cargo xtask demo-rrd`) and check
  that the window shows:
  - the station;
  - 5 arms with meshes;
  - the "Station" and "Collision proxies" tabs;
  - the per-arm joint plots and the events;
  - the jog trails.

  That is what you checked.

**Differs from the plan:**
- **eframe and egui** come through `re_viewer::external`, not a second pin. It is the same crate at the same version,
  with no chance of drifting.
- **egui 0.37 renamed `Panel::show_inside` to `show`.** The first build warned, and the code uses `show`.
- **The linker warns** that `__eh_frame` is over 16 MB, so the compact unwind table can't encode it. That only
  affects how fast panics unwind; it is a warning, not an error.
- **Building the viewer in the workspace has a cost:**
  - the gate compiles it. Different `-p` selections resolve different feature sets, so `cargo test -p vision-viewer
    -p xtask` rebuilt the viewer stack once more, in 14 min wall (mostly lock waits and compiling);
  - an editor running `cargo check` on the workspace holds the build lock while it builds the viewer.

  Decision 0005 says when to move the viewer out of the default members.
