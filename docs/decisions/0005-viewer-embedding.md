# 0005: The viewer embeds `re_viewer::App` in Vision's own egui app

**Status:** accepted 2026-12-08
**Related:** [M0 §5.8](../milestones/M0-foundations.md#58-vision-viewer),
[M0 step 16](../milestones/M0-steps/16-viewer.md), [0002](0002-egui-console-with-embedded-viewer.md) (the console
this makes possible)

## Context

Vision needs Rerun's viewer at exactly the SDK's version (`=0.43.2`), without a separate `rerun` install. The M1
console needs that viewer inside its own window, with Vision's panels around it (0002). §5.8 gave two options and a
half-day spike to choose between them.

Read in the registry sources of `re_viewer` 0.43.2, and built in step 16:
- **`re_viewer::App` is public.**
  - `App::new(MainThreadToken, BuildInfo, AppEnvironment, StartupOptions, &eframe::CreationContext,
    Option<ConnectionRegistryHandle>, AsyncRuntimeHandle)` builds one inside an eframe app creator.
  - `App::open_url_or_file(&str)` opens an `.rrd` or a `rerun+http://…/proxy` URL.
  - `App` implements `eframe::App` (`logic`, `ui`, `save`, `clear_color`, `persist_egui_memory`).
  - `re_viewer::run_native_app(MainThreadToken, AppCreator, Option<&str>)` runs the eframe window.
  - This is how Rerun's own `native_viewer::show` and CLI entry point build the viewer.
- **egui and eframe 0.37.0** are `re_viewer`'s, re-exported as `re_viewer::external::{egui, eframe}`. Using the
  re-exports keeps Vision on exactly the viewer's versions without pinning them twice.
- **Default features off:** no analytics, audio or map view. Nothing phones home.
- **Build cost** on the 8 GB dev Mac, 4 jobs, debug, on top of the already-built SDK: 350 s, with a largest single
  process of 1.84 GB resident.

## Options

- **A. Embed `re_viewer::App`** in Vision's eframe app (`ViewerApp`). It forwards every `eframe::App` method and
  draws its own panels around the viewer: in M0 a one-line bar, in M1 the console. One window, one process, and the
  viewer is a library Vision controls.
- **B. Rerun's CLI entry point** (`rerun` with `run` and `native_viewer`) with fixed arguments. Simpler, but the
  console would be a second window beside a viewer it can't reach into.

## Decision

**A.** `crates/vision-viewer` is a small library and a thin binary.
- **`vision-viewer [<recording.rrd> | --connect <rerun+http(s)://…>]`:** with no argument it connects to
  telemetry's local server, `rerun+http://127.0.0.1:9876/proxy`.
- **Arguments are checked before any window opens.** A wrong one exits 2 with a sentence saying what to pass.
- **The blueprint comes with the recording:** telemetry sends it (step 15), so the viewer needs no `.rbl`.
- **The viewer only reads Rerun data.** It never opens a robot connection, and it connects only to the server it is
  given.

## Consequences

- **The M1 console** builds on `ViewerApp`: its panels go where the bar is, around `re_viewer::App::ui`.
- **Upgrading Rerun** means re-checking these signatures. They are not a stable API: `App::new`'s arguments, and
  egui's `Panel::show_inside` being renamed `show` in 0.37, both show it.
- **The workspace builds the viewer** in every `cargo xtask check`. That costs the first build once per toolchain or
  Rerun change (about 6 minutes on the dev Mac). An editor that runs `cargo check` on the workspace holds the build
  lock for as long.
- **Reopen if:**
  - a Rerun upgrade removes `App::new` or its `eframe::App` implementation;
  - the console needs something only the CLI entry point does (option B);
  - building the viewer in every gate becomes too slow, in which case move it out of the default members.
