# M0 · Step 15: `vision-telemetry`: sinks, entity paths, the robot visual model, the blueprint

**Status:** planned and built 2026-12-07 without waiting for approval: you asked to "plan and implement". Review it
with the Results.
**Milestone plan:** [M0 §6, row 15](../M0-foundations.md#6-work-breakdown), [§5.7](../M0-foundations.md#57-vision-telemetry),
and the carry-overs in the [step index](README.md).

## Goal

A library that every later process uses to send robot data to Rerun. Done when:
- **Sinks:** one `RecordingStream` writes an `.rrd` and serves gRPC, as §5.7 says.
- **Entity paths:** each source (measured, simulated, commanded, planned, estimated) has its own paths, decided by the
  sample's type (invariant 3).
- **Robot visual model:** Menagerie's visual meshes, drawn on the station's nominal DH frames through the same
  body-to-frame offsets as the link proxies, so meshes and proxies agree.
- **Blueprint:** built with the SDK's Rust API.
- **Test:** an `.rrd` is written, read back with the SDK's decoder, and its entity paths, static assets and blueprint
  are checked (§6 row 15).

## What reading Rerun 0.43.2 found (before any code)

Read in the registry sources of `re_sdk`, `re_sdk_types`, `re_grpc_server`, `re_log_encoding`, `re_view_spatial` and
`re_renderer` 0.43.2.
- **Sinks:** `RecordingStreamBuilder::set_sinks(impl IntoMultiSink)` takes a tuple. `GrpcServerSink::new(bind, port,
  ServerOptions)` and `FileSink` (re-exported as `rerun::sink::FileSink`) exist, as §5.7 says.
- **The memory limit:** `ServerOptions::default()` limits the server to 1 GiB, not 25% of RAM. The 25% is
  `serve_grpc`'s default. Vision sets `MemoryLimit::from_fraction_of_total(0.25)` explicitly.
- **Blueprint:** `re_sdk::blueprint` has a Rust API (`Blueprint`, `Horizontal`, `Vertical`, `Tabs`,
  `Spatial3DView`, `TimeSeriesView`, `TextLogView`, contents queries). This settles §5.7's day-1 question: no saved
  `.rbl`. The blueprint reaches every sink, so the `.rrd` holds it too.
- **Hiding entities:** per-entity visibility needs visualizer overrides, which are awkward. Instead the main 3D view's
  contents leave out `world/**/proxies/**`, and a second tab shows everything with the proxies. Toggling is switching
  tabs.
- **Meshes, the finding that changes the design:**
  - Menagerie's visual OBJs are large: 30 MB of text per UR5e and 32 MB per UR10e (20 files each). They have 121,783
    and 129,619 triangles, with every corner its own vertex (358,618 and 384,950).
  - `Asset3D` would store each arm's 30 MB again for every source drawn, and the OBJ importer ignores `.mtl` files
    anyway.
  - So Vision parses the OBJs itself and logs `Mesh3D`. Corners with identical positions are welded (63,861 and
    67,180 vertices), with area-weighted vertex normals. The viewer needs normals: `re_view_spatial`'s mesh loader
    fills missing ones with zero (`TODO: Calculate normals`).
  - Estimated size: about 2.2 MB per UR5e (positions, normals, indices), against 30 MB. The test measures the real
    `.rrd`.
  - The cost: smooth normals across the CAD's hard edges. That is acceptable for a twin view, and step 16 looks at it.
- **Translucency:** the mesh renderer draws a mesh with a translucent albedo in its transparent phase. That makes the
  commanded and planned "ghosts".
- **Reading back:** `re_log_encoding::DecoderApp::decode_lazy` yields `LogMsg`s, and `re_chunk::Chunk::from_arrow_msg`
  gives each chunk's entity path, whether it is static, and its components. Both are already in Rerun's dependency tree
  at 0.43.2, pinned exactly as dev-dependencies.

## Design

### Crate `crates/vision-telemetry`

- **Dependencies:**
  - `rerun = { version = "=0.43.2", default-features = false, features = ["sdk", "glam", "server"] }`;
  - `vision-types`, `vision-mjcf`, `vision-station`, `ur-kinematics`, `thiserror`.
- **Dev-dependencies:** `re_log_encoding` (decoder), `re_chunk`, `re_log_types` (all `=0.43.2`), `tempfile`.

### `Telemetry` (`src/telemetry.rs`)

- **`TelemetryConfig { session: SessionId, rrd: Option<PathBuf>, grpc: Option<GrpcConfig> }`:**
  - `GrpcConfig { bind: String, port: u16 }` defaults to `127.0.0.1:9876`;
  - `TelemetryConfig::new(session, runs_dir)` puts the `.rrd` at `runs/<session>/session.rrd`.
- **`Telemetry::start(cfg) -> Result<Telemetry, TelemetryError>`:**
  - builds the stream with `set_sinks((GrpcServerSink, FileSink))`, or with one of them;
  - the server's memory limit is 25% of RAM;
  - no sink at all is an error.
  - Telemetry never opens a robot connection: it only receives samples.
- **Time:** every sample sets `session_time` (its `t_mono`, as a duration) and `log_time` (its `t_wall`) before it is
  logged.
- **Decimation:** robot transforms and plots are logged at most once per 20 ms (50 Hz) per (arm, source), by the
  sample's `t_mono`.
  - A sample older than the last one logged for its (arm, source) is dropped and counted.
  - Events are never decimated.

### Entity paths (`src/paths.rs`)

Pure functions, the only place paths are spelled. Ids are path-safe by construction (step 5). Two changes from §5.7's
table, both because of invariant 3:
- **The TCP trail and TCP speed get a source.** §5.7 has `world/arms/{arm}/tcp_trail` and `plots/{arm}/tcp_speed`,
  which would mix sources on one path. They become `world/arms/{arm}/{source}/tcp_trail` and
  `plots/{arm}/tcp_speed/{source}`.
- **Arm proxies are grouped by DH frame.** `world/arms/{arm}/proxies/link_{k}` carries the frame's transform, and each
  capsule or attachment box is a static child of it.

| Path | What | When |
|---|---|---|
| `world/station` | `station.glb` as `Asset3D` | static |
| `world/station/proxies/{shape}` | equipment boxes, `Boxes3D` | static |
| `world/objects/{object}` | object boxes, `Boxes3D` | static in M0 |
| `world/arms/{arm}` | `T_world_base`, `Transform3D` | static |
| `world/arms/{arm}/{source}/{body}` | body pose in the base frame: nominal DH frame `k` × the body's offset | per sample, 50 Hz |
| `world/arms/{arm}/{source}/{body}/{geom}` | the welded mesh (`Mesh3D`) and its pose in the body (`Transform3D`) | static, logged at the source's first sample |
| `world/arms/{arm}/{source}/tcp` | flange × tool, `Transform3D` and `TransformAxes3D` | per sample |
| `world/arms/{arm}/{source}/tcp_trail` | the last 200 TCP positions, `LineStrips3D` | per sample |
| `world/arms/{arm}/proxies/link_{k}` | DH frame `k` at the collision-checked pose | per collision state |
| `world/arms/{arm}/proxies/link_{k}/{shape}` | link capsule (`Capsules3D`) or attachment box (`Boxes3D`) | static |
| `world/arms/{arm}/shield/workspace` | workspace box in the base frame | static |
| `world/collisions` | colliding shapes redrawn red, in world coordinates; cleared when none | per collision state |
| `plots/{arm}/q/{j}/{source}` | joint angle in degrees, `Scalars` | per sample |
| `plots/{arm}/tcp_speed/{source}` | m/s, from consecutive logged TCPs | per sample |
| `plots/{arm}/loop_period_us` | | per call |
| `events/{arm}`, `events/shield/{arm}`, `events/session` | `TextLog` with level | immediately |

- **Bodies:** `base`, `shoulder`, `upper-arm`, `forearm`, `wrist-1`, `wrist-2`, `wrist-3` (the short names of
  `proxies::BODIES`).
- **Geoms:** each geom's mesh name (`base_0`, `forearm_2`, …).
- **Sources:** `Source::as_str()`.
- **Colours:** each geom's material colour. Commanded, planned and estimated meshes get alpha 0.35 (ghosts); measured
  and simulated are opaque.

### The visual model (`src/visual.rs`)

- **`VisualModel::load(model: ArmModel, menagerie_dir) -> Result<VisualModel, TelemetryError>`:**
  - reads the MJCF with `vision-mjcf`;
  - gets every body's offset from its DH frame;
  - parses and welds each visual geom's OBJ.
  - Loaded once per arm model and shared by every arm of that model.
- **Offsets:** `vision_station::proxies::body_offsets(model, dh) -> [DAffine3; 7]`, which this step makes public.
  - It is the same function and rigidity check the proxies use, plus frame 0 for `base`.
  - Meshes and proxies therefore move together by construction.
- **`Mesh`:**
  - `positions: Vec<[f32; 3]>`, `normals: Vec<[f32; 3]>`, `triangles: Vec<[u32; 3]>`;
  - welded by exact position, which keeps the mesh scale;
  - normals are area-weighted and unit length.
  - Faces must be triangles. Anything else, or an index out of range, is refused with file and line.
- **Missing Menagerie:** an error that names `cargo xtask assets fetch`.

### Collision state (`log_collisions`)

- **`log_collisions(&Station, &[Joints], &ShapeSet, &[CollisionPair], SessionTime)`** logs each arm's
  `proxies/link_{k}` transforms for the checked joints.
- It redraws each colliding pair's two shapes in red at `world/collisions`, and clears that path when there are none.
- The caller passes exactly what the collision check used, so what is drawn is what was checked.

### Blueprint (`src/blueprint.rs`)

`blueprint(&StationDef) -> Blueprint`:
- a horizontal split with a `Tabs` of two 3D views:
  - "Station": `+ world/**`, `- world/**/proxies/**`;
  - "Collision proxies": `+ world/**`;
- beside it, a vertical stack:
  - one time series per arm (`plots/{arm}/**`);
  - one text log (`events/**`).
- The selection panel is expanded. `Telemetry::start` sends it with `make_active` and `make_default`.

## Files

- `crates/vision-telemetry/{Cargo.toml, src/{lib.rs, error.rs, telemetry.rs, paths.rs, visual.rs, blueprint.rs}}`.
- `crates/vision-telemetry/tests/{paths.rs, visual.rs, rrd.rs, grpc.rs, common/mod.rs}`.
- `crates/vision-station/src/proxies.rs`: `body_offsets` public (frame 0 added), used by `menagerie_capsules`.
- Docs: M0 §5.7 (the path changes, `Mesh3D`, the memory-limit default), this file's Results, the step index, memory.

## Tests (each rule has a case that fails without it)

**`paths.rs`:**
- every path in the table, spelled exactly;
- for each pair of sources, every per-source path differs;
- a path built from each station id parses as an entity path without escaping.

**`visual.rs`:**
- **Weld:** keeps every triangle, with the same corner positions as the OBJ (121,783 UR5e and 129,619 UR10e
  triangles), and has fewer vertices than corners.
- **Normals:** unit length, and pointing out of the mesh (a cube OBJ fixture).
- **Refusals:** a quad face, an out-of-range index and a missing file are each refused, naming the file and line.
- **Placement:** each visual geom placed through nominal DH and the offsets equals the same geom placed by MuJoCo's
  body chain on Menagerie's DH (`vision-mjcf`'s `body_poses`):
  - within 1e-12 m when the offsets are used on Menagerie's DH;
  - within the measured shift (≤ 1.5 mm) on nominal DH;
  - each in its own test.
- **Same offsets as the proxies:** `body_offsets` is what `menagerie_capsules` uses (a capsule rebuilt from the
  offsets equals the committed one).

**`rrd.rs`** (the §6 row 15 test): a session with the committed station, then:
- measured samples at 1 kHz for 1 s on `ur5e-4`, commanded samples on `ur5e-4` and simulated on `ur10e`;
- one collision state with a colliding pair, one without;
- events.

Written to a temp `.rrd`, then decoded:
- **Static assets:** `world/station`'s `Asset3D` blob equals `station.glb`'s bytes; every equipment box and object
  exists, and each logged arm's meshes exist, all static.
- **Per source:** the measured, commanded and simulated paths exist for exactly the arms and sources logged. No
  `planned` path exists, and a commanded sample never lands on a measured path.
- **Decimation:** 1,000 measured samples in 1 s give 50 or 51 transforms per body. A sample older than the last is
  dropped.
- **Time:** both timelines, `session_time` and `log_time`, are on every per-sample chunk.
- **Collisions:** `world/collisions` has red shapes, then a clear.
- **Blueprint:** the `.rrd` holds a blueprint store with both 3D views' queries, and the "Station" view leaves the
  proxies out.
- **Size:** the file's size is printed and recorded in Results.

**`grpc.rs`:**
- with gRPC on a free local port, a TCP connection succeeds while `Telemetry` lives;
- a config with no sink is refused.

**Hand checks** (mutations, mtime-safe):
- decimation off;
- a commanded sample logged on the measured path;
- the weld dropping a triangle;
- meshes placed without the offsets;
- the "Station" view not leaving out the proxies.

## Done when

- [x] `vision-telemetry` is built as above, and the `.rrd` round-trip test passes.
- [x] `cargo xtask check` is green; Results filled in with measured sizes; one commit on `m0`.

## Not in this step

- Opening the viewer and looking at it (step 16), and the demo recording (step 17).
- Streaming camera, mind or plan data (M2, M6).
- Freshness display: telemetry stamps every sample with both clocks, and the console shows ages (M1).

## Results

Built 2026-12-07 as planned. During the build you said to run the remaining M0 steps without waiting for approval.

**What was built:**
- **`crates/vision-telemetry`:**
  - `Telemetry::start` (sinks, the static station, the blueprint);
  - `log_joints::<S>`, `log_collisions`, `log_workspace`, `log_loop_period`, `log_event`;
  - `paths`, `visual::{Mesh, VisualModel}`, `blueprint`.
  - Rerun `=0.43.2` with `sdk`, `glam` and `server` only. Rerun's dependency tree compiled in 1 min 37 s on the 8 GB
    Mac with 4 jobs.
- **`vision_station::proxies::body_offsets`:** public, with frame 0 (`base`). `menagerie_capsules` now uses it, so
  proxies and meshes share one set of offsets.
- **`ur_kinematics::rotation_log`:** guarded against non-finite input. See the first item under "Differs from the plan".

**Measured:**

| What | Result |
|---|---|
| Welded meshes, UR5e | 121,783 triangles; 63,861 vertices from 365,349 corners |
| Welded meshes, UR10e | 129,619 triangles; 67,180 vertices from 388,857 corners |
| Computed normals on the file's side of its own normals | 98.86% (UR5e), 98.84% (UR10e) of corners; the rest are smoothed across hard edges |
| Meshes on Menagerie's DH vs MuJoCo's body chain (200 poses) | 9.2e-16 m (UR5e), 1.2e-15 m (UR10e) |
| The same on nominal DH | 1.478 mm (UR5e), 1.534 mm (UR10e) |
| The test session's `.rrd` | 9.1 MB (station, 2 UR5e drawings and 1 UR10e drawing, 1,065 samples, collisions, events) |
| Decimation | 1,000 samples in 1 s at 1 kHz give 50 logged; one late sample dropped |

- **Tests:** 21 in `vision-telemetry` (paths 3, visual 7, rrd 9, grpc 2), plus 2 in `ur-kinematics/tests/twist.rs`.
- **Gate:** `cargo xtask check` is green with 448 tests.
  - It took 60.8 s warm on the last run, the same as after step 14.
  - Earlier runs took 101–125 s, and one plain `cargo test --workspace` took 13 min 50 s of wall time for 92 s of CPU
    time, sitting idle with no test running. That is cargo waiting for the build directory's lock, probably held by
    the editor's rust-analyzer checking the workspace with the new Rerun dependency. Measure gate times with the editor
    idle (step 18).

**Hand checks.** Each mutation was applied to the source, the tests were run, and the source was restored and touched:

| Mutation | Red tests |
|---|---|
| Decimation off | `transforms_are_decimated_to_50_hz_and_late_samples_dropped`, `each_source_is_drawn_on_its_own_paths_only` |
| A commanded sample logged on the measured path | those two, and `ghosts_are_translucent` |
| The weld dropping a triangle | `the_weld_keeps_every_triangle_and_its_corners`, `the_computed_normals_agree_with_the_files` |
| Meshes placed without the offsets | `meshes_sit_where_mujoco_puts_them_on_menageries_dh`, `on_nominal_dh_meshes_shift_as_the_proxies_do` |
| The "Station" view keeping the proxies | `the_blueprint_is_in_the_rrd` |
| `rotation_log` without its guard | `a_non_finite_matrix_gives_nan_not_a_panic`, but only when glam is built with Rerun's features, as in the gate (`-p ur-kinematics -p vision-telemetry`). With `-p ur-kinematics` alone, glam has no assertions and NaN passes through. |

**Differs from the plan:**
- **Rerun switches on glam's `debug-glam-assert` for the whole workspace.** Cargo unifies features, so in debug builds
  every glam call that requires unit vectors now asserts.
  - The first gate run failed in step 10's `dh_mapping` test: `rotation_log` on a NaN chain panicked in
    `DQuat::from_mat3`, where before it returned NaN.
  - A crate that touches a robot must not panic on input. So `rotation_log` returns NaN for a non-finite matrix, and
    `ur-kinematics/PROVENANCE.md` marks `twist.rs` `changed`, with the reason.
  - No other test tripped an assertion. Later code that feeds glam unchecked input must check finiteness first.
  - Release builds have no assertions.
- **The UR10e meshes shift 1.534 mm on nominal DH,** above the plan's "≤ 1.5 mm", which was guessed from the proxies'
  1.479 mm. The meshes reach further along the links than the proxies. The test pins both measured values.
- **Normals:** the plan said the normals point out; for the real meshes, the test measures agreement with the files'
  own normals (98.8%, above).
- **The blueprint test** decodes the views' names and queries from the blueprint store. Rerun's `Chunk` debug output
  doesn't include data, so matching on text didn't work.

**Notes for later steps:**
- **Step 16:** the viewer must be built from the same `=0.43.2`. Expect `re_viewer` to compile far longer than the
  SDK did.
- **Step 17:** `Telemetry::start` needs `.local/menagerie` and `assets/station/station.glb`. The demo writes
  `runs/demo/station.rrd`; expect about 3 MB per arm and source drawn.
