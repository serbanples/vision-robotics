# Vision — plan

**Status:** approved 2026-12-03. M0 started 2026-12-03 on branch `m0`. Each work-breakdown step gets its own plan in
[`milestones/M0-steps/`](milestones/M0-steps/), approved before it is built.

**Detailed plans:** each milestone has its own plan in [`milestones/`](milestones/README.md), covering scope,
deliverables, design, work breakdown, tests, gate, risks and open questions. When this overview and a milestone plan
differ, the milestone plan is the more detailed and wins; fix this overview to match.

## Context

Vision is the v2 of **ai-ur5** (UR5e RL skill lab) and **megatron** (five-arm UR workcell viewer and simulator), combined into one
product and rewritten in Rust. It covers six pillars: remote control of the UR5e, a digital twin for trial runs, a trainer for
per-task AI models, an orchestrator, an MCP server, and Rerun-style visualization, logging and debugging. The orchestrator uses
the trained skill models or direct motion primitives. Claude Opus 5.5 oversees the robot stack, like the mind stone added to
JARVIS to make Vision.

**What exists today:**
- **ai-ur5:** Python training on MuJoCo Playground, Warp and rsl_rl. The Reach skill reaches 100% success over 3 seeds. A Rust
  runtime is planned. The `ur-kinematics` crate (FK, analytic IK, DLS) exists, with 18 tests passing, but is uncommitted.
- **megatron:** Electron, Three.js and TypeScript. A five-arm station with jogging and collision warnings, plus strict rules: a
  simulated pose is never shown as measured, and agents never connect to a robot directly.

- **miercuri:** the course project that holds the station's source, `twin/DIGITAL_TWIN.vcmx` (Visual Components 4.9.2),
  and the importer that turned it into megatron's manifest (`electron-viewer/scripts/`, uncommitted).

These repos are **frozen as v1** and are never modified. Vision copies what it keeps and records where each piece came from.

**Decisions already made:**

| Topic | Decision |
|---|---|
| Language | Rust everywhere. **Exception:** the training engine stays on Python (MuJoCo Playground/Warp + rsl_rl on GPU) as a worker that Rust supervises. The robot PC never runs Python. |
| Operator UI | Native **egui** app (`eframe`) with Rerun's viewer embedded: controls and the 3D simulation in **one window** ([decision 0002](decisions/0002-egui-console-with-embedded-viewer.md)). |
| Autonomy | Claude acts freely in the twin. On the real arm a plan is rehearsed in the twin, the operator approves that exact plan, and each step is rechecked against fresh robot state. |
| Hardware | UR5e over RTDE and RealSense cameras. OptiTrack is a maybe, so nothing may *depend* on it. |
| From megatron | Five-arm station (UR5e/UR10e) with collision checks, and the station's 3D models. |
| The station | It is the **real lab**, as Visual Components recorded it; it is not calibrated (calibration is M3). Vision imports `DIGITAL_TWIN.vcmx` with its own Rust importer (`vision-vcmx`) into `config/station.toml`, which is what Vision runs on. Fixed **equipment** and movable **objects** (cubes, boxes) are kept apart. The archive holds lab network addresses, so it is never committed and its addresses never reach any output. |
| Kinematics portability | `ur-kinematics` must stay allocation-free and I/O-free (proven by a test) because it runs in the 500 Hz loop. The wasm32 build rule from ai-ur5 is dropped: it only existed for megatron's browser viewer, and nothing in Vision runs in a browser. |
| Out of scope | Crazyflie drones, Electron. |
| First demo | **The operator UI, driving the simulated station.** |

## Architecture

```
              Claude Opus 5.5: the mind stone
   vision-mind (Messages API loop)        Claude Code / Desktop
              │ in-process tools                 │ MCP (localhost)
              └──────────────┬───────────────────┘
                             ▼
 vision-console ──gRPC──► vision-core: the ONLY process that commands an arm
 (egui + embedded         ├ station: arms, frames, collision (megatron v2)
  Rerun viewer) ◄─Rerun── ├ plans: rehearse → approve (hash) → execute, revalidate each step
                          ├ skills: ONNX policies via `ort`, 10 Hz policy → 500 Hz servo
 vision-viewer ◄──Rerun── ├ motion: jog (deadman) · moveJ · moveL · home · STOP (preemptive)
 (standalone, .rrd)       ├ shield: per arm, always on, in EVERY backend
                          └ backends: sim (kinematic) | twin (MuJoCo) | rtde (URSim / UR5e)
 trainer (Python worker) ──► model registry (policy.onnx + policy_spec.json + card + eval) ──► core
```

**How the processes fit together:**
- **Robot I/O.** `vision-core` runs on the robot PC. Each arm gets a dedicated control thread. That thread exchanges only the
  latest value with the async side (tokio: gRPC, MCP, logging) and never allocates in the hot loop. These are ai-ur5
  RUST_ROADMAP §3 and §4.
- **Operator access.** The console talks to the core over gRPC (`tonic`), so it works from another machine. Over the LAN it
  needs a token and TLS.
- **Claude access.** Claude Code and Claude Desktop use the MCP server. `vision-mind` uses the **same tool registry** in process.
  One tool definition serves two transports, and both obey the same approval rules.

## Crates and layout

New crates appear only when their milestone needs them.

```
vision/  Cargo.toml (workspace) · rust-toolchain.toml (1.99.0, already installed; rerun needs ≥1.98)
  crates/
    ur-kinematics/     copied from ai-ur5/runtime/crates/kinematics; adds UR10e DH; stays allocation-free and I/O-free
    vision-types/      ids, units, frames, Source{Measured,Simulated,Commanded,Planned,Estimated}, commands, events, plans, policy cards
    vision-proto/      .proto + tonic codegen (core ↔ console/viewer/trainer)
    vision-safety/     type-state Arm<Disconnected|Monitoring|Armed>, limits, workspace, speed/accel/force caps, watchdog
    vision-station/    station model + capsule/box collision (port of megatron src/simulation), broadphase; later swept (CCD)
    vision-vcmx/       Visual Components .vcmx importer: archive, layout.rsc parser, VC expressions, geometry → station (xtask only)
    vision-telemetry/  Rerun entity conventions + blueprint, .rrd per session; MCAP later
    vision-core/       daemon: arms, backends, control threads, motion, plans/approvals, gRPC, MCP (rmcp)
    vision-console/    egui operator app with Rerun's viewer embedded (one window)
    vision-viewer/     standalone re_viewer pinned to the SDK's exact Rerun version + Vision blueprint (no separate install)
    vision-rtde/       own RTDE + dashboard + URScript servo client; fuzzed parser                       (M3)
    vision-mujoco-sys/ MuJoCo 4.0.1 bindgen FFI (the only `unsafe` crate)                               (M4)
    vision-mujoco/     safe MuJoCo wrapper                                                               (M4)
    vision-twin/       TwinWorld, twin backend, physics rehearsal, shadow                                (M4)
    vision-trainer/    job manager: local + SLURM training jobs, progress → Rerun                        (M5)
    vision-registry/   model registry, policy cards, validation levels                                   (M5)
    vision-policy/     ort deploy-graph runner + policy_spec                                             (M5)
    vision-mind/       Opus 5.5 orchestrator over raw HTTP (Rust has no official SDK)                    (M6)
    vision-perception/ RealSense, calibration, AprilTags, object detection, image tool                   (M6)
  trainer/   Python (uv): ur5lab copied from ai-ur5 + export_deploy_onnx + scene export + eval export     (M5)
  assets/    Menagerie @370c439 fetch; station.glb + import report (from the .vcmx); megatron reference data for tests
  config/    station.toml (imported from the .vcmx, then reviewed) · cell.toml (arms, backends, limits, workspace box, network)
  docs/      VISION.md (this plan, kept current) · decisions/ · reports/
```

## Invariants

Each rule comes from v1 and each is enforced by tests.
1. Only `vision-core` commands an arm. The console, agents, trainer and MCP clients never open a robot connection.
2. Every target passes the shield, in **every** backend, so rehearsals exercise the same limits as hardware.
3. Measured, simulated, commanded and planned data are distinct types *and* distinct Rerun entity paths. Simulated data is
   never shown as measured, and freshness is always visible (megatron).
4. Telemetry is latest-value only. A jog stops after 250 ms without a heartbeat. With no fresh target for 100 ms the arm
   decelerates and stops. STOP never queues behind a command.
5. A real arm runs an agent's plan only after the exact plan hash is rehearsed and approved. Any change invalidates the approval.
6. Agents take one physical action at a time and re-observe after each. Model-written code is never executed (ai-ur5 M6).
7. Nothing connects or arms automatically on startup, and nothing re-arms after a crash (Crazyflie PROTOCOL).
8. Numbers in the docs are measured, never estimated. Hardware checks are recorded separately from mocks.

## Milestones

Each milestone ends with a gate.

**M0 Foundations.** Workspace and toolchain.
- Copy `ur-kinematics` (with its tests and `mujoco_ur5e_fk.json` fixture) and add UR10e DH constants.
- Build `vision-types`, `vision-safety` (proptest: no output ever leaves the box or exceeds the caps) and `vision-station`
  (port megatron's `kinematics.ts` and `collisions.ts`).
- Station import: `vision-vcmx` reads `DIGITAL_TWIN.vcmx` (port of miercuri's importer and megatron's station builder)
  and writes `config/station.toml` and `station.glb`. megatron's outputs, recorded once with Node, are the test oracle.
- Asset pipeline: Menagerie pinned at 370c439.
- `vision-telemetry` and `vision-viewer`.
- *Gate:*
  - `cargo test`/clippy green.
  - **Differential test** against megatron's TS kernel on recorded jog sessions: poses, IK accept/reject decisions and
    collision pairs agree within tolerance.
  - Station check within 0.5 mm / 0.5° (megatron's `check:station` rule).
  - The Rust `.vcmx` import reproduces megatron's manifest and station definition from the same archive.
  - The viewer shows the five-arm station from an `.rrd`.

**M1 Operator console on the simulated station (first demo).**
- `vision-core` with a kinematic `sim` backend for N arms, control threads and motion: jog in station/base/tool frames at
  10/25/50 mm/s, moveJ, moveL, home, STOP.
- Shield and station collision warnings, served over gRPC.
- Console (egui, with Rerun's viewer embedded in the same window). Layout from miercuri's ELECTRON_APP_PLAN: arm list
  with backend, source, freshness and armed state; jog pad (keyboard, held key = deadman); move forms; saved poses;
  persistent STOP; event timeline; the live 3D station beside them.
- *Gate:*
  - megatron's checks pass: all 5 arms jog independently; +X held 0.9 s moves ≈22 mm at 25 mm/s; release, focus loss and
    heartbeat loss stop motion; an IK discontinuity stops motion; collisions are listed; poses reset.
  - STOP latency is measured.
  - The console works from a second machine on the LAN.

**M2 MCP direct mode and approvals (sim).**
- MCP server (`rmcp`, streamable HTTP, localhost). Tools: get_station, get_state, check_reachability, move_joints,
  move_tcp(_relative), gripper, home, stop, propose_plan, get_plan, execute_plan, get_events.
- Plan objects with hashing. Kinematic rehearsal: reachability, shield and collision.
- Approval queue in the console, with the plan shown as ghost arms in Rerun.
- *Gate:*
  - Claude Code drives the simulated station through MCP.
  - On a backend marked `real`, a test proves that no MCP call moves the arm without an approved plan.

**M3 Real UR5e over RTDE.**
- `vision-rtde`: own client. Record a half-day build-vs-buy note against `ur-driver` 0.1.0 in `docs/decisions/`.
- Fuzz the packet parser.
- Port `python_urtde` lessons: stale control-script cleanup, constructor timeouts, stop-then-disconnect, TCP-shift
  verification, blend-radius clamp, preflight.
- Gripper driver for whichever gripper is on the arm (Robotiq 2F-85 or OnRobot RG2/RG6, still to confirm), Monitoring vs Armed connection states, measured telemetry with freshness.
- URSim tests in Docker.
- Hardware acceptance checklist in megatron's style: monitoring only → shadow → 10% speed → live.
- *Gate:*
  - URSim tracks servo targets.
  - Watchdog stop in under 150 ms.
  - 500 Hz loop jitter histogram (p50/p99/p99.9) in the README.
  - The real UR5e jogs and moves at 10% speed under operator supervision.

**M4 Physics twin.**
- Spike first: own bindgen FFI against MuJoCo **4.0.1** (`mujoco-rs` binds 3.17, but training uses 4.0.1).
- Twin loads the trainer's exported scene XML (the parity contract).
- **Rehearsal mode**: runs faster than real time, for trial runs.
- **Shadow mode**: mirrors the real arm's measured state and predicts collisions.
- *Gate:*
  - The console drives the twin.
  - Sim and twin free-space trajectories agree within tolerance.
  - The shadow twin follows the real arm, with staleness shown.

**M5 Trainer and skills.**
- `trainer/`: copy ur5lab, add `export_deploy_onnx` and scene/eval export.
- Rust job manager: local CPU and SLURM/H100 jobs, a model registry and policy cards. Cards gate a skill to
  sim-only, shadow-validated or real-validated.
- Rerun logging of eval rollouts. First use: ai-ur5's open tool-tilt issue.
- `vision-policy` with `ort`, and the skill runner in core.
- *Gate:*
  - Reach scores ≥ 95% in the twin through Vision's skill runner (3 seeds, same eval convention as ai-ur5).
  - Rust and PyTorch policies agree within 1e-4.

**M6 Mind.**
- `vision-mind`, a manual Messages API loop: `claude-opus-5-5`, adaptive thinking, effort set explicitly, streaming,
  strict tools with `tool_choice: auto`.
- Prompt caching: stable tools and system prompt first, volatile robot state later.
- Operator instructions go in mid-conversation system messages. Refusals are handled with server-side fallbacks, and history
  is append-only.
- Camera frames are sent as images with a 2 cm grid overlay.
- Skill mode (registry) and direct mode (primitives) share the plan → rehearse → approve flow.
- Perception via `realsense-rust`. Claude's reasoning summaries and tool calls are logged to Rerun `/mind`, on the same
  timeline as the robot.
- *Gate:*
  - Each of 5 language instructions succeeds at least 4/5 times in the twin.
  - Nothing moves on a real arm without approval.

**M7 Skill library** (ai-ur5 task catalog and gates). Push, pick & place, peg-in-hole ("fit through a hole"), **handshake**,
and two-arm handover.
- Handshake is a new task. Inputs: hand pose from RealSense, or OptiTrack if available, plus F/T compliance.
- Handshake has tight force and speed caps and a low force cap in the shield.

## Reused from v1

**ai-ur5:**
- `runtime/crates/kinematics/`: `Kinematics::{fk, ik, ik_nearest, ik_dls, dls_step, frames, jacobian}`, `DhParams::UR5E{,_MENAGERIE}`,
  `JointLimits`.
- The `tests/fixtures/mujoco_ur5e_fk.json` fixture (TCP 0.1558 m).
- `ur5lab/` with its task registry; `robots/ur5e/sim/constant.py` (ready pose, safe joint ranges, Menagerie commit).
- `scripts/train_seeds.sh`, `eval/evaluate.py`.
- `docs/PLAN.md` task catalog and `docs/RUST_ROADMAP.md` (type-state shield, loop discipline, Rerun blueprint).

**megatron:**
- `shared/contracts.ts`: station, robot and joint definitions, the Source split, MeasuredTelemetry freshness.
- `src/simulation/{kinematics,collisions,engine}.ts`: port, and the differential-test oracle.
- `public/assets/recovered/*` + `layout-manifest.json`, `utils/station.json`, `scripts/check-station.ts`.
- Crazyflie `PROTOCOL.md` and `HARDWARE_ACCEPTANCE.md` patterns.
- `python_urtde/common/{robot_io,safety}.py`: RTDE failure modes.

**miercuri:**
- `ELECTRON_APP_PLAN.md` operator layout. Actual, target and planned states are shown as distinct visual layers.
- `twin/DIGITAL_TWIN.vcmx` (SHA-256 `65f94318…`, the exact archive megatron's manifest was built from) and
  `electron-viewer/scripts/{vc-parser,import-vcmx}.mjs`: ported into `vision-vcmx`.
- `VISUAL_COMPONENTS_FILE_GUIDE.md`: what the archive contains and what it lacks (PackAndGo is off; 79 meshes missing).

## Risks and spikes

These are timeboxed. Each records a decision in `docs/decisions/`.
1. **Embedding Rerun's viewer in the console.** `re_viewer` isn't a stable API, but Rerun 0.43.2 ships an example of
   exactly this (`extend_viewer_ui`). Keep every viewer call in one module. Fallback: the console beside the standalone
   `vision-viewer` in its own window (decision 0002).
2. **MuJoCo 4.0.1 from Rust.** Fallbacks: `mujoco-rs` on 3.17 with a parity test, or a twin worker behind the same backend trait.
3. **`re_viewer` API churn.** Pin one exact Rerun version across the SDK and the viewer.
4. **The 8 GB M1 compiling `re_viewer`** (in the viewer and the console). Keep them in leaf crates so the core builds stay fast.
5. **OptiTrack is uncertain.** Handshake and ground truth fall back to RealSense tracking and AprilTags.
6. **RTDE client correctness.** Fuzzing, URSim tests and the v1 failure-mode list.

## Verification

- **Every milestone:** `cargo test` (unit + proptest), `cargo clippy -D warnings`, and its gate above.
- **Correctness oracles:**
  - megatron's TS kernel, through differential tests.
  - megatron's manifest and station definition, for the `.vcmx` importer.
  - ai-ur5's MuJoCo FK fixtures.
  - PyTorch vs ONNX parity ≤ 1e-4.
  - URSim integration tests: watchdog and STOP latency.
- **End to end, per demo:**
  - M1: run `vision-core --backend sim` and the console, jog each arm and watch it live in the viewer.
  - M2: run `claude mcp add --transport http vision http://127.0.0.1:<port>/mcp` and have Claude Code move the station.
  - M3+: hardware runs follow the acceptance checklist, with `.rrd` logs reviewed in the viewer. Mocks never tick hardware boxes.

## What approval of this plan starts

1. Write `docs/VISION.md` (this plan), `README.md` and `AGENTS.md`.
2. Build **M0**.
3. Then **M1**, the first demo.

M2 onward each get a short check-in before they start.
