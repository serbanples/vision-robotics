# Vision milestones

[`../VISION.md`](../VISION.md) is the overview. This folder holds one detailed plan per milestone. Read a milestone's plan
before starting it, and update it when reality differs. A plan that no longer matches the code is a bug.

**Step plans.** Every step of a milestone's work breakdown gets its own short plan in `Mx-steps/NN-name.md` (files,
design, tests, *done when*), approved before the step is built. After the step, the same file records what was built
and the verification results. M0's are in [`M0-steps/`](M0-steps/), M1's in [`M1-steps/`](M1-steps/README.md).

| # | Milestone | Needs hardware | Depends on | First demo |
|---|---|---|---|---|
| [M0](M0-foundations.md) | Foundations: workspace, kinematics, types, shield, station, assets, telemetry, viewer | none | none | viewer opens the five-arm station |
| [M1](M1-operator-console.md) | Operator console on the simulated station | none | M0 | **jog all 5 arms from the console** |
| [M2](M2-mcp-and-approvals.md) | MCP direct mode and plan approvals (sim) | none | M1 | Claude Code moves the station |
| [M3](M3-real-ur5e.md) | Real UR5e over RTDE | UR5e, robot PC, gripper | M1 (M2 for approvals on real) | console jogs the real arm at 10% |
| [M4](M4-physics-twin.md) | Physics twin (MuJoCo): rehearsal and shadow | none (real arm for shadow) | M1; M3 for shadow | console drives the MuJoCo twin |
| [M5](M5-trainer-and-skills.md) | Trainer and skills | H100 cluster (optional) | M4 | Reach runs as a Vision skill |
| [M6](M6-mind.md) | Mind: Claude Opus 5.5 orchestrator and perception | RealSense | M2, M5 | language instructions in the twin |
| [M7](M7-skill-library.md) | Skill library: push, pick & place, peg-in-hole, handshake, handover | RealSense, fixtures, OptiTrack (maybe) | M5, M6 | skills on the real arm |

```
M0 ─► M1 ─┬─► M2 ─────────────┐
          ├─► M3 ──► (shadow) ┤
          └─► M4 ─► M5 ───────┴─► M6 ─► M7
```

M3 and M4 can run in parallel once M1 is done. M4's MuJoCo bindings spike can start during M1.

## How every milestone plan is laid out

1. **Goal and demo:** what exists at the end, and what you can show.
2. **Prerequisites:** hardware, software, accounts, data, and decisions from earlier milestones.
3. **Scope / out of scope.**
4. **Deliverables:** crates, binaries, files and docs.
5. **Design:** data model, APIs, algorithms, config, protocols and Rerun entities.
6. **Work breakdown:** ordered tasks, each with *done when*.
7. **Tests:** unit, property, differential, integration, system, and manual checks.
8. **Gate:** measurable acceptance criteria. The milestone isn't done until these pass and their numbers are written down.
9. **Risks and spikes:** each is timeboxed, has a fallback, and ends in a decision record.
10. **Open questions** for the user.
11. **Reused from v1:** exact paths.

## Conventions (all milestones)

### Units, frames and time
- **Internally SI**: m, rad, s, N, N·m. The console and MCP tools show and accept **mm and degrees at the edge only**, with
  the unit in the field name (`position_mm`, `joints_deg`). Station files authored in mm/° are converted when loaded.
- **Joint order** is RTDE `actual_q`: base, shoulder, elbow, wrist 1, wrist 2, wrist 3.
- **Frames:**
  - `world` is the station frame, z up, megatron's twin world in metres.
  - `base/<arm>` is UR DH frame 0. It is the same frame as RTDE's base frame and the Menagerie world frame.
  - `flange/<arm>` is DH frame 6 (`tool0`).
  - `tcp/<arm>` is the flange frame times the tool transform.
  - `cam/<id>` is a camera optical frame.
- **Transform names** read parent then child: `T_world_base` maps base coordinates to world coordinates.
- **Poses** use `glam::DAffine3` in code. On the wire they are `{ translation: [x,y,z], rotation: [qx,qy,qz,qw] }`.
  UR rotation vectors appear only inside `vision-rtde`.
- **Time:** control code uses the monotonic clock (`Instant`). Logs carry wall-clock UTC. Rerun timelines are `log_time`
  (timestamp) and `session_time` (duration since the session started).

### Data provenance (never mix these)
`Source::{Measured, Simulated, Commanded, Planned, Estimated}`. Every sample is `Stamped<T, S> { value, source, arm,
seq, t_mono, t_wall, session }`, where the source `S` is a type (`vision_types::Measured`, `Simulated`, …): a
`Stamped<Joints, Simulated>` can't be passed where a `Stamped<Joints, Measured>` is expected. On the wire, `source` is
the name (`"measured"`), and a sample is never deserialized as another source's.
- **Measured** comes only from hardware.
- **Simulated** comes from the sim or twin backends.
- **Commanded** is what was sent to a backend.
- **Planned** is an approved or proposed plan.
- **Estimated** is perception or model output.

Freshness is computed from age and shown wherever a value is shown. Each source gets its own type *and* its own Rerun
entity path, so mixing them up is a compile error or a visible bug, never a silent one.

### Errors and messages
- Libraries use `thiserror`; binaries use `anyhow`.
- Every refusal carries a sentence a person can act on: "X offset +0.912 m is outside the allowed −0.80..+0.80 m", not
  "invalid pose". This follows `python_urtde/common/safety.py`.
- Crates that touch a robot never panic on input. `clippy::unwrap_used` and `expect_used` are denied in
  `vision-rtde`, `vision-safety` and `vision-core`.

### Code rules
- Rust 1.99.0, pinned in `rust-toolchain.toml`, edition 2024.
- The workspace sets `unsafe_code = "forbid"`. **The only exception is `vision-mujoco-sys` (M4).** Each exception gets
  a decision record.
- Rerun is pinned to an **exact** version everywhere (`=0.43.2` at M0). The SDK and the viewer must match.
- Process logs go through `tracing`. Robot data goes to Rerun. Secrets are never logged.
- `cargo xtask check` runs the repo policy checks, fmt, clippy `-D warnings` and tests. It must stay green on every
  commit.

### Test levels
| Level | Where | Runs |
|---|---|---|
| Unit | in each crate | always |
| Property (`proptest`) | safety, kinematics, collision, hashing | always |
| Differential (v1 oracles) | megatron TS kernel outputs, ai-ur5 MuJoCo fixtures, PyTorch outputs | always (fixtures committed) |
| Integration | core in process, with gRPC/MCP clients | always |
| System | URSim in Docker (`universalrobots/ursim_e-series:5.24.0`, already pulled) | `cargo xtask ursim-test` |
| Hardware | acceptance checklists in `docs/acceptance/` | manual, recorded with date, operator and versions |

A mock or a URSim run never ticks a hardware box.

### Definition of done (every milestone)
- [ ] The gate passes, and its measured numbers are in `docs/reports/Mx.md`.
- [ ] `cargo xtask check` is green, and there are no new `unsafe` exceptions without a decision record.
- [ ] `docs/VISION.md` status and this folder are updated to match what was built.
- [ ] Every spike ended in a record in `docs/decisions/NNNN-title.md` (context, options, decision, consequences).
- [ ] README "how to run" works from a clean checkout.

## Environment

| What | Dev Mac (now) | Robot PC (M3+) | Cluster (M5) |
|---|---|---|---|
| Machine | Apple M1, 8 GB, macOS (Darwin 24.5) | **TBD**: Linux with PREEMPT_RT recommended, wired to the controller | university H100s, SLURM |
| Rust | 1.99.0 (installed) | 1.99.0 | not needed |
| Python | uv 0.13.9, Python 3.13 (ai-ur5 venv: MuJoCo 4.0.1, Playground 1.0.1, rsl-rl 5.4.2, torch 2.13) | none at deploy time | uv + the same lockfile |
| Node | 22.18 (megatron pins 24.15; only needed once in M0, to record megatron's outputs as test fixtures) | none | none |
| Docker | 28.4 + `universalrobots/ursim_e-series:5.24.0` | optional | none |
| MuJoCo C library | `libmujoco.4.0.1.dylib` + headers inside the ai-ur5 venv's `mujoco` package | official 4.0.1 release | via Python |

**Memory budget (8 GB M1):** `re_viewer` (in the viewer and the console) and `ort` are large builds. Keep them in leaf crates. Build with
`CARGO_BUILD_JOBS=4` and dev debuginfo `line-tables-only`, so changes to `vision-core` never rebuild the viewer.

## Open questions

The milestone that needs each answer is in brackets.
1. **Gripper on the real UR5e.** megatron's station lists OnRobot **RG2/RG6**; ai-ur5 assumed **Robotiq 2F-85**. The
   driver and the sim model differ. [M3]
2. **Robot PC.** Is there a Linux PC that can sit on the controller's network? A PREEMPT_RT kernel matters for the
   500 Hz loop. [M3]
3. **Is megatron's five-arm station your real lab?** **Answered 2026-12-03: yes.** The `.vcmx` lists one RTDE server
   per arm on the lab network; those are the real arms. Still open: which arms Vision drives first, and each one's
   controller software version and serial. Addresses go in a gitignored local config, never in the repo. [M3]
4. **Controller setup.** Is Remote Control enabled? What safety configuration is in place (planes, limits, checksum)? Are
   URCaps installed (gripper, External Control)? [M3]
5. **Station asset rights.** Can geometry from `DIGITAL_TWIN.vcmx` live in a public repo? Until confirmed, the station
   assets stay out of any public release. The archive itself is never committed in any case: it holds lab network
   addresses. [M0]
6. **OptiTrack.** Is the cell inside an OptiTrack volume, and which Motive/NatNet version? Everything has a
   RealSense/AprilTag fallback. [M6, M7]
7. **Cluster access.** SLURM account, partition, GPU limits, and how files move (rsync over ssh?). [M5]
8. **Anthropic API account** for the Mind: API key, or a profile from `ant auth login`. [M6]
9. **Lab safety approval** for human–robot contact (the handshake). [M7]
