# Vision

**A Rust control stack for a five-arm Universal Robots workcell, with Claude as the orchestrator and a safety layer
that no agent can bypass.**

Vision drives UR5e and UR10e arms from one daemon, gives operators a native console with an embedded 3D view, and lets
Claude plan and run tasks through an MCP server and an approval queue. Low-level skills come from reinforcement-learned
policies trained in MuJoCo. It combines two earlier projects of mine into one product: a UR5e RL skill lab and a
five-arm workcell viewer and simulator.

> **Status:** milestone M0 (foundations) is complete and signed off; M1 (the operator console) is in progress.
> See [Roadmap](#roadmap). Everything below marked *planned* does not exist yet.

## Architecture

```
              Claude: the orchestrator
   vision-mind (Messages API loop)        Claude Code / Desktop
              │ in-process tools                 │ MCP (localhost)
              └──────────────┬───────────────────┘
                             ▼
 vision-console ──gRPC──► vision-core: the ONLY process that commands an arm
 (egui + embedded         ├ station: arms, frames, collision
  Rerun viewer) ◄─Rerun── ├ plans: rehearse → approve (hash) → execute, revalidate each step
                          ├ skills: ONNX policies, 10 Hz policy → 500 Hz servo
 vision-viewer ◄──Rerun── ├ motion: jog (deadman) · moveJ · moveL · home · STOP (preemptive)
 (standalone, .rrd)       ├ shield: per arm, always on, in EVERY backend
                          └ backends: sim (kinematic) | twin (MuJoCo) | rtde (URSim / UR5e)
 trainer (Python worker) ──► model registry (policy.onnx + spec + eval) ──► core
```

Claude acts freely in the simulated twin. On a real arm, a plan is first rehearsed in the twin. The operator then
approves that exact plan (by hash), and each step is rechecked against fresh robot state before it runs.

## Safety invariants

These rules come from the v1 projects. Each one is enforced by tests as the code that needs it lands.

1. Only `vision-core` commands an arm. The console, agents, trainer and MCP clients never open a robot connection.
2. Every target passes the shield (limits, per-tick checks, stop profile) in every backend, so rehearsals exercise the
   same limits as hardware.
3. Measured, simulated, commanded and planned data are distinct types and distinct Rerun entity paths. Simulated data
   is never shown as measured.
4. Telemetry is latest-value only. A jog stops after 250 ms without a heartbeat. STOP never queues behind a command.
5. A real arm runs an agent's plan only after the exact plan hash is rehearsed and approved.
6. Agents take one physical action at a time and re-observe after each. Model-written code is never executed.
7. Nothing connects or arms automatically on startup, and nothing re-arms after a crash.
8. Numbers in the docs are measured, never estimated.

## What is built (M0)

| Crate | What it does |
|---|---|
| `ur-kinematics` | UR5e, UR10e and CB3 UR5 kinematics: FK, Jacobian, analytic and damped-least-squares IK. Allocation-free, checked by a test, because it runs in the 500 Hz loop. |
| `vision-types` | Shared types: ids, arm models, poses and frames, data provenance, the station definition and its validation (serde and JSON Schema). |
| `vision-safety` | The shield: limits, per-tick checks, preflight, watchdog, stop profile, and an arm type-state that makes illegal transitions fail to compile. |
| `vision-vcmx` | A Rust reader for Visual Components `.vcmx` station archives: zip, `.rsc` record tree, expressions, layout and a `glb` export. |
| `vision-mjcf` | A MuJoCo Menagerie MJCF parser, used for link collision proxies. |
| `vision-station` | The station model: arms, frames, capsule and box collision kernels, pair rules and a broadphase. |
| `vision-telemetry` | Rerun logging: sinks, entity paths per data provenance, the visual model and the viewer blueprint. |
| `vision-viewer` | Rerun's viewer, embedded and pinned to the SDK's exact version, with the Vision blueprint. |
| `vision-console` | The operator console (M1, in progress): egui panels around the embedded viewer. |
| `vision-proto` | The gRPC API between the console and the core (M1, in progress). |
| `xtask` | The task runner: `cargo xtask check` (repo policy, fmt, clippy, tests) and the import and differential tools. |

**Measured at the M0 gate** (from [`docs/reports/M0.md`](docs/reports/M0.md)), against the v1 TypeScript simulator's
recorded outputs:
- Forward kinematics matches on 2,000 samples per arm for all 5 arms, largest difference 9.2e-13 mm.
- Collision checks agree on 20,000 of 20,000 recorded shape pairs, and on 141,255 pairs over 9,417 jog ticks.
- 93 recorded jog sessions replay through Vision's IK with a largest TCP difference of 0.019 mm.
- Analytic IK (all 8 solutions) in about 1 µs; one collision update and detect pass over the station in about 35 µs.

## Roadmap

| Milestone | Scope | State |
|---|---|---|
| M0 Foundations | Workspace, kinematics, safety shield, station import, collision, telemetry, viewer | done |
| M1 Operator console | Console driving the simulated station over gRPC | in progress |
| M2 MCP and approvals | MCP server for Claude, plan objects with hashing, approval queue with ghost arms | planned |
| M3 Real UR5e | Own RTDE and URScript servo client, URSim tests, hardware acceptance | planned |
| M4 Physics twin | MuJoCo backend for rehearsals | planned |
| M5 Trainer and skills | Python RL worker supervised from Rust, ONNX policies in the core | planned |
| M6 Mind | Claude orchestration loop over Vision's tools | planned |
| M7 Skill library | Push, pick and place, peg-in-hole, handshake | planned |

The full plan is in [`docs/VISION.md`](docs/VISION.md), with one detailed plan per milestone in
[`docs/milestones/`](docs/milestones/) and decision records in [`docs/decisions/`](docs/decisions/).

## About the lab data

Vision runs on a model of a real university workcell, imported from a Visual Components archive. That model, the
assets derived from it (`config/station.toml`, `assets/station/`, the test oracles recorded from it) and the reports
that list its layout are **not** in this public repository, because their redistribution rights are not settled.

All the code is here. The tests that need the lab data are marked
`#[ignore = "needs the lab station data, which is not public"]`, so `cargo test` lists them as ignored instead of
failing. Run them where the data exists with `cargo test -- --include-ignored`.

## Build and check

You need [rustup](https://rustup.rs). `rust-toolchain.toml` selects Rust 1.99.0 with `rustfmt` and `clippy`.

```sh
cargo xtask check     # repo policy checks, cargo fmt --check, clippy -D warnings, cargo test
```

A clean build takes a while: most of it is Rerun's viewer stack. Run `cargo xtask assets fetch` once first: it checks
out MuJoCo Menagerie at a pinned commit into the gitignored `.local/`, which some tests need. It then looks for the lab
archive and stops with an error that it can't be read; in this public copy that is expected.

With Menagerie in place, `cargo xtask check` is green on Linux: 439 tests pass and 72 are ignored for the lab data.
On Linux the viewer stack needs the usual system libraries (on Debian/Ubuntu: `libudev-dev libxkbcommon-dev
libwayland-dev libssl-dev pkg-config`).

## Layout

```
crates/            the workspace crates listed above
xtask/             cargo xtask: the task runner and repo policy checks
assets/tools/      the Node scripts that recorded the v1 simulator's outputs as test oracles
docs/VISION.md     the plan: architecture, invariants, milestones
docs/milestones/   one plan per milestone; Mx-steps/ holds each step's plan and results
docs/decisions/    decision records
AGENTS.md          rules for anyone working here, people and agents (CLAUDE.md imports it)
```

## How it is built

Vision is developed with Claude Code in a spec-driven workflow. Each milestone has a written plan, split into steps;
each step gets its own plan in `docs/milestones/Mx-steps/`, is approved before it is built, and ends with its measured
results recorded and `cargo xtask check` green. The rules the agents follow are in [`AGENTS.md`](AGENTS.md).

## License

[MIT](LICENSE).
