# Working on Vision

Rules for anyone working in this repository, agents and people alike. `CLAUDE.md` imports this file; keep the rules
here.

## Read first

1. [`docs/VISION.md`](docs/VISION.md): the plan, the architecture and the invariants.
2. The current milestone's plan in [`docs/milestones/`](docs/milestones/README.md). Where it differs from VISION.md,
   the milestone plan wins (and VISION.md gets fixed to match).
3. The current step's plan in `docs/milestones/Mx-steps/NN-name.md`.

## Hard rules

**The invariants** (VISION.md § Invariants; each is enforced by tests as the code that needs it lands):
1. Only `vision-core` commands an arm. The console, agents, trainer and MCP clients never open a robot connection.
2. Every target passes the shield, in every backend.
3. Measured, simulated, commanded and planned data are distinct types and distinct Rerun entity paths. Simulated data
   is never shown as measured, and freshness is always visible.
4. Telemetry is latest-value only. A jog stops after 250 ms without a heartbeat. With no fresh target for 100 ms the
   arm decelerates and stops. STOP never queues behind a command.
5. A real arm runs an agent's plan only after the exact plan hash is rehearsed and approved. Any change invalidates the
   approval.
6. Agents take one physical action at a time and re-observe after each. Model-written code is never executed.
7. Nothing connects or arms automatically on startup, and nothing re-arms after a crash.
8. Numbers in the docs are measured, never estimated. Hardware checks are recorded separately from mocks.

**Also:**
- The v1 repositories (`~/Work/ai-ur5`, `~/Work/megatron`, `~/Work/miercuri`) are **read-only**. Never modify them.
  Vision copies what it keeps.
- Copied code gets a `PROVENANCE.md` next to it: source repository, commit, and the SHA-256 of every copied file
  (uncommitted v1 files are identified by their hashes alone). `cargo xtask check` checks its `## Files` table and that
  every file marked `identical` still matches its source; `crates/ur-kinematics/PROVENANCE.md` shows the format.
- The station archive (`DIGITAL_TWIN.vcmx`) is never committed: it holds the lab's network addresses. Those addresses
  never reach any output, log, fixture or doc. Local copies live in the gitignored `.local/`.
- `unsafe` code is forbidden workspace-wide. A crate may opt out only through the allowlist in `Cargo.toml`
  (`[workspace.metadata.vision.unsafe-allowlist]`), and each entry names a decision record in `docs/decisions/`.
- Decisions that are expensive to reverse, and every spike's outcome, get a record in `docs/decisions/`. Its
  [README](docs/decisions/README.md) says when and how; `cargo xtask check` checks the format.
- The code conventions (units, frames, data provenance, errors, Rerun pinning) are in
  [`docs/milestones/README.md`](docs/milestones/README.md#conventions-all-milestones).

## Step workflow

Milestones are built one work-breakdown step at a time, on the milestone's branch (`m0` for M0).
1. **Plan.** Write `docs/milestones/Mx-steps/NN-name.md`: files, design, tests (with a failing case for every rule) and
   "done when".
2. **Approval.** Wait for the user to approve the step plan before building anything.
3. **Build.** Tests and code together. Everything is tested automatically.
4. **Check.** `cargo xtask check` is green.
5. **Record.** Fill in the step file's "Results": what was built, what differs from the plan and why, and the measured
   verification results.
6. **Commit.** One commit per step on the milestone branch.

## Commands

| Command | What it does |
|---|---|
| `cargo xtask check` | The gate for every commit: repo policy checks, `cargo fmt --check`, `cargo clippy -D warnings`, `cargo test`. Stops at the first failure. Exit code 0 green, 1 failed, 2 usage error. |
| `cargo xtask assets fetch` | Sets up the gitignored `.local/`: Menagerie at its pinned commit, and the station archives, hash-checked. Tests that need them fail with this command when they are missing. |
| `cargo xtask station import [--vcmx <path>]` | Converts the station archive into `config/station.toml`, with Menagerie's link proxies (needs `.local/menagerie/`), and writes `assets/station/` and `docs/reports/vcmx-import.md`. A `station.toml` that differs is never overwritten: the import goes to `config/station.imported.toml`, with `docs/reports/station-import-diff.md`. |
| `cargo xtask station compare [--vcmx <path>]` | Compares the pairs megatron's link capsules find with those `config/station.toml`'s link proxies find (decision 0004), and writes `docs/reports/link-proxies.md`. Exit code 1 on a pair at the saved poses that no category explains. |
| `cargo xtask station check` | Compares `config/station.toml` with megatron's reference poses (0.5 mm, 0.5°) and writes `docs/reports/station-check.md`. Exit code 1 on any mismatch. |
| `cargo xtask jog-replay [--vcmx <path>]` | Replays megatron's 93 recorded jog sessions through Vision's IK, compares them tick by tick, and writes `docs/reports/jog-replay.md`. Exit code 1 on a TCP distance over 0.1 mm while both continue, or a stop difference no category explains. |
| `cargo xtask demo-rrd [--out <path>] [--vcmx <path>]` | Writes `runs/demo/station.rrd`: the station, every arm at its saved pose, and the jog replays as simulated data (needs `.local/`). |
| `cargo run -p vision-viewer -- [<recording.rrd> \| --connect <url>]` | Opens a recording, or connects to a Rerun server (default `rerun+http://127.0.0.1:9876/proxy`), in Rerun's viewer at the SDK's version (decision 0005). |
| `cargo run -p vision-console -- [--rerun <url>]` | The operator console (M1, being built): Vision's panels around the embedded viewer, which follows a Rerun stream (default `rerun+http://127.0.0.1:9876/proxy`). In step 1 the jog keys are recorded in its event panel, not sent (decision 0006). |
| `cargo test -p xtask` | The task runner's own tests. |

`rust-toolchain.toml` selects Rust 1.99.0. `.cargo/config.toml` caps builds at 4 parallel jobs, because the dev Mac
has 8 GB of memory.

## Tests

| Level | Where | Runs |
|---|---|---|
| Unit | in each crate | always |
| Property (`proptest`) | safety, kinematics, collision, hashing | always |
| Differential (v1 oracles) | megatron outputs, ai-ur5 MuJoCo fixtures, PyTorch outputs | always (fixtures committed) |
| Integration | core in process, with gRPC/MCP clients | always |
| System | URSim in Docker | `cargo xtask ursim-test` (M3) |
| Hardware | checklists in `docs/acceptance/` | manual, recorded with date, operator and versions |

Tests live in each crate's `tests/` directory, never under `src/`; `cargo xtask check` fails on any test attribute
(`#[test]`, `#[cfg(test)]`, …) in a member's `src/`. Tests therefore exercise a crate through its public API; a binary
crate is a small library plus a thin `main.rs`, so its tests can reach the code.

A test that needs a local asset (`.local/`) fails with the command that fetches it; it is never silently skipped.
In the public repository the lab station data is absent, so the tests that need it carry
`#[ignore = "needs the lab station data, which is not public"]`: listed as ignored, never silently skipped. A mock
or a URSim run never ticks a hardware box.

## Commits

- Subject in the imperative, at most 72 characters. A milestone step's commit is `Mx step N: <what it built>`.
- The body says what changed and why, in plain sentences.
- `cargo xtask check` is green on every commit.
- A commit an agent wrote ends with a `Co-Authored-By:` trailer naming the agent.
