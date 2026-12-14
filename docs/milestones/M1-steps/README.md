# M1 steps: where we are

The index of M1's work-breakdown steps ([M1 §6](../M1-operator-console.md#6-work-breakdown)), with what each remaining
step must take into account from the steps already built. Updated 2026-12-11.

## Handover (2026-12-11): where to pick up

Written for the next session, after you free disk space on this Mac. Read this section, then
[AGENTS.md](../../../AGENTS.md), then the step file you are working on.

### Where things stand

- **Branch `m1`** is pushed to `origin` and holds:

  | Commit | What |
  |---|---|
  | `6e5fc8c` | M1 step 1: the console spike, the jog input rules, the I/O bridge, decision 0006 (`proposed`). Its gate was green: 492 tests. |
  | the commit after it | M1 step 2: `vision-proto` (the gRPC API), plus the fix for the report-writing race below. |

  `main` is still at M0's sign-off (`5e0e8d4`). `m1` isn't merged; it waits for M1's gate and your review.
- **The last commit wasn't gated, at your request** (you asked to commit and push without building or testing, so you
  could free space).
  - Before it, the warm gate was green with 510 tests.
  - A gate from a clean `target/` then failed one test: a race in M0's `xtask` tests (step 2's Results describe it).
  - The fix, `xtask::write_atomic`, is in the commit. Only its own test ran, and passed. With the old behaviour that
    test failed 3 times out of 3.
  - **First thing next session:** run `cargo xtask check`. The expected count is 511 (510 plus `xtask/tests/write.rs`).
    If anything fails, fix it in a small commit (`M1 step 2: fix …`) before step 3.
- **Approvals:** at M1's check-in (2026-12-08) you chose to have every M1 step planned and built without waiting for
  approval (memory `plan-each-step`). Each step's file holds its plan and its Results, for review afterwards. M2 gets
  a check-in again.

### Waiting for you (none of it blocks step 3)

1. **Step 1's hand check** of the console window. The steps are in [01-console-spike.md](01-console-spike.md),
   Results, "For you, by hand". After it, accept or amend decision 0006.
2. **A review of steps 1 and 2** (their Results list everything that differs from the plan).
3. **From M0:** Q5 (asset rights), and whether to report Menagerie's UR10e `attachment_site` upstream (public, so
   your call).
4. **Step 11** needs a second machine on the LAN, and the VPN question (§10) is still open.

### Freeing space: what is safe to delete

- **`target/`** (15 GB after a clean build, up to 27 GB): build output only.
  - It rebuilds in about 12 minutes of build and test time from clean: clippy 180 s and tests 518 s measured on
    2026-12-10, plus compiling.
  - `cargo clean` does it.
- **`~/.cargo/registry`** (downloaded crate sources): cargo downloads them again on the next build, which needs the
  network.
- **Keep these:**
  - **`~/Work/miercuri` and `~/Work/proiect_miercuri`:** `cargo xtask assets fetch` copies the two station archives
    from them (`twin/DIGITAL_TWIN.vcmx` and `course/twin/DIGITAL_TWIN.vcmx`), checked by hash.
  - **`~/Work/megatron` and `~/Work/ai-ur5`:** the read-only v1 references. Step 9 (jog parity) and M5 (the trainer)
    copy from them.
- **`.local/`** (86 MB) can go too. `cargo xtask assets fetch` restores it: Menagerie from GitHub at `370c439`, plus
  the archives from the folders above.

### Resuming, in order

1. Read AGENTS.md, this file, and [M1's plan](../M1-operator-console.md). The milestone plan wins over VISION.md.
2. If `.local/` is missing, run `cargo xtask assets fetch`.
3. Run `cargo xtask check`. From clean it takes about 15 minutes. Keep at least 15 GB free before starting.
4. Plan step 3 in `03-…md` (plan file, then build without waiting), then build, gate, fill in the Results, and make one
   commit: `M1 step 3: …`, ending with the `Co-Authored-By:` trailer.

### What's next: step 3, `ArmBackend`, `SimBackend`, `ArmRuntime` (§5.1, §5.2)

- **New crate `crates/vision-core`** (lib + bin). Step 3 builds `src/arm/`: the backend trait as §5.2 gives it,
  `SimBackend`, and the `ArmRuntime` control thread (`arm-<id>`, a fixed period, 2 ms by default).
- **Build on `vision-safety`:** `Arm<Disconnected | Monitoring | Armed>`, `Arm::arm(ArmToken, at)`,
  `Arm<Armed>::servo(target, dt) -> Verdict` (the shield), and `stop() -> StopRamp`. The joint speed and acceleration
  caps are the shield's `Limits`, not `ArmDef`'s; `vision_proto::v1::ArmInfo` will report them from there.
- **Handoff crates:**
  - not in the lockfile yet: `rtrb` (command queue), `arc-swap` (latest snapshot), `triple_buffer` (jog slot);
  - already there: `crossbeam-channel`, `parking_lot`, `tracing`, `toml`, `proptest`, `criterion`, `rustls` and
    `tokio-rustls`.

  Adding a crate is fine. Check first that the lockfile's existing versions don't move: derive the lockfile in a scratch
  worktree with `cargo update --workspace --offline`, or compare `git diff Cargo.lock`.
- **§5.1's rules to test** (with an injected clock):
  - STOP is an `AtomicBool` per arm plus a global one, checked every tick and never queued;
  - the command queue's capacity is 8, and a full queue is an error;
  - nothing allocates in the loop (the counting allocator comes in M3, but keep buffers preallocated now);
  - the sim backend is deterministic given its inputs, so step 9 can replay fixture time.
- **`vision-core` denies** `clippy::unwrap_used` and `expect_used` (conventions), as well as the usual crate-level
  `indexing_slicing` and `panic`.

### Later steps, and what each must remember

- **Step 4 (motion):**
  - the core's 250 ms heartbeat watchdog and 100 ms gap rule;
  - after a solver stop the press stays latched, so a fresh press is needed. The console's half is
    `JogInput::stop_all` and the stall rule from step 1.
  - Jog speeds are megatron's 10, 25 and 50 mm/s. Vision's 60°/s joint cap is stricter than megatron's 3° per 20 ms;
    report the difference.
- **Step 5 (station guard):** `vision-station`'s `update`/`detect` take about 6 µs per call (M0 benchmark). Pairs in
  contact at a motion's start are listed, not blocking. `warn` mode is for step 9.
- **Step 6 (the API):**
  - implement `vision_proto::v1::*_server` traits, and use `vision_proto::convert`, which refuses malformed values;
  - the session goes in `SESSION_HEADER`, and the token in `AUTH_HEADER` for LAN mode;
  - the console's gRPC worker replaces the step 1 recorder and must return when its inbox closes, because dropping
    the bridge waits for it.
  - tonic's transport and TLS features are already built for Rerun.
- **Step 7 (telemetry):** through `vision-telemetry` (M0 step 15), with simulated and commanded data on their own
  paths (invariant 3).
- **Step 8 (the console):** §5.7's layout, built on step 1's `Around`, `JogInput` and `Bridge`. Panel tests call
  `vision_viewer::apply_style` first.
- **Step 9 (jog parity):** megatron's 93 sessions. M0's `cargo xtask jog-replay` already replays them through the IK;
  step 9 replays them through `ArmRuntime` instead.
- **Step 10:** STOP latency p50/p99 over 1000 trials, and the loop period histogram, in `docs/reports/M1.md`.
- **Step 11:** waits for a second machine; decision 0007 (Rerun exposure).

### Learned the hard way (keep in mind)

- **Disk:**
  - Each `cargo … -p` selection that resolves different Rerun or egui features builds another copy of the viewer
    stack (6–13 GB). Prefer `cargo xtask check`, and watch `du -sh target` and `df -h /`.
  - `-p vision-proto` alone is cheap: no viewer.
  - Never turn on an egui feature for tests (for example `default_fonts`); use `vision_viewer::apply_style` instead.
- **Reports are written with `xtask::write_atomic`:** tests read them while other tests rewrite them.
- **Mutation checks:**
  - Apply each mutation with a short script, run the one test file, then restore the file and its mtime.
  - For a file a `build.rs` reads (the `.proto` files), touch it after restoring, or cargo may keep code generated
    from the mutated version.
- **egui merges repaint requests** while one is pending, so count pending repaints (`has_requested_repaint`), not
  callbacks.
- **A bridge test that holds the worker paused must release it before the bridge drops,** because drop waits for the
  worker. Keep paused bridges in a struct whose fields drop the go signal first.
- **Everything in [M0's handover](../M0-steps/README.md#handover-2026-12-08-where-to-pick-up) still applies:**
  - the v1 repositories are read-only (`git --no-optional-locks`);
  - no network addresses in any output: mask digits with `#`;
  - `config/station.toml` is hand-maintained.

## Steps

| # | Step | Status | Notes for later steps |
|---|---|---|---|
| 1 | [Console spike, decision 0006](01-console-spike.md) | built 2026-12-09 | `vision-viewer` holds every viewer call (`Around`, `ViewerApp`, `run_with`, `apply_style`). `vision-console` has the jog input rules (`input.rs`), the tokio bridge (`bridge.rs`) and test-driven panels. Step 6 replaces the recorder worker with the gRPC client; step 8 the panels with §5.7's layout. |
| 2 | [`vision-proto`, the gRPC API](02-proto.md) | built 2026-12-09; committed 2026-12-11 **without a final gate** (see the handover) | `vision_proto::v1` (clients and server traits, no transport: bring tonic's `transport` feature), `convert` (refuses malformed values), `SESSION_HEADER`/`AUTH_HEADER`. Changing a `.proto`: the lint test needs a comment on everything and SI units. Frames are `vision_types::Frame` strings. |
| 3 | `ArmBackend`, `SimBackend`, `ArmRuntime` | planned | |
| 4 | Motion: jog, deadman, MoveJ, MoveL, home, STOP, speed | planned | The core's 250 ms watchdog and the latched press after a solver stop (step 1's input keeps the console's half). |
| 5 | Station guard and collision policy | planned | |
| 6 | API: sessions, leases, auth, services | planned | The gRPC worker must return when its inbox closes (decision 0006). |
| 7 | Telemetry pump | planned | |
| 8 | Console | planned | Builds on step 1's `Around`, `JogInput` and `Bridge`. |
| 9 | Jog parity with megatron's fixtures | planned | |
| 10 | Latency measurements, `M1.md` | planned | |
| 11 | LAN check, decision 0007 | waits for a second machine | |
