# M0 · Step 17: `xtask demo-rrd`, and the jog replay through Vision's IK

**Status:** planned 2026-12-07 and built without waiting for approval, as you asked during step 15. Review it with
the Results.
**Milestone plan:** [M0 §6, row 17](../M0-foundations.md#6-work-breakdown), [§7](../M0-foundations.md#7-tests)
("IK accept/reject on jog fixtures"), [§8](../M0-foundations.md#8-gate) (the jog and viewer boxes), and the
carry-overs in the [step index](README.md).

## Goal

A demo recording of the station, made by Vision's own code, and the §7 jog comparison. Done when:
- **Replay:** megatron's 93 recorded jog sessions are replayed through Vision's IK, tick by tick.
- **Agreement:** while both megatron and Vision continue, the TCP positions agree within 0.1 mm per tick. Every tick
  where one stops and the other doesn't is listed with its reason.
- **Demo:** `runs/demo/station.rrd` holds the station, every arm at its saved pose, and the jog replays as simulated
  data. `vision-viewer` opens it with the blueprint, and the jog paths are visible.

## megatron's jog (read in `megatron/src/simulation/{engine,kinematics}.ts`, read-only)

- **Start:** a jog command fixes the target to the current tool pose.
- **Each tick:**
  - the target moves `direction × speed × elapsed` along the station axis, with its orientation kept;
  - `inverseKinematics` runs from the current joints. It is a DLS with a finite-difference Jacobian (0.001°), damping
    0.0025, orientation weight 150, at most 45 iterations, and each joint's step clamped to ±1° and to its limits;
  - it converges when the position error is under 0.02 mm and the rotation error under 1e-4 rad;
  - the answer is refused if any joint moved more than 3° from the tick's start;
  - a refusal stops the jog ("unreachable target, joint limit, or singularity").
- **Input:** the jog stops when the last heartbeat is more than 250 ms old, or a tick's `elapsed` is over 100 ms or
  not positive. That is invariant 4's jog watchdog.

## Vision's replay (`xtask/src/jog.rs`)

For each session file (`assets/oracle/jog/*.json`):
- **Arm and start:** the arm is found through `Converted.ids`, as in step 14's comparison. Its joints at tick 0 are
  megatron's, mapped by decision 0003: `q_dh = q_vc` in radians.
- **Start check:** the tick-0 TCP must equal megatron's recorded position within 1e-6 mm. That checks the mapping and
  the tool before any comparison.
- **Ticks:** the same times, and the same heartbeats (the header gives their period and count), drive the same input
  rule.
- **IK:** `Kinematics::ik_dls` with the arm's limits, seeded with the current joints. Its tolerances are megatron's
  (2e-5 m, 1e-4 rad), with 100 iterations and a 0.25 rad step cap.
  - Vision continues when the solve converges within the limits.
  - It applies no 3° rule of its own: in M1 the shield's velocity caps take that role.
- **Outcome per tick:** the joints, the TCP (mm, world), jogging or not, and why it stopped.

**Comparison per tick** (`docs/reports/jog-replay.md`):
- **Both continue:** the TCP distance is recorded. Over 0.1 mm fails.
- **Stopped by input** (heartbeat or elapsed): both must stop on the same tick. Any difference fails.
- **One stops on IK:** the tick is listed with a category, from what the replay measures there:
  - "megatron's 3° rule": Vision's step that tick was over 3° on some joint;
  - "megatron's solver gave up": Vision converged with steps of at most 3°. The usual cause is megatron's 45 iterations
    of ±1° with a finite-difference Jacobian;
  - "Vision's solver gave up": Vision stopped first. That is unexplained, so it fails, unless the replay shows a joint
    at its limit.
- **After a stop,** the session's later ticks aren't compared: the two states have diverged.

**Report:**
- one row per session: ticks, ticks where both continue, the largest TCP distance, the stop tick on each side, and the
  category;
- totals;
- exit code 1 on anything unexplained.
- It is deterministic and committed, and a test checks that it is current.

## The demo (`xtask demo-rrd`)

- **Command:** `cargo xtask demo-rrd [--out <path>]` writes `runs/demo/station.rrd` (gitignored) with
  `vision-telemetry` (no gRPC). It needs `.local/` (the archive, for the megatron id map, and Menagerie).
- **At t = 0:** every arm at its saved (home) pose, as `simulated`. The session event says "demo: station and jog
  replays (simulated)".
- **Then each session in turn,** 3 s apart: Vision's replayed joints for the moving arm as `simulated`, the collision
  state each tick (`Station::detect` on the replayed joints), and an event when the jog starts and stops.
- **Output:** it prints the file's size and the number of samples.
- Nothing is measured, so no source is `measured` (invariant 3).

## Files

- `xtask/src/jog.rs` (replay, comparison, report), `xtask/src/demo.rs` (the recording).
- `xtask/src/cli.rs`: `DemoRrd { out }` and `Jog` (`cargo xtask jog-replay`, which writes the report and exits 1 on
  anything unexplained). `xtask/src/main.rs`.
- `xtask/Cargo.toml`:
  - adds `vision-telemetry`;
  - for tests, the Rerun decoder crates at `=0.43.2`.
- `xtask/tests/jog.rs`, `xtask/tests/demo.rs`.
- `docs/reports/jog-replay.md` (generated), AGENTS.md's command table, this file's Results, the step index.

## Tests

**`jog.rs`:**
- **Tick 0:** equals megatron's TCP within 1e-6 mm for every session.
- **The input rule:** a synthetic session with a heartbeat gap stops on the tick past 250 ms; elapsed 101 ms stops; 0
  stops; 100 ms with heartbeats continues.
- **Categories:** a synthetic tick where Vision steps 4° is "megatron's 3° rule". A Vision stop with no joint at a limit
  is unexplained.
- **The committed report is current,** and `jog-replay` exits 0.
- **Agreement:** the 0.1 mm bound holds on every tick where both continue.

**`demo.rs`:**
- `demo-rrd --out <temp>` writes a recording.
- Decoded, it has the station, all 5 arms' `simulated` meshes, joint plots, TCP trails for the arms that jogged, and
  collision states.
- It has no `measured`, `commanded` or `planned` path.

**By hand:**
- `vision-viewer runs/demo/station.rrd` opens, and a screenshot shows the station, 5 arms, the blueprint's tabs and the
  jog trails.
- This closes step 16's window check for §8's viewer box.

**Hand checks** (mutations):
- the mapping without the degrees-to-radians conversion (tick 0 fails);
- the input rule at 260 ms instead of 250;
- an unexplained stop counted as explained.

## Done when

- [x] The replay agrees within 0.1 mm wherever both continue, and every stop difference is explained.
- [x] `runs/demo/station.rrd` is written and opens in `vision-viewer`, with the jog paths visible (the window checked
  by you on 2026-12-08; step 16's Results).
- [x] `cargo xtask check` is green; Results filled in; one commit on `m0`.

## Results

Built 2026-12-07 as planned.

**What was built:**
- **`xtask/src/jog.rs`:** `Session`, `replay`, `compare`, `report`, `run`, and `cargo xtask jog-replay`.
- **`xtask/src/demo.rs`:** `cargo xtask demo-rrd`.
- **`compare::megatron_station` and `compare::vision_station`:** factored out of step 14's `compare::run`, which
  uses them.
- **`docs/reports/jog-replay.md`:** generated and committed, and added to the address scan of committed outputs.

**Measured** (`cargo xtask jog-replay`, and the tests):

| What | Result |
|---|---|
| Sessions, ticks | 93, 9,324 |
| Ticks where both continue | 9,321 |
| Largest TCP distance while both continue | 0.019254 mm (bound 0.1 mm), in `stop_unreachable` |
| Largest tick-0 distance | 5.2e-13 mm (bound 1e-6 mm) |
| Sessions whose stop tick differs | **0** |
| Scripted stops | `stop_elapsed` and `stop_heartbeat_gap` stop on input on the same tick on both sides (11 and 21); `stop_unreachable` stops on IK on the same tick (292) |
| `runs/demo/station.rrd` | 32.8 MB: 93 sessions, 9,515 joint samples, 9,417 collision states |

- **Tests:** `jog.rs` 6 and `demo.rs` 1, all passing.

**Hand checks** (steps 16 and 17, one run). Each mutation was applied to the source, the tests were run, and the
source was restored and touched:

| Mutation | Red tests |
|---|---|
| (16) `parse_args` accepting an `http://` URL | `connect_takes_only_rerun_urls` |
| (16) the default not the local server (`0.0.0.0`) | `no_arguments_connect_to_telemetrys_local_server` |
| (17) the joints without degrees-to-radians | `every_session_starts_on_megatrons_tcp`, `while_both_continue_…`, `the_committed_report_is_current`, `jog_replay_exits_0` |
| (17) the input rule at 260 ms instead of 250 | `the_input_rule_is_megatrons`, `while_both_continue_…`, `the_committed_report_is_current` |
| (17) an unexplained Vision stop counted as explained | `stop_differences_get_a_category_or_fail`, `the_committed_report_is_current` |

`jog_replay_exits_0` runs the binary, which rewrites `docs/reports/jog-replay.md`. Under a mutation it rewrote the
committed report, so the report was regenerated afterwards from the restored code.

**Differs from the plan:**
- **No stop differences at all.** The plan expected some ticks where megatron's 3° rule or its 45-iteration solver
  stops a jog that Vision's IK continues, or the reverse. On all 93 recorded sessions both sides stop on the same
  tick, so the report's "Why they differ" column is empty.
  - The categories exist and are tested on synthetic sessions, ready for jogs that reach them.
  - §8's jog box lists no differences to explain, and M0.md (step 18) says so.
- **The window check** was done by you on 2026-12-08, after this step's commit (step 16's Results).

**Notes for step 18:**
- §8's jog box can be ticked from this report.
- The viewer box waits for the window check.
