# M0 · Step 18: Benchmarks, and `docs/reports/M0.md`

**Status:** planned 2026-12-07 and built without waiting for approval, as you asked during step 15. Review it with
the Results.
**Milestone plan:** [M0 §6, row 18](../M0-foundations.md#6-work-breakdown), [§7](../M0-foundations.md#7-tests)
(benchmarks), [§8](../M0-foundations.md#8-gate) (the gate).

## Goal

The milestone's closing report. Done when:
- **Benchmarks:** criterion benchmarks of FK, analytic IK (all 8), `ik_nearest`, one DLS step, and the station's
  shapes and detection (5 arms and all equipment) are measured on the dev Mac.
- **Report:** `docs/reports/M0.md` holds that table, and every §8 gate box with its evidence or the reason it is open.

## Design

- **`ur-kinematics`:** its benchmarks were copied in step 3 (`benches/kinematics.rs`: FK, frames, Jacobian, analytic
  IK, `ik_nearest`, DLS step, `ik_dls`). They are kept as they are.
- **`crates/vision-station/benches/station.rs`** (new, criterion 0.8, `harness = false`), on the committed station:
  - `update` (every shape placed for 5 arms) and `detect` (broadphase and narrow phase), at the saved poses and
    cycling through 64 seeded random poses;
  - `detect_exhaustive` at the saved poses, for comparison.
- **Measurement:** `cargo bench -p ur-kinematics -p vision-station` (release, `lto = "thin"`). Each benchmark's mean
  and its 95% interval are read from criterion's `target/criterion/*/new/estimates.json`.
  - Measured with the editor's rust-analyzer idle, since steps 15–17 measured lock waits.
  - The machine (model, memory, rustc) is recorded with the numbers.
- **`cargo xtask check`** compiles the benchmarks (clippy `--all-targets`) but doesn't run them.
- **`docs/reports/M0.md`:**
  - the gate, box by box, each linked to the step, test or report that shows it;
  - the benchmark table;
  - the gate's time;
  - what is still open:
    - the viewer window check (steps 16–17);
    - decisions 0003–0005, all `proposed`;
    - Q5, asset rights;
    - the Menagerie upstream report.
- **§8's boxes** in M0-foundations.md are ticked where the evidence exists, and the open ones stay unticked with a
  pointer.

## Tests

- **Benchmarks** are measurements, not tests. Their code compiles in the gate.
- **A sanity check before timing:** the bench's random poses give a non-empty collision set on some pose and an empty
  one on another, so `detect` is timed on both paths. An assertion in the bench's setup panics otherwise.

## Done when

- [x] The benchmark table is filled with measured numbers.
- [x] `docs/reports/M0.md` covers every §8 box.
- [x] `cargo xtask check` is green; Results filled in; one commit on `m0`.

## Results

Built 2026-12-08 as planned, apart from the measurement condition below.

**What was built:**
- **`crates/vision-station/benches/station.rs`:** criterion 0.8. It times `update`, `detect`, `update` + `detect`
  and `detect_exhaustive` on the committed station (5 arms, 274 shapes).
- **`docs/reports/M0.md`:** §8 box by box with its evidence, the benchmark table, the gate's time, and what is open.
  It is added to the address scan of committed outputs.
- **§8's boxes** in M0-foundations.md: all ticked except the viewer's.

**Measured** (all of it in [M0.md](../../reports/M0.md#benchmarks)):
- FK to the TCP 82.0 ns, analytic IK (all 8) 977.5 ns, `ik_nearest` 1.463 µs, one DLS step 255.3 ns.
- The station's `update` 6.18 µs and `detect` 6.38 µs at the saved poses. `update` + `detect` at random poses
  34.9 µs. `detect_exhaustive` 46.0 µs.
- `cargo bench -p ur-kinematics -p vision-station` took 2 min 43 s, building included.
- The sanity assertions held: the saved poses are collision-free, and some random pose collides.

**Differs from the plan:**
- **The editor wasn't idle.** rust-analyzer was running during the benchmark run, and whether it was working wasn't
  checked. The intervals are narrow (under 2% wide) except `update` + `detect` at random poses (33.8–36.4 µs), so a
  rerun with the editor closed may tighten that one.
- **The gate time** quoted in M0.md is from steps 16–17 (15 min 3 s clean, 4 min 41 s warm), not a separate measured
  run with the editor idle.
