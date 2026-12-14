# M0 · Step 3: Copy `ur-kinematics`

**Status:** approved and built 2026-12-03. One change at approval: the copy uses glam 0.33, the version Rerun 0.43.2
uses.
**Milestone plan:** [M0 §6, row 3](../M0-foundations.md#6-work-breakdown) and [§5.2](../M0-foundations.md#52-ur-kinematics-copied).

## Goal

ai-ur5's kinematics crate becomes `crates/ur-kinematics`, Vision's first crate, with its tests, fixture and benchmark,
and a `PROVENANCE.md` that identifies every copied file. It gains the UR10e and CB3 UR5 DH tables and the UR10e joint
limits, checked against UR's published values, and a test that proves FK, IK and DLS never allocate. The API is only
added to: nothing is renamed or removed.

## Source

`~/Work/ai-ur5/runtime/crates/kinematics/` at commit `1656393`. `runtime/` is uncommitted there, so each file is
identified by its SHA-256 alone.
- 7 source files (`lib`, `dh`, `fk`, `ik`, `dls`, `limits`, `twist`), 2 test files, 1 benchmark: 1,142 lines of Rust.
- `tests/fixtures/mujoco_ur5e_fk.json`: 130 poses from MuJoCo 4.0.1 and Menagerie `370c439`, written by
  `ai-ur5/scripts/export_kinematics_fixtures.py` (also uncommitted; its hash is recorded too, since step 4 adapts it).
- `tests/properties.proptest-regressions`: 7 saved failure seeds.
- ai-ur5's lockfile has glam 0.34.3, proptest 1.12.0, criterion 0.8.2 and serde_json 1.0.154.

**Test count.** Reading the source gives 18 tests: 13 in `tests/` (4 in `mujoco.rs`, 9 in `properties.rs`), 4 inline
in `src/` (3 in `limits.rs`, 1 in `dls.rs`) and 1 doctest. VISION.md and M0 row 3 say 14. The build first runs the
unmodified source in a scratch copy, and both docs are corrected to the measured count.

## Files

| File | Contents |
|---|---|
| `Cargo.toml` | `members = ["crates/*", "xtask"]`. Step 1's comment about the missing glob goes. |
| `crates/ur-kinematics/Cargo.toml` | Copied. `description` drops "builds for wasm32" and names the three models. `glam` goes from 0.34 to 0.33 (below). Adds the dev-dependency `allocation-counter`. The other requirements stay as they were. |
| `crates/ur-kinematics/src/*.rs` | Copied, with the changes below. `fk.rs`, `ik.rs` and `twist.rs` stay byte-identical. |
| `crates/ur-kinematics/tests/{mujoco.rs, properties.rs, properties.proptest-regressions, fixtures/mujoco_ur5e_fk.json}` | Copied unchanged. |
| `crates/ur-kinematics/benches/kinematics.rs` | Copied unchanged. Clippy compiles it (`--all-targets`); step 18 runs it. |
| `crates/ur-kinematics/tests/limits.rs` | The 3 inline tests from `src/limits.rs`, moved with their bodies unchanged. |
| `crates/ur-kinematics/tests/dls.rs` | Replaces the inline Cholesky test from `src/dls.rs` (below). |
| `crates/ur-kinematics/tests/models.rs` | New: `UR10E`, `UR5_CB3` and `JointLimits::UR10E`. |
| `crates/ur-kinematics/tests/allocation.rs` | New: the zero-allocation test. |
| `crates/ur-kinematics/tests/common/mod.rs` | Helpers shared by the new test files (pose distance, the model list, the proptest config). The copied files keep their own copies. |
| `crates/ur-kinematics/PROVENANCE.md` | Source, commit, every file's hash and status, and the list of changes. |
| `xtask/src/policy/provenance.rs`, `xtask/tests/provenance.rs` | Policy rule 8 (below). `xtask` gains `sha2`, which step 8 needs anyway for the archive hash. |
| `README.md` | Status and layout list the crate. |
| `docs/VISION.md`, `docs/milestones/M0-foundations.md` | The test count, corrected to the measured number. |

## Changes to the copied source

1. **Inline tests move to `tests/`** (policy rule 6 fails the check otherwise).
   - `limits.rs`: its 3 tests use only the public API, so they move as they are.
   - `dls.rs`: `cholesky_solves_spd_system` calls the private `solve_spd6`. Rather than make it public,
     `tests/dls.rs` tests the solver through `dls_step`. For λ > 0, `dq = Jᵀ(JJᵀ + λ²I)⁻¹e` is the unique solution of
     `(JᵀJ + λ²I) dq = Jᵀe`, so a wrong solve can't pass. The API stays unchanged, and the test covers the call the
     control loop makes.
2. **`dh.rs`:** adds `DhParams::UR10E` and `DhParams::UR5_CB3`. The struct's doc says "a UR arm" instead of "a UR
   e-Series arm".
3. **`limits.rs`:** adds `JointLimits::UR10E`.
4. **`lib.rs` and the description:** the wasm mentions go (M0 §5.2 drops the wasm32 rule). The crate docs now say why
   the crate stays small: it runs in the 500 Hz control loop from M1, and the zero-allocation test enforces that. The
   model list names the UR5e, the UR10e and the CB3 UR5.
5. **glam 0.33 instead of 0.34** (your change at approval). Rerun 0.43.2's SDK types require glam `^0.33.11`
   (`re_sdk_types`), so with 0.33 the crate's `DAffine3` is the same type the telemetry logs, and only one glam is
   built. Checked before the copy: the unmodified crate on glam 0.33.12 passes all 18 of its tests with no warnings.
6. **Nothing else.** If clippy 1.99 (ai-ur5 used 1.90) flags the copied code, the fix is made and listed in
   PROVENANCE.md.

## New constants

Checked on 2026-12-03 against UR's page "DH Parameters for calculations of kinematics and dynamics"
(universal-robots.com, last modified 2018-10-04). Each doc comment cites it.

| Constant | d1 | a2 | a3 | d4 | d5 | d6 |
|---|---|---|---|---|---|---|
| `UR5E` (existing; matches the page) | 0.1625 | −0.425 | −0.3922 | 0.1333 | 0.0997 | 0.0996 |
| `UR10E` | 0.1807 | −0.6127 | −0.57155 | 0.17415 | 0.11985 | 0.11655 |
| `UR5_CB3` (the page's "UR5") | 0.089159 | −0.425 | −0.39225 | 0.10915 | 0.09465 | 0.0823 |

The page gives the same α column (π/2, 0, 0, π/2, −π/2, 0) for all three, so the crate's fixed α table still holds.

**`JointLimits::UR10E`:** ±2π on every joint, with the elbow at ±π. These are the same numbers as `UR5E`.
- Sources: Universal Robots' `ur_description` (`config/ur10e/joint_limits.yaml`: ±360°, elbow ±180°, because the
  shoulder blocks the elbow past about ±π), and Menagerie's `ur10e.xml` at `370c439` (6.28319 and 3.1415, rounded).
- It is still a separate constant, so callers name the model, and a future difference has a place to go.

**Found while checking, for step 4.** Menagerie's UR10e rounds the DH geometry (d1 0.181, a2 0.613, a3 0.571, d4 0.174,
d5 0.12), but it puts `attachment_site` 0.1 m past wrist 3, where UR's d6 is 0.11655 m. That's a 16.55 mm difference.
Before it defines `UR10E_MENAGERIE` and the fixture's TCP, step 4 must find out whether Menagerie's flange sits
somewhere else or the model really differs.

## Zero-allocation test

**The counter.** `allocation-counter` 0.8.1 (MIT/Apache-2.0, no dependencies).
- Linking it installs a global allocator that counts per thread. `measure(|| …)` returns the counts for the closure.
- It counts every `alloc`. It doesn't override `realloc` or `alloc_zeroed`, so those go through `alloc` (the
  `GlobalAlloc` defaults) and are counted too.
- Its `unsafe` stays in the dependency; Vision's code has none.
- The counts are per thread, so tests running in parallel can't add to them. The file is still its own test binary,
  as every file in `tests/` is, so the counting allocator is linked into that binary only.

**What runs.**
- Built before measuring: 256 deterministic configurations (the benchmark's xorshift) for each of the 4 parameter sets,
  with a tilted tool; their poses; an unreachable target; a wrist-singular configuration.
- Measured, each expected to allocate 0 times: `fk`, `fk_flange`, `frames`, `jacobian`, `singularities`, `ik`,
  `ik_with_q6`, `ik_nearest`, `dls_step`, `ik_dls` (converging and not converging), `pose_error`, `rotation_log`,
  `JointLimits::{contains, clamp, closest_equivalent}` and `Jacobian::{mul, transpose_mul, rows}`.
- Every result goes through `black_box`. A failure names the function, the number of allocations and the bytes.
- `IkError`'s `Display` formats a `String`. It isn't on the control path, so it is left out; constructing the error is
  measured.

**The failing case.** The same assertion helper, given a closure that allocates (`vec![0.0; 6]`), panics with its
message (`#[should_panic(expected = …)]`), and `measure` sees exactly 1 allocation of 48 bytes. So a counter that isn't
installed can't make the test pass by counting nothing.

## Policy rule 8: provenance

AGENTS.md requires a `PROVENANCE.md` with the SHA-256 of every copied file. The v1 repositories aren't on a fresh
clone, so rule 8 checks what can be checked without them. Every `PROVENANCE.md` in a member crate has this table:

```
**Source:** `ai-ur5`, commit `1656393` (`runtime/` uncommitted: files identified by SHA-256)

## Files

| Vision path | Source path | Source SHA-256 | Status |
|---|---|---|---|
| src/fk.rs | runtime/crates/kinematics/src/fk.rs | <64 hex digits> | identical |
| src/dh.rs | runtime/crates/kinematics/src/dh.rs | <64 hex digits> | changed: adds UR10E and UR5_CB3 |
```

Checked by `cargo xtask check`, each problem a sentence that names the file and the fix:
1. There is a `**Source:**` line and a `## Files` table with exactly those four columns.
2. Each Vision path exists, relative to the `PROVENANCE.md`.
3. Each hash is 64 lowercase hex digits.
4. Each status is `identical` or `changed: <what changed>`.
5. An `identical` file's SHA-256 equals the recorded source hash. So editing a file that was copied unchanged fails the
   check until PROVENANCE.md says what changed. (If proptest saves a new failure seed to the regressions file, this is
   what flags it.)

The source hashes of `changed` files can only be checked against ai-ur5, so that is done once by hand (below).

## Tests

All automated and run by `cargo xtask check`.

| File | Tests |
|---|---|
| `mujoco.rs` (4), `properties.rs` (9), the doctest (1) | copied; pass unchanged |
| `limits.rs` (3) | moved; pass unchanged |
| `dls.rs` | proptest: random `q`, twist and λ ∈ [1e-3, 1]: the residual of `(JᵀJ + λ²I) dq − Jᵀe` is within 1e-9 of `‖Jᵀe‖` (relative). One exact singularity, `q = 0` (elbow and wrist singular at once), with λ = 0.01. |
| `models.rs` | **Constants:** each new constant equals UR's published table, with the page cited in the test. `JointLimits::UR10E` equals `ur_description`'s degrees, converted. **Zero pose:** for all 4 parameter sets, `fk_flange([0; 6])` is the closed form `(a2 + a3, −(d4 + d6), d1 − d5)` with flange axes `(x, z, −y)`: UR10e (−1.18425, −0.2907, 0.06085) m, CB3 UR5 (−0.81725, −0.19145, −0.005491) m. **Properties:** the 7 copied properties (FK/IK round trip, wrist-singularity `q6` hint, `ik_nearest` limits, Jacobian against finite differences, determinant closed form, `dls_step` follows the twist, DLS lands on an analytic solution) run for `UR10E`, `UR5_CB3` and `UR5E_MENAGERIE`, 2000 cases each, with the same `PROPTEST_CASES` override. |
| `allocation.rs` | the zero-allocation test and its failing case, above |
| `xtask/tests/provenance.rs` | good cases: no `PROVENANCE.md`; a valid one with an `identical` and a `changed` row. One failing case per rule, each breaking one thing and asserting exactly one problem with its full sentence: no `**Source:**` line; no `## Files` table; a wrong column; a missing Vision file; a 63-digit hash; an uppercase hash; status `copied`; `changed:` with nothing after it; an `identical` file whose content differs. The real-repository test then covers `ur-kinematics/PROVENANCE.md` on every run. |

The CB3 UR5 has no independent oracle in M0: only the properties and the zero pose check it. If the real arm turns out
to be a CB3, M3 checks it against the controller.

**Hand checks, done once and recorded in Results:**
1. **Baseline.** The unmodified source, copied to a scratch folder with its own workspace manifest and lockfile, passes
   `cargo test`. Its test count is recorded and replaces the "14".
2. **Hashes.** Each source file's SHA-256 is computed from ai-ur5 and written to PROVENANCE.md. `diff -r` between the
   source and the Vision crate shows only the listed changes.
3. **Deliberate failures,** each in its own scratch copy with its own target directory. Each must fail at the expected
   step, with exit code 1:
   - a `Vec` inside `fk` → **test**, with the allocation test naming `fk`;
   - one digit changed in `UR10E` → **test** (`models.rs`);
   - an edit to `src/fk.rs`, which is recorded as `identical` → **policy** (rule 8);
   - a `#[cfg(test)]` module left in `src/dls.rs` → **policy** (rule 6).

The time of `cargo xtask check` is recorded. If the proptests make it slow, I'll propose a fix in Results rather than
quietly cut the case counts.

## Done when

- [x] You have approved this plan.
- [x] The copied tests (18, if the baseline run agrees), the new constant tests and the zero-allocation test pass, and
      every sub-rule of rule 8 has a failing-case test.
- [x] `cargo xtask check` is green.
- [x] The hand checks give the expected results.
- [x] The "Results" section below is filled in, and the step is one commit on `m0`.

## Not in this step

- The UR10e MuJoCo fixture, `UR10E_MENAGERIE` and the attachment-site question above (step 4).
- Running the benchmarks (step 18). ai-ur5's README numbers were measured with rustc 1.90 and aren't copied; Vision
  measures its own.
- Velocity and acceleration limits per model belong to the shield (step 6). `ur_description` gives the UR10e's
  shoulder joints 120°/s against the UR5e's 180°/s, which step 6 needs.
- Rule 8 for the `PROVENANCE.md` files under `assets/` (oracle, station). They record outputs rather than copies, so
  their format differs; step 7 extends the rule.

## Results

Built 2026-12-03.

**What exists:** `crates/ur-kinematics` (the copy, the new constants, `tests/{limits,dls,models,allocation}.rs` and
`tests/common/mod.rs`), its `PROVENANCE.md`, and policy rule 8 in `xtask/src/policy/provenance.rs`. The workspace
members are now `crates/*` and `xtask`. `xtask` depends on `sha2` 0.11.3.

**Baseline (hand check 1).** The unmodified source, in a scratch copy with ai-ur5's own workspace manifest and lockfile
(rustc 1.90, `cargo test --release --locked`): **18 tests, all passing**: 4 inline in `src/`, 4 in `mujoco.rs`, 9 in
`properties.rs` and the doctest. VISION.md and M0 row 3 said 14; both now say 18. The same copy with only `glam = "0.33"`
(resolved to 0.33.12): 18 passing, no warnings, no code changes.

**Hashes (hand check 2).** All 14 rows of PROVENANCE.md were recomputed from `~/Work/ai-ur5` by a script and match.
`diff -r` between the source and the copy shows exactly the 5 changed files and Vision's own new files. The changed
lines are the ones listed under "Changes to the copied source", plus the clippy fix below.

**Different from the plan:**
- **`tests/properties.rs` is not byte-identical.** Clippy 1.99 flags `needless_range_loop` in its `det6` (ai-ur5's
  clippy 1.90 didn't). The loop reads one row of `m` while it writes another, so the fix is one line,
  `#[allow(clippy::needless_range_loop, reason = "…")]`, and PROVENANCE.md marks the file `changed`. The copy of
  `det6` in `tests/common/mod.rs` is rewritten without the index loop instead. Clippy also flagged one loop in the new
  `models.rs`, rewritten.
- **The DLS check's tolerance has a different form.** The plan said within 1e-9 of `‖Jᵀe‖`. Measured over 20,000 random
  configurations, twists and dampings in [1e-3, 1] on all four models: worst `‖r‖ / ‖Jᵀe‖` = 1.6e-10, but that ratio
  has no bound where `Jᵀe` is tiny near a singularity, so a randomized test with it could fail by chance. A Cholesky solve
  is backward stable, so `‖r‖ ≤ c (1 + 1/λ²) ‖e‖`. Measured c = 9.5e-16, and the test asserts c = 1e-13. A third test,
  `a_wrong_solve_fails_the_check`, shows that dq = Jᵀe (an undamped, unsolved step) misses that bound by more than 10⁶.
- **The first deliberate failure was caught earlier than planned.** A `Vec` inside `fk` failed at **policy**, because
  `src/fk.rs` is marked `identical` and rule 8 noticed the edit before the tests ran. To exercise the allocation test,
  the same `Vec` went into `dls_step` (its file is marked `changed`), which failed at **test** (below).
- **The deliberate failures ran in one scratch copy,** applied one at a time and reverted in between, with its own
  target directory, rather than one copy each. The copy was green before, and after each revert.
- **Rule 8 reports a few more cases** than the plan's five sub-rules, so nothing it can't read passes silently: an empty
  `**Source:**` line counts as missing; a `## Files` heading with no table under it; a table with no rows; a row
  without 4 cells; a path that leaves the folder (`../`). It finds `PROVENANCE.md` files anywhere in a member crate
  (hidden folders skipped), reads paths relative to each file's folder, and accepts cells in backticks.
- **More than the plan asked:** `models.rs` also checks that the four parameter sets are pairwise different and the zero
  pose of `UR5E` and `UR5E_MENAGERIE` as literals; `allocation.rs` also measures `ik_with_q6` with a hint, the failure
  paths, and `Jacobian` and `JointLimits` methods; PROVENANCE.md has a "Not copied" table (ai-ur5's workspace manifest,
  lockfile, README and fixture exporter, with hashes). AGENTS.md says that `cargo xtask check` checks PROVENANCE.md.
- **Same dependency versions as ai-ur5** apart from glam: proptest 1.12.0, criterion 0.8.2, serde_json 1.0.154, plus
  allocation-counter 0.8.1.

**Tests:** 151 in all, passing: 49 in `ur-kinematics`, 102 in `xtask`.
- `ur-kinematics`: the copied `mujoco.rs` (4), `properties.rs` (9) and doctest (1), and `limits.rs` (3, moved), which
  makes 17 of the source's 18; `dls.rs` (3) replaces the 18th. New: `models.rs` (25: 4 constant and zero-pose tests,
  then the 7 properties for each of `UR10E`, `UR5_CB3` and `UR5E_MENAGERIE`) and `allocation.rs` (4). All 7 properties
  passed on all 3 new parameter sets on the first run, with ai-ur5's tolerances unchanged.
- `xtask/tests/provenance.rs` (17): 3 good cases (no PROVENANCE.md; a valid one with an `identical` and a `changed` row
  and a second table; one in a subfolder, including an edit found there) and 14 failing cases, each asserting exactly
  one problem with its full sentence: no `**Source:**` line; an empty one; no `## Files` heading; a wrong column; a
  heading with no table; a table with no rows; a row with 3 cells; a deleted file; a `../` path; a 63-digit hash; an
  uppercase hash; status `copied`; `changed:` with nothing after it; an `identical` file that changed. The existing
  real-repository test now covers `crates/ur-kinematics/PROVENANCE.md` on every run.

**Soak.** `PROPTEST_CASES=2000000 cargo test --release` on the M1: all 28 property tests passed, 2M cases each
(`dls.rs` 3.88 s, `models.rs` 24.97 s, `properties.rs` 12.50 s; 65.6 s in all, including the build).

**Deliberate failures (hand check 3),** each exit code 1:

| Change | Failed at | Output |
|---|---|---|
| a `Vec` in `fk` | policy | `crates/ur-kinematics/PROVENANCE.md:17 says src/fk.rs is identical to its source, but its SHA-256 is now 4ad5466b…` |
| a `Vec` in `dls_step` | test | `UR5E: dls_step allocated 256 times (12288 bytes); the control loop can't afford it`, and the same for the `ik_dls` failure path (100 times) |
| `UR10E.a3` −0.57155 → −0.57165 | test | `constants_match_urs_published_tables` and `zero_pose_is_the_closed_form` panic |
| a comment added to `src/fk.rs` | policy | rule 8, as in the first row |
| `#[cfg(test)] mod tests {}` in `src/dls.rs` | policy | `crates/ur-kinematics/src/dls.rs:119 has test code (#[cfg(test)]) …` |

**`cargo xtask check`:** green, exit code 0. With everything built: policy 0.00 s, fmt 0.15 s, clippy 0.25 s, test
1.86 s; 2.27 s in all. In the scratch copy with an empty target directory: 26.25 s, including building the
dependencies.
