# M0 · Step 4: UR10e MuJoCo fixture

**Status:** approved and built 2026-12-03.
**Milestone plan:** [M0 §6, row 4](../M0-foundations.md#6-work-breakdown) and [§5.2](../M0-foundations.md#52-ur-kinematics-copied).

## Goal

Vision's UR10e kinematics are checked against MuJoCo the way ai-ur5 checked the UR5e: an exporter records flange and
TCP poses from Menagerie's `universal_robots_ur10e` at 130 joint vectors, the fixture is committed, and Rust tests
compare FK and IK with it. Done when Vision's FK matches MuJoCo's UR10e TCP within 1e-6 m over the fixture (the M0
gate).

## Finding: Menagerie's UR10e flange site is 17 mm short

Step 3 found that Menagerie's UR10e puts `attachment_site` 0.1 m past wrist 3, where UR's d6 is 0.11655 m. Checked
during this plan, on Menagerie at the pinned commit `370c439` (which is also the UR10e model's latest version on
`main`):

| | UR's DH d6 | URDF Menagerie was derived from (`wrist_3_length`) | Menagerie's wrist-3 mesh ends at | Menagerie's `attachment_site` |
|---|---|---|---|---|
| UR5e | 0.0996 | 0.100 | 0.0989 | 0.100 |
| UR10e | 0.11655 | **0.117** | **0.1168** | **0.100** |

- Menagerie's README says the UR10e was converted from ros-industrial's `ur_e_description` URDF (kinetic-devel). That
  URDF's `ur10e.urdf.xacro` has `d6 = 0.117` and puts `tool0` at `(0, wrist_3_length, 0)` in `wrist_3_link`. Every
  other UR10e length in Menagerie matches it (0.181, 0.176, 0.613, 0.137, 0.571, 0.135, 0.120).
- The wrist-3 mesh's furthest vertex along the flange axis is at 0.1168 m, so the flange face is where the URDF and UR
  say it is.
- Only the site is off: 0.100 is the UR5e's value. A tool attached to Menagerie's UR10e `attachment_site` would sit
  17 mm inside the wrist.

**What Vision does about it:** it uses the geometry, not the site.
- `DhParams::UR10E_MENAGERIE` = d1 0.181, a2 −0.613, a3 −0.571, d4 0.174 (0.176 − 0.137 + 0.135), d5 0.120,
  **d6 0.117**: the URDF's values, which are also Menagerie's body chain and meshes.
- The exporter adds its own `flange` site at `(0, 0.117, 0)` in `wrist_3_link`, with `attachment_site`'s orientation,
  and records both sites. A test pins the difference: `attachment_site` = flange · Tz(−0.017) on every sample. If
  Menagerie ever fixes the site, re-exporting makes that test fail and points here.
- The M4 plan gets a note: the twin attaches the UR10e's tool at this corrected flange site, not at `attachment_site`.

It costs one constant and one site to reverse, so I propose no decision record. The constant's doc comment, the test
and this file record why.

## Files

| File | Contents |
|---|---|
| `crates/ur-kinematics/tools/export_mujoco_fixture.py` | The exporter, adapted from `ai-ur5/scripts/export_kinematics_fixtures.py` (below). It lives next to the fixtures it writes, and the crate's PROVENANCE.md covers it. |
| `crates/ur-kinematics/tests/fixtures/mujoco_ur10e_fk.json` | Its output for the UR10e, committed. |
| `crates/ur-kinematics/src/dh.rs` | `DhParams::UR10E_MENAGERIE`, with the finding in its doc comment. |
| `crates/ur-kinematics/tests/mujoco_ur10e.rs` | The fixture tests (below). |
| `crates/ur-kinematics/tests/common/mod.rs` | A fixture loader. `MODELS` gains `UR10E_MENAGERIE`, so the property and zero-allocation tests cover it too. |
| `crates/ur-kinematics/tests/models.rs` | `UR10E_MENAGERIE` in the zero-pose and "every model differs" tests, its properties, and a test that it equals the URDF's values. |
| `crates/ur-kinematics/PROVENANCE.md` | The exporter moves from "Not copied" to the `## Files` table as `changed`, and the `src/dh.rs` row mentions the new constant. |
| `docs/milestones/M0-foundations.md`, `docs/milestones/M4-physics-twin.md` | §5.2 records the outcome; M4 gets the flange-site note. |

## The exporter

ai-ur5's script builds its scene through `ur5lab` (Playground's asset fetcher, the 2F-85 gripper, the wrist camera).
Vision's version needs only `mujoco` and `numpy`:
- **Model:** `--menagerie <dir>`, a Menagerie checkout. The script refuses a checkout whose `git rev-parse HEAD` isn't
  the pinned commit `370c43965323c0944b433b202aac5058b5f907a9`. `--arm ur5e|ur10e` picks
  `universal_robots_<arm>/<arm>.xml`, loaded with `mujoco.MjSpec`.
- **Sites:** `flange` is `attachment_site` for the UR5e, and the corrected site above for the UR10e. `tcp` is a site at
  flange · tool, with the offset, tilted tool that `properties.rs` uses (0.01, −0.02, 0.1558 m; rotation vector
  0.1, −0.2, −π/2), so `Kinematics::with_tool` is checked against MuJoCo too. (Menagerie has no RG2/RG6 for the real
  station's grippers, and the test only needs some rigid tool.)
- **Samples:** unchanged from ai-ur5: the ready pose (0, −π/2, π/2, −π/2, −π/2, 0), all zeros, then 128 uniform draws
  over the model's joint ranges with seed 0, for 130 in all. Poses are base-frame `{p, R}` with `R` row-major, as before.
  Each UR10e sample also records `attachment_site`.
- **Output format:** the same as `mujoco_ur5e_fk.json` (one sample per line), plus `generator`, `arm` and `flange_site`
  (where the flange was put, and why) at the top.
- **Run once, by hand,** with ai-ur5's venv, which is read-only use (Python 3.13.18, MuJoCo 4.0.1, numpy 2.5.5):
  `~/Work/ai-ur5/.venv/bin/python -I -B crates/ur-kinematics/tools/export_mujoco_fixture.py --arm ur10e --menagerie .local/menagerie`.
  `-B` writes no bytecode into the venv. `-I` ignores the environment and the script's folder.
- **The Menagerie checkout** goes in the gitignored `.local/menagerie/`, where M0 §5.6 puts it. It is a sparse, shallow
  clone at the pinned commit, made by hand now with the git commands recorded in Results. Step 11 automates it as
  `cargo xtask assets fetch`.

## Tests

In `tests/mujoco_ur10e.rs`, run by `cargo xtask check` like every other test:

| Test | Checks |
|---|---|
| fixture metadata | arm `ur10e`, Menagerie commit `370c439…`, MuJoCo 4.0.1, 130 samples; the recorded tool equals the exporter's tool within 1e-12 |
| FK matches MuJoCo | `UR10E_MENAGERIE` with the tool: flange and TCP within 1e-9 m and 1e-9 rad on every sample. That is tighter than the gate's 1e-6 m. ai-ur5's UR5e test uses 1e-9, and the measured worst case is recorded in Results. |
| Menagerie's site is 17 mm short | `attachment_site` = FK flange · Tz(−0.017) within 1e-12 on every sample |
| nominal UR10e vs MuJoCo | `DhParams::UR10E` against the flange: position within a bound measured from the fixture (rounded up to 0.1 mm and recorded; ai-ur5's UR5e equivalent is 1.5 mm), orientation within 1e-12 (same joint axes) |
| analytic IK recovers the joints | `ik` contains every recorded `q` (mod 2π, 1e-7); `ik_nearest` seeded with `q` and `JointLimits::UR10E` returns it (1e-7) |

In `tests/models.rs`: `UR10E_MENAGERIE` equals the URDF's properties (with d4 computed from its three offsets). Its zero
pose is (−1.184, −0.291, 0.061) m. The 7 properties run on it, 2000 cases each. The zero-allocation test covers it
through `MODELS`.

**Hand checks, done once and recorded in Results:**
1. **The exporter against ai-ur5.** `--arm ur5e` must give exactly the joint vectors of ai-ur5's committed
   `mujoco_ur5e_fk.json`, and flange poses within 1e-12. That checks the sample order, the joint mapping, the site
   reading and the row-major `R` against an independent fixture.
2. **Determinism.** Running `--arm ur10e` twice gives byte-identical files (SHA-256 recorded).
3. **Deliberate failures** in a scratch copy, each failing at **test**: `UR10E_MENAGERIE.d6` set to Menagerie's 0.100;
   one recorded flange `p` changed by 1 µm in the fixture.

## Done when

- [x] You have approved this plan.
- [x] `mujoco_ur10e_fk.json` is committed, and Vision's FK matches its TCP within 1e-6 m (asserted at 1e-9).
- [x] The tests above pass, and `cargo xtask check` is green.
- [x] The hand checks give the expected results.
- [x] The "Results" section below is filled in, and the step is one commit on `m0`.

## Not in this step

- `cargo xtask assets fetch` (step 11). This step fetches Menagerie by hand once.
- A Python test that the fixture still matches the scene, as ai-ur5's `tests/test_kinematics_fixtures.py` does. Vision
  has no Python test setup until the trainer (M5). The committed fixture plus the determinism check cover it for now.
- Reporting the site to Menagerie upstream. That's a public issue on their repository, so it's your call; I can draft
  it.
- The real UR10e's calibration (M3): the lab arm's `calibration.conf` deltas on top of the nominal DH.

## Results

Built 2026-12-03.

**What exists:** `DhParams::UR10E_MENAGERIE`; the exporter `crates/ur-kinematics/tools/export_mujoco_fixture.py`; the
fixture `tests/fixtures/mujoco_ur10e_fk.json` (130 samples, 121,937 bytes, SHA-256
`45d3bdb6c82a3a5c616c46d81b8567a4e9f135171cc581c7eae6260d27f5432d`); `tests/mujoco_ur10e.rs`; a fixture loader in
`tests/common/mod.rs`. PROVENANCE.md lists the exporter as a changed copy of ai-ur5's script and the fixture as Vision's
own. M0 §5.2 records the outcome; M4 §5.3 says where the UR10e's tool goes.

**The Menagerie checkout,** by hand, into the gitignored `.local/menagerie/`:

```sh
git init .local/menagerie
git -C .local/menagerie remote add origin https://github.com/google-deepmind/mujoco_menagerie.git
git -C .local/menagerie sparse-checkout set universal_robots_ur5e universal_robots_ur10e
git -C .local/menagerie fetch --depth 1 --filter=blob:none origin 370c43965323c0944b433b202aac5058b5f907a9
git -C .local/menagerie checkout FETCH_HEAD
```

**Measured:**

| What | Result |
|---|---|
| Vision FK (`UR10E_MENAGERIE` + tool) vs MuJoCo, worst over 130 samples | flange 8.89e-16 m, 8.54e-16 rad; TCP 9.16e-16 m, 1.01e-15 rad (gate: 1e-6 m; asserted: 1e-9) |
| Menagerie's `attachment_site` vs FK flange · Tz(−0.017) | within 1e-12 on every sample |
| Nominal `UR10E` vs MuJoCo's flange, worst over 130 samples | **1.531 mm**, 8.54e-16 rad. Asserted < 1.6 mm. The six rounding differences sum to 1.9 mm, so no configuration can exceed that. |
| Analytic IK | every recorded `q` among `ik`'s solutions, and `ik_nearest` returns it, within 1e-7 |
| 7 properties on `UR10E_MENAGERIE`, `PROPTEST_CASES=2000000`, release | all pass, 11.99 s |

**Hand checks:**
1. **The exporter against ai-ur5:** `--arm ur5e` gave the same 130 joint vectors as ai-ur5's `mujoco_ur5e_fk.json`
   (exactly equal) and the same joint ranges, and flange poses within **1.1e-16** (the worst element of `p` or `R`).
2. **Determinism:** two `--arm ur10e` runs gave byte-identical files (`cmp`), SHA-256 `45d3bdb6…5432d`.
3. **Deliberate failures,** in a scratch copy with its own target directory; each exit code 1, at **test**:

| Change | Failed tests |
|---|---|
| `UR10E_MENAGERIE.d6` = 0.100 (Menagerie's site) | `models.rs`: `ur10e_menagerie_matches_its_urdf`, `zero_pose_is_the_closed_form`. `cargo test` stops at the first failing file, so `mujoco_ur10e.rs` was then run alone: FK off by **17.0 mm**, IK and the attachment-site test fail too. |
| one recorded flange `p.x` moved by 1 µm (sample 6) | `fk_matches_mujoco_with_menagerie_geometry` ("flange: 1.00e-6 m") |

**Different from the plan:**
- **The nominal bound came from the measurement,** as planned, but the test was first written with a guessed 1.2 mm,
  which failed at 1.531 mm; it now asserts 1.6 mm, the measurement rounded up to 0.1 mm.
- **`MODELS` includes `UR10E_MENAGERIE`,** so the DLS normal-equation test covers it as well as the property and
  zero-allocation tests.
- **The exporter also refuses a Menagerie checkout with local changes,** not only one at the wrong commit, and records
  `attachment_site` for both arms (for the UR5e it is the flange).
- **The fixture tests print their measured worst cases** (`cargo test -p ur-kinematics --test mujoco_ur10e --
  --nocapture`), so the numbers above can be measured again.
- **A limitation of rule 8, found here:** it splits table rows on every `|`, so a cell can't contain one, even escaped.
  Writing the exporter's row with `ur5e\|ur10e` would have been reported as a 5-cell row; the row says "`--arm ur5e` or
  `--arm ur10e`" instead.

**Tests:** 164 in all, passing: 62 in `ur-kinematics` (13 new: `mujoco_ur10e.rs` 5, `models.rs` 8), 102 in `xtask`.

**`cargo xtask check`:** green, exit code 0. With everything built: policy 0.01 s, fmt 0.18 s, clippy 0.31 s, test
2.26 s; 2.75 s in all. In the scratch copy with an empty target directory: 30.63 s.
