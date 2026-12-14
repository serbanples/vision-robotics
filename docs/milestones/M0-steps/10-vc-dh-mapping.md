# M0 · Step 10: Decision 0003, the VC→DH mapping, and the FK differential test

**Status:** approved 2026-12-06 ("ok implement") and built 2026-12-06. Decision 0003 is `proposed` until you accept it.
**Milestone plan:** [M0 §6, row 10](../M0-foundations.md#6-work-breakdown), [§5.5](../M0-foundations.md#55-vision-station)
("Kinematics source of truth"), the FK differential test in [§7](../M0-foundations.md#7-tests), and the risk row for
0003 in [§9](../M0-foundations.md#9-risks-and-spikes).

## Goal

Vision drives each arm with UR's DH kinematics (`ur-kinematics`), while megatron used the Visual Components joint
chain recovered from the archive. This step finds the mapping between the two, records it in decision 0003 with the
measured agreement, and adds a test that asserts that agreement over megatron's 10,000 FK samples. Done when:
- decision 0003 states the mapping and the measured per-arm agreement;
- a test over all 10,000 samples in `assets/oracle/fk-samples.json` asserts the recorded tolerance, for all 5 arms;
- `vision-vcmx` can check any imported robot's chain against its DH model, so step 12 can refuse a chain that doesn't
  match.

## What a look at the data showed (during this plan)

M0 §5.5 planned a numerical least-squares fit of a base transform and per-joint zero offsets. Before writing this plan
I compared the chains with a throwaway script (not committed; the step's tests re-measure everything, and only their
numbers go into the docs). It showed that no fit is needed. The mapping is exact, and has a closed form:

- **The chains are UR-nominal.** megatron's VC offsets hold UR's published DH lengths. For the UR5e they are d1 162.5,
  a2 425, a3 392.2, d4 133.3, d5 99.7 and d6 99.6 mm; for the UR10e, 180.7, 612.7, 571.55, 174.15, 119.85 and 116.55.
  These are `DhParams::UR5E` and `DhParams::UR10E`.
- **Joints map one to one:** `q_dh = deg→rad(q_vc)`, with no sign change and no zero offset. VC's per-joint `sign`
  (−1 on joints 2–5) only compensates for which way VC's Y and X axes point. megatron's joint values are already in
  UR's convention: the saved poses are UR's home-like `[-90, -90, -90, -90, 90, 0]`.
- **The base frames coincide:** `T_vcbase_dhbase` is the identity.
- **The flanges differ by a fixed quarter turn:** `T_vcflange = T_dhflange · Rz(+90°)`. This is a missing piece of
  §5.5's plan, which had no flange term.
- With this mapping, the two agreed to about 1e-12 mm over a few hundred random poses for one UR5e and the UR10e. A
  search over sign and quarter-turn combinations found no other candidate that fits as exactly. The tests below
  measure the agreement properly.

So the step becomes: write the mapping down, verify it on every sample and every arm, show that each part of it is
necessary, and give the importer a check for it.

## Files

| File | Contents |
|---|---|
| `docs/decisions/0003-vc-to-dh-mapping.md` | The decision (format below), with the measured numbers. Status `proposed`; `accepted <date>` once you agree. Linked from the decisions index. |
| `crates/vision-vcmx/src/kinematics.rs` | `vc_fk`, `VcDhMapping`, `check_chain` (below). |
| `crates/vision-vcmx/Cargo.toml` | Depends on `ur-kinematics` (workspace path) and `glam` 0.33 (already used by `ur-kinematics`). |
| `crates/vision-vcmx/PROVENANCE.md` | A row for `vc_fk`: a port of `forwardKinematics` in megatron's `src/simulation/kinematics.ts` (commit `429418c`, SHA-256 `a2c8b83c…`, in full in the row). |
| `crates/vision-vcmx/tests/dh_mapping.rs` | The tests below. They read only `assets/oracle/`, so they run on any checkout without `.local/`. |
| `docs/milestones/M0-foundations.md` | §5.5's mapping task and §9's 0003 row are updated to the closed form, including the flange term. |
| Step index and this file's Results | As usual. |

## Design

**`vc_fk(robot: &StationRobot, q_deg: &[f64; 6]) -> Matrix4`:** megatron's `forwardKinematics`, ported. Start from
`base`, then for each joint multiply by its `offset`, then by a rotation about its axis through `deg→rad(q·sign)`. It
uses step 9's three.js `Matrix4`, so it can reproduce megatron's samples to the last bit. It works in millimetres.

**`VcDhMapping`:** the mapping as data, so the decision record, the importer and the tests share one definition:
- `joint_sign: [f64; 6]` and `joint_zero: [f64; 6]` (radians): `q_dh[i] = joint_sign[i]·deg→rad(q_vc[i]) +
  joint_zero[i]`;
- `base: DAffine3` (`T_vcbase_dhbase`);
- `flange: DAffine3` (`T_dhflange_vcflange`).

The constant `VcDhMapping::UR` holds signs of 1, zeros of 0, an identity base and `Rz(+90°)` for the flange. It applies
to both models. Methods:
- `joints_to_dh(&[f64; 6]) -> Joints`;
- `vc_flange(&Kinematics, t_world_vcbase, q_vc) -> DAffine3` (in metres): `T_world_vcbase · base · FK_dh(q_dh) ·
  flange`.

**`check_chain(robot: &StationRobot, dh: &DhParams, mapping: &VcDhMapping) -> ChainAgreement`:** compares `vc_fk`
with the mapped DH at a fixed set of 64 joint vectors. They come from a small deterministic generator in the code, so
there is no random-number dependency, and they cover the whole ±360° range. It returns the largest position difference
(mm) and the largest rotation difference (rad, the angle of `R_vcᵀ·R_dh`), each with the pose where it occurred.
Step 12's importer calls it for every robot and refuses a robot outside the tolerance from decision 0003. The model is
picked from `RobotModelID` there; this step passes the `DhParams` in.

**Tolerance:** set from the measurement. The test asserts that the agreement is within the tolerance recorded in
decision 0003. The tolerance will be the measured maximum rounded up to the next power of ten, and at most the station
tolerance from step 9 (1e-6 mm). If the measurement comes out larger than that, the plan's fallback applies: record
the differences and report them instead of asserting (§9). I'll tell you before taking that route.

## Decision record 0003 (outline)

- **Context:**
  - megatron's VC chain (per-joint offset, axis `Z Y Y Y X Z`, sign, degrees, mm);
  - Vision's DH (`ur-kinematics`, metres, radians);
  - the oracle (`fk-samples.json`: 2,000 samples per arm, uniform within ±360°);
  - the measured numbers from this step's tests.
- **Options:**
  1. M0's plan: a numerical least-squares fit of base and zeros per arm;
  2. a closed-form mapping read from the chain's structure, verified on every sample;
  3. keep the VC chain in Vision.

  Option 3 is ruled out because real UR controllers speak DH, and the 500 Hz loop uses `ur-kinematics`.
- **Decision:** option 2, with the numbers.
  - Option 1's fit would land on the same answer only approximately.
  - It would also hide the flange term, which §5.5 left out.
- **Consequences:**
  - The importer checks each robot's chain (`check_chain`) and refuses a mismatch.
  - Tool boxes, which megatron stores in VC flange coordinates, are moved into DH flange coordinates with `flange`
    (step 12).
  - **Joint limits:** VC allows ±360° on every joint, while `JointLimits` allows ±180° on the elbow. megatron's
    samples go beyond that, but FK doesn't care. Vision's limits stay Vision's.
  - **Menagerie:** the agreement of Menagerie's rounded DH (`UR5E_MENAGERIE`, `UR10E_MENAGERIE`) with megatron is
    measured and recorded, for steps 11 and 14.
  - **What would reopen it:** a future archive whose chain fails `check_chain`.

## Tests (`crates/vision-vcmx/tests/dh_mapping.rs`)

**The port:**
- **`vc_fk` reproduces megatron:** all 10,000 samples in `fk-samples.json`, from `station.v1.json`'s robots. Joints
  are given in integer millidegrees, and the flange is compared as a 3×4. The largest difference is recorded; bit-for-bit
  is expected.

**The mapping:**
- **The mapped DH matches megatron:** all 10,000 samples, `ur_kinematics::Kinematics::new(DhParams::UR5E or UR10E)` by
  arm. The largest position and rotation differences are recorded for each arm and asserted within 0003's tolerance.
- **`check_chain` passes** for all 5 robots of `station.v1.json`.

**Every part is necessary (each a failing case, with a lower bound on the error the check must report):**
- For each joint in turn, a sign flipped to −1 gives at least 1 mm or 0.01 rad.
- For each joint in turn, a zero of 90° gives at least 1 mm or 0.01 rad.
- With `flange` as the identity, the rotation difference is π/2 everywhere.
- With `base` shifted by 1 mm, the position difference is 1 mm.
- The wrong model (UR5E's DH on the UR10e's chain, and the other way round) gives at least 10 mm.
- A robot whose joint 3 offset is moved by 1 mm is reported, by at least 0.5 mm. This is the importer's refusal case.

**Recorded, not asserted:**
- `UR5E_MENAGERIE` and `UR10E_MENAGERIE` against megatron's samples: the largest differences (expected in
  millimetres), for 0003.
- `UR5_CB3` against the UR5e chains, as a sanity check of the measure: it must be far off.

**`joints_to_dh`:** the station's saved joints map to radians, and each lies inside `JointLimits::UR5E`/`UR10E`.

**Hand checks, recorded in Results:** each of these, applied to the source, must turn a test red:
- `Rz(-90°)` instead of `Rz(+90°)`;
- a flipped axis in `vc_fk`;
- `check_chain` comparing positions only.

## Done when

- [x] You have approved this plan.
- [x] Decision 0003 records the mapping and the measured per-arm agreement, and is linked from the index.
- [x] The FK differential over all 10,000 samples asserts 0003's tolerance for all 5 arms, and every failing case above
      fails as stated.
- [x] `check_chain` exists for step 12, and M0 §5.5 and §9 describe the closed-form mapping.
- [x] `cargo xtask check` is green, the Results section is filled in, and the step is one commit on `m0`.

## Not in this step

- Converting tool boxes and the station to `StationDef`, and choosing `DhParams` from `RobotModelID` (step 12).
- Menagerie's link geometry (steps 11 and 14).
- IK through the mapping: IK works in DH coordinates and needs nothing new. The jog differential belongs to step 13 and
  later.

## Results

Built 2026-12-06. Measured on the dev Mac (macOS, Rust 1.99.0).

### What was built

| File | Contents |
|---|---|
| `docs/decisions/0003-vc-to-dh-mapping.md` | The decision, `proposed`, with the measured tables; linked from the index. |
| `crates/vision-vcmx/src/kinematics.rs` | The pieces below. |
| `crates/vision-vcmx/Cargo.toml` | Depends on `ur-kinematics`. Its glam re-exports are enough, so there is no direct `glam` dependency. |
| `crates/vision-vcmx/tests/dh_mapping.rs` | 7 tests. They read only `assets/oracle/`. |
| `PROVENANCE.md`, M0 §5.5 and §9, the decisions index, the step index | Updated. |

`kinematics.rs` holds:
- `vc_fk`, the port of megatron's FK;
- `VcDhMapping` with `VcDhMapping::UR`, `joints_to_dh` and `vc_flange`;
- `check_chain`, `ChainAgreement` and `check_poses` (64 fixed joint vectors from splitmix64);
- `affine_m` and `pose_difference`.

### Measured

- **The mapping against megatron,** all 10,000 samples: the largest difference per arm is 5.4e-13 to 9.2e-13 mm and
  3.1e-16 to 3.9e-16 rad. The table per arm is in decision 0003. **Tolerance: 1e-12 mm and 1e-15 rad**, the maximum
  rounded up to the next power of ten, as planned.
- **`check_chain`** on the 5 station robots: 3.2e-13 to 6.3e-13 mm, and at most 2.3e-16 rad.
- **Each part of the mapping is necessary:**
  - for every joint and every robot, a flipped sign or a 90° zero is reported at ≥ 1 mm or ≥ 0.01 rad;
  - with no flange turn, every pose is π/2 off;
  - a base shifted by 1 mm is 1 mm off;
  - the other model is ≥ 10 mm off;
  - joint 3's offset moved by 1 mm is reported at ≥ 0.5 mm;
  - a NaN in a chain never passes.
- **Menagerie's DH** under the same mapping: 1.488 mm (UR5e) and 1.600 mm (UR10e). The CB3 UR5's DH is 95.260 mm off,
  which shows the measure isn't blind.
- **The saved joints** of all 5 robots map inside `JointLimits::UR5E`/`UR10E`.
- **`vc_fk` against megatron:** 5,881 of 10,000 samples are bit-identical, and the largest difference is 9.1e-13.
- **The cause of that difference, checked:** V8's `Math.sin`/`cos` (Node 22.18.0) differ from macOS libm on 5,154 of
  the 60,000 sample angles, and all 4,119 non-identical samples contain such an angle. The test asserts at most 1e-11,
  and more than half bit-identical.
- **Gate:** 353 tests (7 new); the warm `cargo xtask check` takes 37.3 s.

### Hand checks

Each change was applied to `kinematics.rs`, `tests/dh_mapping.rs` was run, and the source was restored:

| Change | Result |
|---|---|
| `Rz(-90°)` instead of `Rz(+90°)` | red: the differential and `check_chain` |
| X joints rotating about Y in `vc_fk` | red: 3 tests, including the port check |
| `check_chain` comparing positions only | red: `every_part_of_the_mapping_is_needed` |
| `check_chain` ignoring NaN (both guards) | red: `the_wrong_model_or_an_edited_chain_is_reported` |

Removing only the position guard is not caught. That is correct, not a gap: a NaN anywhere in a chain also reaches the
rotation entries (in a 4×4 multiply NaN × 0 is NaN), so the rotation guard catches it on its own.

### Differences from the plan

- **`vc_fk` is not bit-identical everywhere,** where the plan expected it to be. The cause is the sines and cosines,
  as measured above. The port is exact wherever they agree.
- **The tolerance's margin is small** (a factor of 1.1 over the measurement on this Mac). Decision 0003 says what
  happens if another platform measures more: re-measure and supersede the record; the mapping stays.
- **No direct `glam` dependency:** `ur-kinematics` re-exports the types.

### For later steps

- **Step 12:**
  - choose `DhParams` from `RobotModelID`, and refuse a robot whose `check_chain` is outside 0003's tolerance;
  - map joints with `VcDhMapping::UR.joints_to_dh`;
  - move tool boxes from VC flange to DH flange coordinates with `VcDhMapping::UR.flange`;
  - the base pose is VC's base, converted to metres (`affine_m`).
- **Steps 11 and 14:** compare Menagerie with `UR5E`/`UR10E`. Menagerie is 1.5–1.6 mm from megatron's chains.
