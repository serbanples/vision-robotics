# Provenance: `ur-kinematics`

**Source:** `ai-ur5` (`~/Work/ai-ur5`), commit `1656393` (`16563938e671d41d323129d33b6b9574ace50172`), directory
`runtime/crates/kinematics/`. `runtime/` is uncommitted at that commit, so each file is identified by its SHA-256 alone.
**Copied:** 2026-12-03, in [M0 step 3](../../docs/milestones/M0-steps/03-ur-kinematics.md).

`cargo xtask check` (policy rule 8) re-hashes every file marked `identical`, so a copy that changes without this table
saying so fails the check.

## Files

| Vision path | Source path | Source SHA-256 | Status |
|---|---|---|---|
| Cargo.toml | runtime/crates/kinematics/Cargo.toml | dd332b9e6a79926798990bc6b45ee821a9347f39387ec0bcdc991758b755eafb | changed: the description names the three models and drops wasm32; `glam` 0.33 instead of 0.34; dev-dependency `allocation-counter` |
| src/lib.rs | runtime/crates/kinematics/src/lib.rs | 665ef09e472bd06abcd23c239c9bba31ea2fa7852a436d0841e783fe80656974 | changed: crate docs name the three models, and the control loop instead of the WASM viewer |
| src/dh.rs | runtime/crates/kinematics/src/dh.rs | dff8100d6bd3aabe2283b46298df15388a30560e2d84933c846ac7e7f5a46052 | changed: adds `DhParams::UR10E`, `DhParams::UR10E_MENAGERIE` (M0 step 4) and `DhParams::UR5_CB3`; the struct's doc says "a UR arm" |
| src/fk.rs | runtime/crates/kinematics/src/fk.rs | 7e0b5a2d5bb2e1ef2cd2b3632fb5efc7cb2a5f6fccf790e2b42dfd25e2716a2c | identical |
| src/ik.rs | runtime/crates/kinematics/src/ik.rs | 10c8a27d2b683f09b5c65ed0994a718557d390531bd2bf6ba988346d4782f3c3 | identical |
| src/dls.rs | runtime/crates/kinematics/src/dls.rs | 0f2a44442d4c67d2964064ddbd688261b0091d3f7f7fcd27d66d3e63e079a5ee | changed: the inline test module is gone; `tests/dls.rs` replaces its test |
| src/limits.rs | runtime/crates/kinematics/src/limits.rs | 3d0ea04b03618a92ae2f4967fe263330f7b77db4bb605178b1cbd53504e89c69 | changed: adds `JointLimits::UR10E` and (M0 step 5) `JointLimits::UR5_CB3`; the inline test module moved to `tests/limits.rs` |
| src/twist.rs | runtime/crates/kinematics/src/twist.rs | 37fb0999bf52888234b1d306fac574ddcd8e057d6c01ebbd21bc8be904f0c309 | changed: (M0 step 15) `rotation_log` returns NaN for a non-finite matrix instead of passing it to glam |
| tests/mujoco.rs | runtime/crates/kinematics/tests/mujoco.rs | cfc440754a810b73a13177262c4caa1ae0fdaa1ae67e7e0cad01d54b465a1265 | identical |
| tests/properties.rs | runtime/crates/kinematics/tests/properties.rs | 60c3ba48185ecfd520d94dbb9345889a6a75da3c0413684400870fdaa1c83e1e | changed: one line, `#[allow(clippy::needless_range_loop)]` on `det6`, which clippy 1.99 flags and ai-ur5's clippy 1.90 didn't |
| tests/properties.proptest-regressions | runtime/crates/kinematics/tests/properties.proptest-regressions | d51da498a9a7221b7692cc59993b58561697614096ac795f5060f3c10a281f89 | identical |
| tests/fixtures/mujoco_ur5e_fk.json | runtime/crates/kinematics/tests/fixtures/mujoco_ur5e_fk.json | e2ac56186a778880a3d2c7f923943abf67aba2d399a76b513b96f6f40df1064d | identical |
| tests/limits.rs | runtime/crates/kinematics/src/limits.rs | 3d0ea04b03618a92ae2f4967fe263330f7b77db4bb605178b1cbd53504e89c69 | changed: the 3 tests of `src/limits.rs`'s inline module, with their bodies unchanged and the imports made explicit |
| benches/kinematics.rs | runtime/crates/kinematics/benches/kinematics.rs | 92331ad507b1bcc04c11d950c0ae7e542a6bdff779a79712d230d52a7cf87693 | identical |
| tools/export_mujoco_fixture.py | scripts/export_kinematics_fixtures.py | 3fd0372e6c6c40cb8427e5a01ba384d7e5ae266eee72cb24f80a2114f47d1828 | changed: (M0 step 4) reads a local Menagerie checkout at the pinned commit with `mujoco` and `numpy` only, instead of ai-ur5's `ur5lab` scene; takes `--arm ur5e` or `--arm ur10e`; a test tool instead of the 2F-85; adds the UR10e's corrected flange site and records `attachment_site` |

## Changes

- **Tests out of `src/`.** Vision keeps every test in `tests/` (policy rule 6). `limits.rs`'s 3 inline tests moved
  as they were. `dls.rs`'s `cholesky_solves_spd_system` called the private `solve_spd6`; instead of making it public,
  `tests/dls.rs` checks `dls_step`'s answer against the damped normal equations `(JᵀJ + λ²I) dq = Jᵀe`, which only the
  right solve satisfies.
- **New models.** `DhParams::UR10E`, `DhParams::UR5_CB3` and `JointLimits::UR10E`, checked on 2026-12-03 against
  Universal Robots' "DH Parameters for calculations of kinematics and dynamics" page and `ur_description`'s
  `config/ur10e/joint_limits.yaml`. Tested in `tests/models.rs`.
- **No wasm32 rule.** ai-ur5 kept the crate building for `wasm32-unknown-unknown` so megatron's browser viewer could use
  it. Nothing in Vision runs in a browser, so the rule and its mentions are gone (M0 §5.2). The crate stays
  allocation-free because it runs in the 500 Hz control loop; `tests/allocation.rs` checks that.
- **The UR10e's MuJoCo fixture** (M0 step 4). The exporter now writes `tests/fixtures/mujoco_ur10e_fk.json` too.
  Menagerie's UR10e `attachment_site` is 17 mm short of the flange, so the exporter adds its own flange site at the
  URDF's 0.117 m, and `DhParams::UR10E_MENAGERIE` uses that value. Run for the UR5e, it reproduces
  `mujoco_ur5e_fk.json`'s joint vectors exactly and its flange poses within 1.1e-16.
- **`rotation_log` and non-finite input** (M0 step 15). Rerun's SDK types enable glam's `debug-glam-assert`, and Cargo
  unifies features across the workspace, so in debug builds `DQuat::from_mat3` panics on a NaN matrix. Before, the NaN
  passed through and came out as a NaN vector; `rotation_log` now returns that NaN without calling glam. Release builds
  behave as before. Tested in `tests/twist.rs`.
- **glam 0.33 instead of 0.34**, the version Rerun 0.43.2's SDK types use (`re_sdk_types` requires `^0.33.11`). No
  code changed: the unmodified crate passes all its tests on glam 0.33.12.

Vision's own files, not copied: `PROVENANCE.md`, `tests/dls.rs`, `tests/twist.rs`, `tests/models.rs`, `tests/allocation.rs`,
`tests/mujoco_ur10e.rs`, `tests/common/mod.rs`, and `tests/fixtures/mujoco_ur10e_fk.json`, which
`tools/export_mujoco_fixture.py --arm ur10e` wrote (MuJoCo 4.0.1, Menagerie `370c439`; SHA-256
`45d3bdb6c82a3a5c616c46d81b8567a4e9f135171cc581c7eae6260d27f5432d`).

## Not copied

| Source | SHA-256 | Why |
|---|---|---|
| `runtime/Cargo.toml` (workspace) | d282878044a47d6bc5bf1b3926f4322a100048ac4896ea2d1cd6d78e320604f8 | Vision's workspace has the same lints, with `rust-version = "1.99"` instead of 1.85. |
| `runtime/Cargo.lock` | b53f8e7c4efee6a023b5b5a75c15fc03dbe808d8bb9843554259e029400d193f | Vision's lock resolves the same versions (proptest 1.12.0, criterion 0.8.2, serde_json 1.0.154) except glam (0.33.12 instead of 0.34.3). |
| `runtime/README.md` | 02d32a40190554ffbd36b823ab1cd3d7e918853a363e6f5ffaec3f90e50a9a02 | Its benchmark table was measured with rustc 1.90 on ai-ur5. Vision measures its own (M0 step 18). |
