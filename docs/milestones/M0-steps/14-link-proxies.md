# M0 · Step 14: Decision 0004: Menagerie link proxies, and the pair comparison with megatron

**Status:** approved 2026-12-07 with all three choices as recommended (the cylinder as a capsule, no base proxy,
proxies built by `xtask station import`), to be built without waiting.
**Milestone plan:** [M0 §6, row 14](../M0-foundations.md#6-work-breakdown), [§5.5](../M0-foundations.md#55-vision-station)
(collision model), and the carry-overs in the [step index](README.md).

## Goal

Replace the arms' link capsules in `config/station.toml` with proxies built from Menagerie's collision geometry, record
the choice as decision 0004, and compare the pairs both models find. Done when:
- **Station:** the committed station uses Menagerie's proxies.
- **Comparison:** a generated report lists every pair that only one model finds at the saved poses, each with a
  measured explanation, and the comparison fails on a pair it can't explain.
- **Step 13:** its differential still checks megatron's shapes exactly.

## What a throwaway spike measured

These numbers come from a scratch test that was deleted afterwards. The step's tests measure them again, and only the
tests' numbers go into Results.

**Menagerie's collision geometry:** 9 geoms per arm.
- **Shapes:** 8 capsules (class `collision`) and 1 cylinder (`eef_collision`) on `wrist_3_link`.
- **Bodies:** the shoulder has 1, the upper arm 2, the forearm 2, wrist 1 has 1, wrist 2 has 2, wrist 3 has the
  cylinder.
- **Base:** the `base` body has no collision geom.

**Placement:**
- **Rigid in DH frames:** each Menagerie body `k` (shoulder = 1 … wrist 3 = 6) is fixed in DH frame `k` of Menagerie's
  own DH (`UR5E_MENAGERIE`/`UR10E_MENAGERIE`). The offset is constant within 1.3e-15 m and 1.3e-15 rad over 200 random
  poses.
- **The station uses nominal DH** (decision 0003). Over the same poses, nominal and Menagerie DH put frame origins up
  to 1.48 mm apart (UR5e) and 1.55 mm (UR10e), because Menagerie rounds the arm's dimensions (0.163 for 0.1625).
  Attaching the geoms to the nominal frames with Menagerie's offsets therefore shifts them by at most that much.

**Pairs at home** (the saved poses):
- **megatron: 15 pairs.**
  - 9 are self pairs, links 0–2 and 3–5 on each arm: its capsules join frame origins with 82 mm and 48 mm radii, so
    they overlap by construction.
  - 6 are the base capsule (link 0, 82 mm, from the mounting point) reaching into a box beside the mount: 4 blocks
    and 2 table boxes.
- **Menagerie: 0 pairs.**

**Pair rules:** over 2,000 random poses of one arm, no self pair that the rules allow intersects at every pose; the
most frequent intersects at 224 of them. So megatron's rules need no new exception for a pair that overlaps by
construction:
- adjacent frames are skipped; two capsules in one frame count as one link, so they are skipped too;
- attachments skip frames 4 and above.

## Decision 0004 (written in this step, status `proposed`)

**Options:**
- **A. Menagerie's proxies**, as M0 planned.
  - For: they follow the real arm's shape, and they find none of megatron's 15 overlaps at home.
  - Against: a 1.5 mm shift from Menagerie's rounded DH, and no base geom.
- **B. Keep megatron's capsules.**
  - For: identical to v1.
  - Against: 15 false collisions at the saved poses, which a shield would have to ignore.

**I propose A.** megatron's capsules stay in the tests, as step 13's oracle.

**How the proxies are built:**
- **Geometry:** each geom's segment (its `pos` ± half-length along its z axis), moved from body `k` into DH frame `k`
  through Menagerie's constant offset. It becomes a `CapsuleDef { frame: k, a, b, radius }`.
- **Check:** the offset is measured at 8 fixed poses. A model whose bodies aren't rigid in DH frames within 1e-12 m
  is refused, naming the body.
- **Ids:** `<arm>-shoulder`, `<arm>-upper-arm-0`, `<arm>-upper-arm-1`, `<arm>-forearm-0`, `<arm>-forearm-1`,
  `<arm>-wrist-1`, `<arm>-wrist-2-0`, `<arm>-wrist-2-1`, `<arm>-wrist-3`.
- **Base mount:** megatron's rule, ported exactly. A box that holds the arm's base point, within 5 mm, is excluded
  against the arm's lowest capsule (the shoulder), so an arm never collides with what it stands on. That gives the same
  6 exclusions as before, with the new ids.

### Choice 1: the wrist 3 cylinder

`CapsuleDef` has no cylinder. The UR5e's is 40 mm in radius and 40 mm long; the UR10e's is 46 mm and 40 mm.
- **(a) A capsule on the cylinder's axis, with its radius. I recommend this.**
  - It contains the cylinder, and reaches past each end by one radius.
  - On the flange side that is inside the gripper. On the other side it is inside wrist 2. Both belong to the same
    arm, and the rules skip both pairs.
- **(b) A box in the flange frame,** as an attachment. It contains the cylinder too, and sticks out at the corners by
  up to 17 mm (40 mm × (√2 − 1)). But it would be an attachment, which it isn't.
- **(c) A cylinder shape and kernels** (cylinder against capsule, box and cylinder). This is exact, but it adds three
  kernels that have no oracle to check them against.

### Choice 2: the arm's base

Menagerie gives the base no collision geom. The shoulder capsule reaches down to about 2.5 mm above the mounting plane,
with a 60 mm radius (78 mm on the UR10e), while the base mesh is wider.
- **(a) No base proxy. I recommend this.** Vision adds no geometry Menagerie doesn't have. The decision records the
  gap, and the base can't move, so it matters only for other arms and moving objects near the mount.
- **(b) A base cylinder, as a capsule, sized from the bounds of Menagerie's `base_0.obj`/`base_1.obj` meshes.** That
  is measured, not estimated, but it is a proxy Menagerie's authors didn't choose.

### Choice 3: where the proxies are built

- **(a) `xtask station import` builds them. I recommend this.** It reads Menagerie from `.local/menagerie/`, through a
  new `vision_station::proxies` module that depends on `vision-mjcf`.
  - `config/station.toml` keeps its proxies explicitly, as data, and hand edits stay possible.
  - Re-importing the TOML goes through the diff flow from step 12: `station.imported.toml`, reviewed, then copied over.
    This step does that once, and records the diff.
- **(b) `Station::new` builds them from the model** when the TOML leaves `link_capsules` empty. The TOML gets smaller,
  but loading a station then needs Menagerie's files at run time.

## The comparison: `cargo xtask station compare`

It builds megatron's station (from the archive, which needs `.local/vcmx/`) and Vision's (from `config/station.toml`),
and writes `docs/reports/link-proxies.md`:
- **At the saved poses:** every pair that only one side finds, each with a category and the measurement behind it:
  - **megatron self overlap by construction:** the two capsules' clearance under megatron is 0; the same links'
    clearance under Menagerie is X mm.
  - **megatron's base capsule below the mount:** how far below the mounting plane megatron's link 0 reaches into the
    box; Menagerie's nearest capsule's clearance to that box.
  - **Menagerie only:** none expected. Any pair without a category is listed as unexplained, and the command exits 1.
- **Over every tick of the 93 jog sessions and 1,000 seeded random poses:** how many pairs each side finds and how many
  only one side finds, by category. These are counts, not one row per pair.

## Step 13's tests

They compared against the committed TOML, whose capsules are now Menagerie's. They will:
- build megatron's station from the archive instead (`to_station_def()`, which keeps megatron's capsules), through a
  shared helper. They already needed `.local/vcmx/` for the ids.
- keep the rule tests that name megatron's links, on that station.

## Files

| File | Change |
|---|---|
| `crates/vision-station/src/proxies.rs` (new), `Cargo.toml` | Menagerie geoms to `CapsuleDef`s; the base-mount rule; depends on `vision-mjcf`. |
| `crates/vision-station/tests/proxies.rs` (new) | Below. |
| `crates/vision-station/tests/{station,differential}.rs`, `common/mod.rs` | megatron's station from the archive. |
| `xtask/src/station.rs`, `cli.rs`, `main.rs` | `import` uses the proxies; `compare`. |
| `xtask/tests/station.rs` | `compare`'s categories, exit codes, and a reproducible report. |
| `config/station.toml`, `assets/station/PROVENANCE.md`, `docs/reports/link-proxies.md` | Regenerated or new. |
| `docs/decisions/0004-menagerie-link-proxies.md`, the decisions index | The record. |
| M0 §5.5, AGENTS.md's command table, the step index | Docs. |

## Tests

**`vision-station/tests/proxies.rs`** (needs `.local/menagerie/`):
- 9 proxies per model, with the ids, frames and radii above. The cylinder is a capsule on its axis (Choice 1).
- **Placement:** at 200 seeded poses, each proxy placed through Menagerie's own DH equals the geom placed through
  MuJoCo's body poses (`Model::body_poses`) within 1e-12 m. At the same poses, placed through nominal DH, it is within
  2 mm of that, and the largest shift is recorded.
- **Refusals:** a model with a body moved off its joint (edited in memory) is refused, naming the body; so is a model
  missing a body.
- **Base mount:** the 6 exclusions, by megatron's rule. A box 6 mm from the base point isn't excluded; one 4 mm away
  is.
- **Rules:** over 2,000 seeded poses, no allowed self pair intersects at every pose.

**`xtask/tests/station.rs`:**
- the import writes Menagerie's proxies, and the committed TOML equals a fresh import;
- `compare` on the committed station explains every pair and exits 0;
- a station given a capsule that overlaps another arm's at home makes `compare` report an unexplained pair and exit 1.

**Hand checks, recorded in Results:** each of these, applied to the source, must turn a test red:
- geoms placed without the body-to-frame offset;
- the cylinder's radius left out;
- the base-mount tolerance without its 5 mm;
- `compare` counting an unexplained pair as explained.

## Done when

- [x] You have approved this plan and its three choices.
- [x] Decision 0004 is written (`proposed`), and the committed station uses its proxies.
- [x] `docs/reports/link-proxies.md` explains every pair only one side finds at the saved poses, and `compare` exits 0.
- [x] Step 13's differential still passes on megatron's shapes; `cargo xtask check` is green; Results filled in; one
  commit on `m0`.

## Not in this step

- Visual meshes (step 15).
- Using clearance in the shield (M1).
- Menagerie's UR10e `attachment_site` (17 mm short of the flange): the proxies don't use the site.

## Results

Built 2026-12-07, as planned, with the three choices as recommended.

**What was built:**
- **`vision-station::proxies`:**
  - `menagerie_capsules` (geoms to `CapsuleDef`s, with the rigidity check) and `base_mount_pairs` (megatron's rule);
  - `use_menagerie`, which swaps a station's capsules, exclusions and omission;
  - `menagerie` (model to DH and file);
  - `StationError::Proxies`.
- **`xtask station import`** builds the proxies from `.local/menagerie/`. `assets/station/PROVENANCE.md` now lists the
  two Menagerie models' SHA-256s at the pinned commit.
- **`xtask station compare`** (`xtask/src/compare.rs`) writes `docs/reports/link-proxies.md`.
- **Decision 0004** (`proposed`), linked from the decisions index.
- **Step 13's tests** now build megatron's station from the archive (`common::converted`, cached once per test
  binary), and pass unchanged.
- **The committed station:** `config/station.toml` was re-imported through step 12's diff flow. The import refused to
  overwrite it and listed 77 differences:
  - 30 capsules removed and 45 proxies added;
  - `excluded_pairs` and `omissions` changed.

  The imported file was then copied over it. The diff report wasn't kept, since it describes a state that no longer
  exists.

**Measured** (`vision-station/tests/proxies.rs` and the report print them):

| What | Result |
|---|---|
| Proxies placed on Menagerie's DH vs MuJoCo's geoms (200 poses) | UR5e 7.7e-16 m, UR10e 1.2e-15 m |
| The same on nominal DH | UR5e 1.482 mm, UR10e 1.479 mm |
| The shoulder's lowest point above the mount | UR5e 2.50 mm, UR10e 32.70 mm |
| Self pairs that ever intersect (2,000 poses) | 18 per arm; none at every pose; the most frequent is forearm–gripper (217 and 196 times) |
| At the saved poses, only one side | 11, all megatron's, all explained: 5 self overlaps, 6 base reaches |
| Jog sessions (9,417 ticks) | megatron only: 47,085 self and 56,502 arm–box (the same 11 at every tick); Vision only: 0 |
| 1,000 random poses | both 10,862; megatron only 9,829; Vision only 1,688 |

- **Gate:** `cargo xtask check` is green with 425 tests, in 59.9 s warm.

**Hand checks.** Each mutation was applied to the source, the tests were run, and the source was restored and touched:

| Mutation | Red test |
|---|---|
| Geoms placed without the body-to-frame offset | `proxies_sit_where_mujoco_puts_the_geoms` |
| The cylinder's radius left out | `nine_proxies_per_model` (and 3 more: a radius of 0 fails validation) |
| The base-mount tolerance without its 5 mm | `the_base_mount_tolerance_is_5_mm`, `the_base_mount_exclusions_are_megatrons` |
| `compare` counting an unexplained pair as explained | `compare::a_pair_no_category_explains_is_unexplained` |

**Differs from the plan:**
- **The UR10e's shoulder stops 32.7 mm above its mount,** not "about 2.5 mm" as the plan said from the UR5e alone. A
  test now pins both, and decision 0004 records that the UR10e's lowest 32.7 mm has no proxy.
- **"Only one side" means by what collides:** an arm with itself, with a static box, or with another arm. The two
  sides' link shapes differ, so a shape-by-shape comparison would mean nothing. megatron's 15 shape pairs at home
  are therefore 11 rows.
- **The base-reach explanation** gives each box's top relative to the mount (28 to 78 mm below it) next to megatron's
  82 mm reach. Every one of the 6 boxes is below the mount, which is the explanation.
- **The comparison also covers the 1,000 random poses,** as planned, plus every jog tick. The jog sessions add nothing
  new: no session changes its collision set.

**Notes for later steps:**
- **Step 15** draws Menagerie's visual meshes. They have the same up-to-1.48 mm offset from the nominal DH frames,
  so draw them through the same body-to-frame offsets (`proxies::BODIES`).
- **M1's shield:** clearance on these proxies is the margin. The base isn't covered (see decision 0004).
