# M0 · Step 11: `vision-mjcf`, the Menagerie MJCF parser, and the body-chain equivalence test

**Status:** built 2026-12-07, waiting for your review. You approved it in advance on 2026-12-06 ("step 11 and
implement automatically"), so it was built without waiting; review the plan and its Results together.
**Milestone plan:** [M0 §6, row 11](../M0-foundations.md#6-work-breakdown), [§5.7](../M0-foundations.md#57-vision-telemetry)
("Robot visual model"), [§5.5](../M0-foundations.md#55-vision-station) (collision model), and the MJCF test in
[§7](../M0-foundations.md#7-tests).

## Goal

Read Menagerie's UR5e and UR10e MJCF into a body tree: bodies with their pose and hinge joint, visual geoms (mesh and
material colour), collision geoms (capsules and cylinders) and sites. Then show that the body chain is the same
kinematics Vision uses. Done when:
- the body chain's flange matches `ur-kinematics` with `UR5E_MENAGERIE` within 1e-9 m (M0's gate), and with
  `UR10E_MENAGERIE` too;
- it also matches the poses MuJoCo itself recorded in `ur-kinematics`' fixtures.

The fetch already exists: step 8 built `cargo xtask assets fetch`, which checks out Menagerie at `370c439` into
`.local/menagerie/` together with each model's `LICENSE`.

## Where the parser lives: a new crate, `vision-mjcf`

M0 §5.7 put the MJCF parsing inside `vision-telemetry` (step 15), but step 14 needs the collision geoms first, for the
link proxies. So the parser becomes its own small crate, `crates/vision-mjcf`, which steps 14 and 15 both use.
- **Dependencies:** `roxmltree` (as §5.7 says), `glam` 0.33 (Rerun's and `ur-kinematics`' version) and `thiserror`.
- **Tests:** `ur-kinematics` and `proptest` as dev-dependencies.

M0's layout (§4) and §5.7 are updated to say so.

## Scope

**Supported:** what Menagerie's UR files use, read with MuJoCo's semantics.
- **Compiler:** `<compiler angle meshdir>`. `angle` defaults to degrees, as in MuJoCo; it affects joint ranges.
- **Defaults:** nested `<default class>` (a class inherits from its parent class), the top-level default (`main`),
  `childclass` on bodies (it applies to the body's own elements and to everything below), and `class` on elements.
  Attributes resolve in this order: the element's own, then its class chain from inner to outer.
- **Assets:** `<material name rgba>`; `<mesh file name scale>`, where the name defaults to the file's stem and the
  path is under `meshdir`.
- **Bodies:** `name`, `pos`, `quat`. MuJoCo's order is w, x, y, z, normalized on load, as MuJoCo does (Menagerie writes
  `1 0 1 0`).
- **Joints:** at most one per body, `hinge` only: `name`, `axis` (normalized), `pos`, `range`.
- **Geoms:** `type` (default `sphere`), `size`, `pos`, `quat`, `mesh`, `material`, `rgba`, `group`, `contype`,
  `conaffinity`, and `class` (kept, so callers can tell `visual` from `collision` the way Menagerie names them).
- **Sites:** `name`, `pos`, `quat`.
- **Ignored on purpose:** `<option>`, `<actuator>`, `<keyframe>`, `<contact>`, `<sensor>`, `<tendon>`, `<equality>`;
  `<inertial>`, `<light>` and `<camera>` inside bodies; attributes that don't change geometry (`armature`, `damping`,
  `specular`, …).

**Refused with an error naming the line** (fail closed, never guessed):
- a pose given any other way (`euler`, `axisangle`, `xyaxes`, `zaxis`, `fromto`), on a body, geom or site;
- a mesh `refpos`/`refquat`/inline `vertex`;
- `<include>`, `<frame>`, `<freejoint>`, a joint that isn't a hinge, a second joint in a body;
- an unknown element inside `<worldbody>` or a body;
- an unknown class, mesh or material;
- a duplicate body, joint or site name;
- a number that doesn't parse, a non-finite number, the wrong count of numbers;
- a zero quaternion or a zero axis;
- a document that isn't XML or whose root isn't `<mujoco>`.

**Not in this step:**
- OBJ mesh loading and the Rerun logging (step 15);
- choosing proxies from the collision geoms (step 14, decision 0004);
- the Robotiq 2F-85: a closed chain with equality constraints and tendons. M0 draws grippers as megatron's boxes (§5.5).

## Files

| File | Contents |
|---|---|
| `crates/vision-mjcf/Cargo.toml`, `src/lib.rs` | The crate, with the workspace lints. |
| `src/model.rs` | `Model`, `Body`, `Joint`, `Geom` (`GeomType`), `Site`, `Material`, `Mesh`. |
| `src/parse.rs` | `Model::parse(&str)`, `Model::read(path)` (which resolves mesh paths against the file's folder and `meshdir`), with defaults resolution. |
| `src/kinematics.rs` | `Model::joints()` (in document order), `Model::body_poses(&q) -> Vec<DAffine3>` (each body's pose in the model's world), `Model::site_pose(name, &q)`. A body's pose is its parent's, times `T(pos)·R(quat)`, times the joint's rotation: `T(p)·R(axis, q)·T(−p)`. |
| `src/error.rs` | `MjcfError`, with a line on every variant that has one. |
| `tests/parse.rs` | Small models in strings, one per rule (below). |
| `tests/menagerie.rs` | The real UR5e and UR10e files (needs `.local/menagerie/`). |
| Docs | M0 §4 and §5.7, the step index, and this file's Results. |

## Tests

**`tests/parse.rs`:** each rule, on small models written in the test.
- **Defaults:**
  - a class's attribute is used;
  - a nested class inherits from its parent and overrides it;
  - `childclass` applies to the body's own elements and to its descendants;
  - an element's `class` overrides `childclass`;
  - the element's own attribute overrides both.
- **Poses:**
  - `pos`/`quat` default to zero and identity;
  - a quaternion `1 0 1 0` is normalized, so a body rotated with it puts its child where MuJoCo would;
  - a hinge with a `pos` rotates about that point.
- **Joint ranges:** under `angle="degree"` (the default) they are converted; under `radian` they are kept.
- **Mesh names** default to the file stem; `meshdir` is applied.
- **Each refusal above** fails with its message and the right line.
- **Never panics:** proptest on random bytes, and on random one-character edits of a small valid model.

**`tests/menagerie.rs`:** needs `.local/menagerie/`. If it is missing, the test fails with
`cargo xtask assets fetch`.
- **Structure:**
  - each model has its 7 bodies (`base` and 6 links), the 6 joint names, axes and ranges, 4 materials and their
    colours;
  - the counts of visual geoms (group 2, mesh) and collision geoms (group 3, capsule or cylinder);
  - every referenced mesh file exists;
  - each model folder has its `LICENSE`.
- **Equivalence with `ur-kinematics`:** at the 130 joint vectors of each MuJoCo fixture and at 2,000 deterministic
  vectors over ±2π:
  - UR5e: `attachment_site` equals `Kinematics::new(UR5E_MENAGERIE).fk_flange(q)` within **1e-9 m and 1e-9 rad**, the
    M0 gate;
  - UR10e: `attachment_site · Tz(0.017 m)` equals `UR10E_MENAGERIE`'s flange within the same tolerance (step 4's
    finding: Menagerie's site is 17 mm short).

  The largest differences are recorded.
- **Equivalence with MuJoCo:** the body chain against the poses MuJoCo recorded in `ur-kinematics`' fixtures. UR5e:
  its `flange` is `attachment_site`. UR10e: its `attachment_site`. This compares the parser with MuJoCo itself, not
  only with our DH. The fixtures say their poses are "in the robot base frame"; the test establishes whether that means
  MuJoCo's world or the `base` body's frame (the base body is turned 180° about z), and Results records which.

**Hand checks, recorded in Results:** each of these, applied to the source, must turn a test red:
- not normalizing quaternions;
- applying `childclass` to descendants only;
- rotating a hinge about the body origin instead of its `pos`.

## Done when

- [ ] You have reviewed this plan (approved in advance; review pending).
- [x] The body chain matches `UR5E_MENAGERIE` within 1e-9 m (and `UR10E_MENAGERIE`), and MuJoCo's recorded poses.
- [x] Every rule has its failing case, and the parser never panics.
- [x] `cargo xtask check` is green, the Results section is filled in, and the step is one commit on `m0`.

## Results

Built 2026-12-06 and 2026-12-07. Measured on the dev Mac (macOS, Rust 1.99.0).

### What was built

| File | Contents |
|---|---|
| `crates/vision-mjcf/` | The new crate: `Model::read`/`parse`, `Model::body_poses`, `site_pose` and `body`; the types `Body`, `Joint`, `Geom` (`GeomType`, `collides()`, `color()`), `Site`, `Material`, `Mesh`; and `MjcfError` (`Io`, `Xml`, `Invalid { line, message }`, `JointCount`, `NoSite`). Dependencies: `roxmltree` 0.21.2, `glam` 0.33, `thiserror`. |
| `tests/parse.rs` | 10 tests on small models: defaults, MuJoCo's own defaults, quaternions, hinge `pos`, ranges, meshes and colours, ignored sections, and the refusals (38 cases, each with its line). Two 2,000-case properties: random bytes, and one-character edits of a valid model. |
| `tests/menagerie.rs` | 3 tests on the real UR5e and UR10e. |
| `tests/common/mod.rs` | `menagerie()` (fails with `cargo xtask assets fetch` when the checkout is missing), `dist`, `pose`, and `joint_vectors` (splitmix64). |
| M0 §4 and §5.7 | The new crate, and the measured equivalence. |

### Measured

| Check | Joint vectors | Largest difference |
|---|---:|---:|
| UR5e body chain (`attachment_site`) vs `Kinematics::new(UR5E_MENAGERIE).fk_flange` | 2,130 | 8.0e-16 m, 1.1e-15 rad |
| UR10e body chain (`attachment_site · Tz(0.017)`) vs `UR10E_MENAGERIE` | 2,130 | 1.1e-15 m, 1.1e-15 rad |
| UR5e body chain vs MuJoCo's recorded `flange` | 130 | 7.3e-16 m, 1.1e-15 rad |
| UR10e body chain vs MuJoCo's recorded `attachment_site` | 130 | 8.5e-16 m, 1.1e-15 rad |
| UR10e body chain + 17 mm vs MuJoCo's recorded `flange` (the exporter's site) | 130 | 8.1e-16 m, 1.1e-15 rad |

The 2,130 vectors are the fixture's 130 plus 2,000 over ±2π. The gate is 1e-9 m and 1e-9 rad.

- **The fixtures' frame is MuJoCo's world,** as the UR10e fixture says: the body chain, the `base` body's 180° turn
  about z included, matches the fixtures directly.
- **Structure:** both arms have 7 bodies, 6 hinges (axes `Z Y Y Y Z Y`), 4 materials, 20 visual mesh geoms (group 2,
  no collisions) and 9 collision geoms (8 capsules and 1 end-effector cylinder, group 3). Every mesh file exists, and
  each of the three model folders has its `LICENSE`.
- **Joint ranges:** ±6.28319 rad, and ±3.1415 for the elbow, from its `size3_limited` class.
- **Gate:** 367 tests (14 new); the warm `cargo xtask check` takes 41.6 s, up from 37.3 s.

### Hand checks

Each change was applied, the crate's tests were run, and the source was restored:

| Change | Result |
|---|---|
| Quaternions not normalized | red: the unit test, the `ur-kinematics` equivalence, and the MuJoCo equivalence |
| `childclass` applied to descendants only, not to the body's own elements | red: `defaults_resolve_as_in_mujoco` |
| A hinge turning about the body origin instead of its `pos` | red: `a_hinge_turns_about_its_own_point` |

The last two are caught only by the unit tests. Menagerie's arms don't depend on them: every geom on the `base` body
names its own class, and no joint has a `pos`.

### Differences from the plan

- **A file-level `#![allow(clippy::approx_constant)]` in `tests/menagerie.rs`.** Menagerie writes rounded π and 2π
  (`3.1415`, `6.28319`), and the test checks those exact values.
- **rustfmt needed two passes on `parse.rs`** before `--check` agreed. This was harmless.
- Otherwise as planned.

### For later steps

- **Step 14** (decision 0004, link proxies): the 9 collision geoms per arm are in `Body::geoms`, with
  `class == "collision"` (capsules) or `"eef_collision"` (the cylinder). Sizes are MuJoCo's radius and half-length,
  along the geom's z, in the body's frame. `Model::body_poses` gives the body frames. They are in MuJoCo's world, which
  is the DH base frame (as measured above), so they compose with `T_world_base` directly.
- **Step 15** (visual model): the visual geoms carry the mesh file path and `Geom::color` (material colour). The body
  tree is in document order, with parents before children.
