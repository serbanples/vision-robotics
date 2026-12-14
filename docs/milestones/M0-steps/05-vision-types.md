# M0 · Step 5: `vision-types`

**Status:** approved and built 2026-12-03.
**Milestone plan:** [M0 §6, row 5](../M0-foundations.md#6-work-breakdown) and [§5.3](../M0-foundations.md#53-vision-types).

## Goal

The shared vocabulary every later crate uses: ids, arm models, poses, frames, data provenance (`Source`, `Stamped`,
freshness), and the station definition with its validation. Plain data, serde and JSON Schema, no I/O. Done when serde
round trips are the identity (proptest), every validation rule has a failing case, and serialized values match their
JSON Schemas.

## Three changes to M0 §5.3, proposed

1. **`Pose` stores the wire form, not a `DAffine3`.** §5.3 says "serde wrapper over `DAffine3`", and the conventions say
   poses go on the wire as `{ translation: [x,y,z], rotation: [qx,qy,qz,qw] }`. A matrix → quaternion → matrix trip
   changes the last bits, so a `DAffine3` inside can't round-trip exactly. `Pose` holds exactly the two arrays, and
   `to_affine()` / `from_affine()` convert. Round trips are then exact, and the JSON Schema is two fixed-length arrays.
2. **The source is part of the type.** Invariant 3 says measured, simulated, commanded and planned data are *distinct
   types*, and a `Stamped<T> { source, … }` with a runtime field isn't. So it becomes `Stamped<T, S>`, where `S` is a
   marker (`Measured`, `Simulated`, `Commanded`, `Planned`, `Estimated`). A `Stamped<Joints, Simulated>` can't be passed
   where a `Stamped<Joints, Measured>` is expected. On the wire the sample still has a `"source"` field, and
   deserializing checks it: a `"simulated"` sample can't be read as measured.
3. **No command or event enums yet.** §5.3 lists `MotionCommand`, `JogAxis`, `StopReason` and `ShieldVerdict` as
   "skeleton only (filled in M1)". M1 defines commands as gRPC messages, and nothing in M0 uses them. Empty enums now
   would only be rewritten. They come with M1's API (and `ShieldVerdict` with `vision-safety` in step 6, if it needs
   one).

## Files

| File | Contents |
|---|---|
| `crates/vision-types/Cargo.toml` | Depends on `ur-kinematics` (joints, limits, DH tables, glam), `serde` (derive) and `schemars` 1.2.3 (the version `rmcp`, the Rust MCP SDK for M2, requires: `^1.0`). Dev: `proptest`, `serde_json` (with `float_roundtrip`: without it, parsing a float may be off by one bit, so a JSON round trip isn't exact), `toml`, `boon` (a JSON Schema validator with 12 dependencies; `jsonschema` has 31). |
| `src/lib.rs` | Re-exports; crate docs. |
| `src/ids.rs` | `ArmId`, `ObjectId`, `ShapeId`, `SessionId`, `StationId`: newtypes over `String`. |
| `src/model.rs` | `ArmModel { Ur5e, Ur10e, Ur5Cb3 }` with `dh()` (UR's nominal table) and `hardware_limits()`; `JointLimitsDef`, the serde form of `ur_kinematics::JointLimits` (§5.3 names `JointLimits` itself; `ur-kinematics` stays free of serde, with `From` both ways). |
| `src/pose.rs` | `Pose` and `Frame`. |
| `src/provenance.rs` | `Source`, the five markers, `Stamped<T, S>`, `SessionTime`, `UnixTime`, `Freshness`. |
| `src/station.rs` | `StationDef`, `ArmDef`, `ToolDef`, `CapsuleDef`, `BoxProxy`, `ObjectDef`. |
| `src/validate.rs` | `StationDef::validate() -> Result<(), Vec<Problem>>`. |
| `tests/*.rs` | Below. |
| `crates/ur-kinematics/src/limits.rs` | Adds `JointLimits::UR5_CB3` (the same numbers as the UR5e's; source below), so each model has its constant. PROVENANCE.md's row for the file says so. |
| `docs/milestones/M0-foundations.md` | §5.3 updated to the three changes above, once approved. |
| `docs/milestones/README.md` | The provenance convention: `Stamped<T, S>`, with the source a marker type (change 2). |

## Design

**Ids.** `[a-z0-9][a-z0-9_-]*`, 1 to 64 characters. They become Rerun entity path parts (`world/arms/{arm}`), TOML values
and file names, so they get no `/`, `:`, spaces or capitals. The importer (step 12) makes ids of this form. Deserializing
accepts any string, and `validate()` reports a bad id along with every other problem, so one pass lists everything.

**`ArmModel`** (`"ur5e"`, `"ur10e"`, `"ur5_cb3"`):
- `dh()` returns `DhParams::{UR5E, UR10E, UR5_CB3}`.
- `hardware_limits()` returns `JointLimits::{UR5E, UR10E, UR5_CB3}`. All three are ±2π, with the elbow at ±π, per
  `ur_description`'s `config/{ur5e,ur10e,ur5}/joint_limits.yaml`. The UR5 file cites the "UR5 User Manual, UR5/CB3,
  Version 3.13".

**`Pose { translation: [f64; 3], rotation: [f64; 4] }`.** The rotation is a unit quaternion `[qx, qy, qz, qw]`, metres.
- `to_affine()` normalizes the quaternion, so the result is always rigid.
- `from_affine()` assumes a rigid input.
- `IDENTITY`.

**`Frame`**: `World`, `Base(ArmId)`, `Flange(ArmId)`, `Tcp(ArmId)`, `Camera(String)`. On the wire it is the
convention's own string (`world`, `base/<arm>`, `flange/<arm>`, `tcp/<arm>`, `cam/<id>`), with `Display` and `FromStr`.

**Provenance.**
- `Source { Measured, Simulated, Commanded, Planned, Estimated }` (`"measured"`, …).
- `Stamped<T, S: SourceKind> { value: T, arm: ArmId, seq: u64, t_mono: SessionTime, t_wall: UnixTime, session: SessionId }`,
  with `source()` coming from `S`.
  - `SessionTime` is nanoseconds since the session started (monotonic): Rerun's `session_time`.
  - `UnixTime` is nanoseconds since the Unix epoch, UTC: Rerun's `log_time`.
  - Its JSON Schema fixes `source` to `S`'s value.
- `Freshness { Fresh, Stale, Unknown }`:
  - `Stamped::age(now)` gives the age;
  - `Freshness::of(age: Option<Duration>, stale_after: Duration)` classifies it. `Unknown` means no sample yet.
  - The thresholds are the caller's (M3: 20 ms disables motion, 100 ms stops), so the type doesn't fix them.
- Who may create a `Stamped<_, Measured>` (only hardware, invariant 3) is enforced where the hardware crate lands (M3),
  not here.

**Station** (SI throughout; each type is `Serialize`, `Deserialize`, `JsonSchema`, `Clone`, `PartialEq`, `Debug`):
- `StationDef { id, name, arms: Vec<ArmDef>, equipment: Vec<BoxProxy>, objects: Vec<ObjectDef>, excluded_pairs: Vec<(ShapeId, ShapeId)>, omissions: Vec<String> }`.
- `ArmDef { id, name, model, t_world_base: Pose, home: Joints, tool: ToolDef, link_capsules: Vec<CapsuleDef>, attachments: Vec<BoxProxy>, limits: JointLimitsDef }`.
- `ToolDef { t_flange_tcp: Pose, mass_kg: f64, cog_m: [f64; 3] }`.
- `CapsuleDef { id: ShapeId, frame: u8, a: [f64; 3], b: [f64; 3], radius: f64 }`: a segment from `a` to `b` in **DH
  frame `frame`** (0 = base … 6 = flange), with a radius.
  - Using DH frames means `Station::shapes` (step 13) needs only `Kinematics::frames`.
  - megatron's capsules fit this form: its link *i*, from frame *i*'s origin to frame *i+1*'s, is fixed in frame *i+1*.
  - Step 14 (decision 0004) fills the capsules in from Menagerie's collision geometry.
- `BoxProxy { id: ShapeId, name, pose: Pose, size: [f64; 3] }`: the box centre in its parent frame (world for
  equipment, the flange for attachments, the object for object boxes), with its full edge lengths.
- `ObjectDef { id: ObjectId, name, kind: String, pose: Pose, boxes: Vec<BoxProxy> }`. `kind` is the component it came
  from (`Cube`, `Stackable Box`); the list is configurable in the importer.

**`validate()`** collects every problem. Each `Problem` names where it is (e.g. `arms[ur10e-1].home[2]`) and is a
sentence with the fix, in SI. For example: "arms[ur10e-1].home[2] is 3.300 rad, outside the arm's limits
−3.142..3.142 rad. Move the home pose inside the limits." The rules (megatron's `isStation`, plus what Rust's types don't
already guarantee):
1. There is at least one arm.
2. Every id is well formed, and the station's name and every arm, box and object name is non-empty.
3. Every id is unique across arms, objects and shapes (link capsules, attachments, equipment boxes, object boxes).
4. Every number is finite: poses, sizes, radii, home, limits, tool mass and centre of gravity, capsule endpoints.
5. Every pose is rigid: the quaternion's norm is within 1e-6 of 1. (It catches `[0,0,0,0]` and Euler angles typed in;
   `to_affine` normalizes what's left.)
6. Box sizes and capsule radii are positive. A capsule's `frame` is 0 to 6.
7. An arm's limits have `min < max` on every joint and lie within its model's hardware limits (config can narrow them,
   never widen them).
8. `home` is within the arm's limits.
9. The tool's mass is not negative.
10. Every excluded pair names two different shapes that exist, and no pair appears twice (in either order).

## Tests

All in `crates/vision-types/tests/`, run by `cargo xtask check`.

| File | Tests |
|---|---|
| `roundtrip.rs` | proptest, 2000 cases each: `StationDef` through JSON **and** TOML (`config/station.toml` is TOML); `Pose`, `Frame`, `Source`, `ArmModel`, and `Stamped<Joints, S>` for all five `S`, through JSON. `deserialize(serialize(x)) == x`, exactly. The strategies generate any finite values, valid or not, since round-tripping doesn't depend on validity. |
| `schema.rs` | proptest: every serialized `StationDef` and `Stamped<Joints, S>` validates against its `schemars` schema (checked with `boon`). Failing cases: a size given as a string, a rotation with 3 numbers, a missing `home`, and a measured sample with `"source": "simulated"` are each rejected by the schema. |
| `provenance.rs` | Deserializing a `"simulated"` sample as `Stamped<_, Measured>` fails, with an error naming both sources, and the same for each other pair. `Freshness::of`: `None` is `Unknown`, at the threshold is `Fresh`, 1 ns past it is `Stale`. `age()`. |
| `pose.rs` | `to_affine(from_affine(t)) == t` within 1e-12 for random rigid `t`; `to_affine` of a non-unit quaternion is rigid. `Frame`: every form parses and prints back; `base/`, `foo/x` and `Base/x` are refused with a sentence. |
| `model.rs` | `ArmModel::dh()` and `hardware_limits()` return the `ur-kinematics` constants; `JointLimits::UR5_CB3` equals `ur_description`'s degrees, converted. |
| `validate.rs` | **Good cases:** a valid two-arm station with equipment, an object and an excluded pair has no problems, and stations from a proptest strategy that builds only valid ones have none. **One failing case per rule:** starting from the good station, break exactly one thing and get exactly one problem, with its full sentence. The cases: no arms; a bad id (`UR5e`, `a/b`, empty, 65 characters); an empty name; a duplicate id (two arms, an arm and an object, a capsule and an equipment box); a NaN and an infinity; a quaternion `[0,0,0,0]` and one of norm 1.1; a zero size, a negative radius, capsule `frame` 7; `min == max`, limits wider than the model's; `home` outside the limits; a negative mass; an excluded pair naming a missing shape, the same shape twice, and a pair listed twice in either order. |

## Done when

- [x] You have approved this plan (and the three changes to §5.3).
- [x] The round-trip proptests pass, serialized values match their schemas, and every validation rule has a
      failing-case test.
- [x] `cargo xtask check` is green.
- [x] The "Results" section below is filled in, and the step is one commit on `m0`.

## Not in this step

- Loading `config/station.toml` into a `Station` (step 12, `vision-station`), and the importer that writes it (step 12).
- Command and event types (M1), plans and policy cards (M2, M5).
- A committed snapshot of the JSON Schemas for MCP clients to depend on: M2, when the MCP tools exist.
- Enforcing that only hardware creates `Measured` samples (M3).

## Results

Built 2026-12-03.

**What exists:** the `vision-types` crate (`ids.rs`, `model.rs`, `pose.rs`, `provenance.rs`, `station.rs`,
`validate.rs`) with 40 tests in `tests/`, and `JointLimits::UR5_CB3` in `ur-kinematics`. M0 §5.3 and the provenance
convention in `docs/milestones/README.md` describe the three approved changes; README lists the crate.

**Measured:**

| What | Result |
|---|---|
| Round trips, 2000 cases each (`cargo xtask check`) | station through JSON and TOML, `Pose`, `Frame`, `ArmModel`, `Source`, `Freshness`, `Stamped<Joints, S>` for all five `S`: exact, and serializing again gives the same text |
| Schemas (boon, JSON Schema 2020-12), 2000 cases each | every serialized station, sample (all five sources) and frame is accepted |
| Soak: every property at `PROPTEST_CASES=100000`, release | all 40 tests pass; 2 min 12 s (`roundtrip.rs` 38.1 s, `schema.rs` 18.5 s, `validate.rs` 13.4 s) |
| `serde_json` without `float_roundtrip` | not exact: `8.647739143686805e-27` comes back as `8.647739143686804e-27` (one bit), and two other minimal failing cases like it. With the feature, no failure in the runs above. |

**Hand checks: deliberate failures,** in a scratch copy with its own target directory; each exit code 1, at **test**:

| Change | Failed tests |
|---|---|
| `serde_json` without `float_roundtrip` | `station_through_json`, `stamped_through_json`, `pose_frame_model_source_freshness_through_json` |
| `ArmDef` without `deny_unknown_fields` | `malformed_stations_are_refused` (the schema and serde accept `"colour"`) |
| a `Measured` that also accepts `"simulated"` | `a_sample_is_only_read_as_its_own_source` (`cargo test` stops at the first failing file, before `schema.rs`) |
| `home` checked against limits that aren't usable | `rule_4_numbers_are_finite`, `rule_7_limits_are_ordered_and_within_the_model` (a second problem appears) |
| a box size of 0 accepted | `rule_6_sizes_and_radii_are_positive_and_frames_exist` |

**Different from the plan:**
- **The `UR5_CB3` limits test is in `ur-kinematics`** (`ur10e_and_ur5_cb3_limits_match_ur_description`, next to the
  UR10e's, which it replaces), since the constant is that crate's. `vision-types`' `model.rs` checks that each model
  maps to its constants.
- **`Stamped`'s `source` is a field holding the marker** (`source: Simulated`, zero bytes) rather than a hidden
  `PhantomData`. serde's derive then writes and checks the name, and constructing a sample says its source.
  `Stamped::source()` gives the `Source` value.
- **`Stamped::age(now)` returns `Option<Duration>`:** `None` for a sample stamped after `now` (a clock or session
  mix-up), which `Freshness::of` turns into `Unknown`, never `Fresh`.
- **Every struct refuses unknown fields** (`deny_unknown_fields`), so a typo in `station.toml` is an error, and the
  schemas say `"additionalProperties": false`. `schema.rs` also refuses an unknown field, an unknown arm model and an
  excluded "pair" of three, each by the schema *and* by serde.
- **`Frame` parsing requires a well-formed id** after the `/`, and the `Frame` schema has the matching pattern;
  `schema.rs` checks that the two agree. Station ids, as planned, deserialize from any string and are checked by
  `validate()`, so their schema has no pattern.
- **Problem paths** name a list element by its id when the id is well formed (`arms[ur10e-1]`) and by its index
  otherwise (`arms[0]`). A duplicated id is reported once, naming every place by index.
- **`thiserror`** is a dependency, for `FrameError` (the conventions: libraries use `thiserror`).
- **The schema tests run proptest's `TestRunner` directly,** so each schema is compiled once rather than per case.
- **Two fixes while building:** a test renamed the table, which the good station's excluded pair names, so it got
  two problems; it now renames the cube's box. And clippy refused `1.5707963` (an approximate π/2) in a test.

**Tests:** 204 in all, passing: 40 in `vision-types` (model 3, pose 5, provenance 6, roundtrip 4, schema 6,
validate 15, doctest 1), 62 in `ur-kinematics`, 102 in `xtask`.

**`cargo xtask check`:** green, exit code 0. With everything built: policy 0.00 s, fmt 0.17 s, clippy 0.32 s, test
14.53 s; 15.03 s in all (2.75 s at step 4). The new time is `vision-types`' 2000-case properties in a debug build:
`roundtrip.rs` 5.72 s, `schema.rs` 3.58 s, `validate.rs` 1.67 s.
