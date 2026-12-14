# M0 Foundations

## 1. Goal and demo

Build everything later milestones stand on, and check it against v1 so it's trusted from day one:
- the workspace and toolchain;
- shared kinematics, types and the safety shield;
- the five-arm station with collision checks;
- the asset pipeline, telemetry conventions, and the Vision viewer.

There is no daemon and no console yet.

**Demo:** `cargo xtask demo-rrd` writes `runs/demo/station.rrd`. `vision-viewer runs/demo/station.rrd` shows the station
(tables, conveyors), the 5 arms (4× UR5e, 1× UR10e) at their saved poses with Menagerie meshes, toggleable collision
proxies, and a replay of megatron's recorded jog sessions computed by Vision's kernel.

## 2. Prerequisites

- Rust 1.99.0 (installed), Node 22 (installed; megatron pins 24.15, so if the oracle export fails on 22, install 24.15
  with nvm for that one step), git, network access for the Menagerie fetch.
- **Read-only** access to `~/Work/megatron` (commit `429418c`) and `~/Work/ai-ur5` (commit `1656393`; its
  `runtime/` is **uncommitted**, so Vision records the copy's file hashes).
- **Read-only** access to `~/Work/miercuri` (commit `9f6c808`):
  - `twin/DIGITAL_TWIN.vcmx`, SHA-256 `65f9431801705d05abc3084d74a7d43adce81ada84d53a2f7fa8910146912126`, the exact
    archive megatron's manifest was built from;
  - `electron-viewer/scripts/` is **uncommitted**, so Vision records the copied files' hashes.
- A second archive for tests: `~/Work/proiect_miercuri/course/twin/DIGITAL_TWIN.vcmx`, SHA-256
  `cfa71da490a664a5c27fcc22c7095848fbb536b635656b79cc234fad27a228e3`. It differs from the first only in 4 RTDE signal
  port indices (0 → 100); the geometry is identical.
- No hardware.

## 3. Scope

**In scope:**
- Workspace and `xtask`.
- `ur-kinematics` (copied, plus UR10e and CB3 UR5 constants).
- `vision-types`, `vision-safety`, `vision-vcmx`, `vision-station`, `vision-telemetry`, `vision-viewer`.
- Asset fetch: Menagerie, and a local copy of the station archive.
- Station import from the `.vcmx` (Rust), with fixed equipment and movable objects kept apart; station check.
- megatron's outputs recorded once (Node) as test oracles.
- Differential tests against megatron and ai-ur5.
- Benchmarks; README, AGENTS.md, CLAUDE.md; decision records 0001–0005.

**Out of scope:**
- Any running daemon, network API, backend or UI besides the viewer (M1).
- Continuous (swept) collision (M1 stretch / later).
- MuJoCo (M4).
- The archive's Visual Components behaviours (conveyor motion, sensors, signals, Python scripts). They are never
  executed or simulated; megatron didn't simulate them either.
- The 79 catalog meshes missing from the archive. An OBJ export from Visual Components could add them later.

## 4. Deliverables

```
vision/
  Cargo.toml  rust-toolchain.toml  rustfmt.toml  .cargo/config.toml  .gitignore
  README.md  AGENTS.md  CLAUDE.md (= "@AGENTS.md")
  xtask/                    cargo xtask {check, assets, station, demo-rrd, bench}
  crates/ur-kinematics/     copied + PROVENANCE.md (source repo, commit, file SHA-256s)
  crates/vision-types/
  crates/vision-safety/
  crates/vision-vcmx/       .vcmx importer + PROVENANCE.md (miercuri and megatron sources, file SHA-256s)
  crates/vision-mjcf/        MJCF parser for Menagerie's arms (bodies, joints, visual and collision geoms, sites)
  crates/vision-station/
  crates/vision-telemetry/
  crates/vision-viewer/     bin
  assets/
    tools/export-megatron-oracle.mjs   one-off Node script: runs megatron's own code, writes oracle/ (never station data)
    tools/megatron-loader.mjs          lets plain Node load megatron's TypeScript; records its expression evaluations
    tools/extract-station-reference.mjs  copies megatron's utils/station.json without its RTDE server addresses
    oracle/layout-manifest.json        megatron's manifest of the archive (no network addresses): ORACLE for parsing
    oracle/expressions.json            each VC expression with megatron's result: ORACLE for expressions
    oracle/station.v1.json             megatron StationDefinition (mm, deg, VC joint chains): ORACLE for station extraction
    oracle/fk-samples.json             megatron FK at random joints, per arm: ORACLE for the VC→DH mapping
    oracle/shapes/*.json               megatron collision shapes per pose: ORACLE for collision
    oracle/pairs.json                  random shape pairs with megatron's intersect answer: ORACLE for collision
    oracle/jog/*.json                  recorded megatron engine sessions: ORACLE for jog/IK
    oracle/station-reference.json      megatron's reference poses (whole mm and degrees): REFERENCE for `xtask station check`
    oracle/PROVENANCE.md               megatron commit, Node and three versions, seed, SHA-256 of every file (policy rule 9)
    station/station.glb                static equipment visuals, written by vision-vcmx (robots and objects excluded)
    station/PROVENANCE.md              archive hash, output hashes, asset-rights status (the importer's version is its commit)
  config/station.toml               Vision's station definition (SI): written by the import, reviewed, then hand-maintained
  .local/menagerie/                 gitignored: Menagerie @370c43965323c0944b433b202aac5058b5f907a9
  .local/vcmx/DIGITAL_TWIN.vcmx     gitignored: copied by `xtask assets fetch`, hash-checked, never committed
  .local/vcmx/DIGITAL_TWIN.second.vcmx   the second archive (§2), the same way
  docs/milestones/M0-steps/NN-*.md  one plan + result record per work-breakdown step
  docs/decisions/0001..0005
  docs/reports/M0.md  vcmx-import.md  station-check.md
```

## 5. Design

### 5.1 Workspace
- `[workspace.lints.rust] unsafe_code = "forbid"`, with `clippy::all` as warnings and `-D warnings` in `xtask check`.
- `[profile.dev] debug = "line-tables-only"`. `[profile.release] lto = "thin"`.
- `xtask` is a plain Rust binary crate (no `just`), so every task runs anywhere Rust does.
  - `check` runs the repo policy checks (the workspace rules, checked in code), fmt, clippy and test, and stops at the
    first failure.

### 5.2 `ur-kinematics` (copied)
- Copy `ai-ur5/runtime/crates/kinematics/{src,tests,benches,Cargo.toml}` along with `tests/fixtures/mujoco_ur5e_fk.json`
  and `properties.proptest-regressions`. Keep the API unchanged:
  `Kinematics::{new, with_tool, fk, fk_flange, frames, jacobian, singularities, ik, ik_with_q6, ik_nearest, ik_dls, dls_step}`,
  `DhParams::{UR5E, UR5E_MENAGERIE}`, `JointLimits::UR5E`, `pose_error`, `wrap_angle`.
  - The inline tests in `src/` move to `tests/` (policy rule 6).
  - glam 0.33, the version Rerun 0.43.2's SDK types use, instead of ai-ur5's 0.34. The unmodified crate passes all its
    tests on glam 0.33.12.
- Add these constants. Each value must be checked against UR's published DH table when added, citing the source in a
  doc comment:
  - `DhParams::UR10E`: d1 0.1807, a2 −0.6127, a3 −0.57155, d4 0.17415, d5 0.11985, d6 0.11655.
  - `DhParams::UR5_CB3`: d1 0.089159, a2 −0.425, a3 −0.39225, d4 0.10915, d5 0.09465, d6 0.0823. This one is in case the
    real arm turns out to be a CB3.
  - `JointLimits::UR10E`.
- Add `DhParams::UR10E_MENAGERIE` if Menagerie's UR10e rounds its geometry. Derive it from the Menagerie UR10e MJCF.
  - **Done in step 4:** d1 0.181, a2 −0.613, a3 −0.571, d4 0.174, d5 0.12, **d6 0.117**. These are the values of the
    URDF Menagerie converted its UR10e from (ros-industrial `ur_e_description`), and its wrist-3 mesh ends at 0.1168 m.
    Menagerie's own `attachment_site` is at 0.100 m (the UR5e's value), 17 mm inside the wrist, so the fixture uses a
    flange site at 0.117 m, and a test pins the difference. Details: [step 4](M0-steps/04-ur10e-fixture.md).
- **Fixture:** `ai-ur5/scripts/export_kinematics_fixtures.py` is adapted as
  `crates/ur-kinematics/tools/export_mujoco_fixture.py` (needs only `mujoco` and `numpy`; reads a Menagerie checkout at
  the pinned commit) to produce `mujoco_ur10e_fk.json` from Menagerie `universal_robots_ur10e`. It runs once with the
  ai-ur5 venv, and the output is committed.
- Keep the crate allocation-free and I/O-free: IK and DLS run inside the 500 Hz control loop from M1 on.
  - **Zero-allocation test:** a counting global allocator (from a crate, so Vision's code stays free of `unsafe`) wraps
    calls to `fk`, `frames`, `jacobian`, `ik`, `ik_nearest`, `ik_dls` and `dls_step`, and asserts zero allocations. It
    lives in its own test binary so other tests can't add to the count.
- ai-ur5's wasm32 rule is **dropped**. It existed so megatron's browser viewer could use the crate, and nothing in Vision
  runs in a browser. The crate's description and doc comments that mention wasm are updated, and PROVENANCE.md records
  the change.

### 5.3 `vision-types`

Plain data plus validation. No I/O. Built in [step 5](M0-steps/05-vision-types.md).
- `ArmId(String)` (and `ObjectId`, `ShapeId`, `SessionId`, `StationId`), `ArmModel { Ur5e, Ur10e, Ur5Cb3 }`,
  `Joints = [f64; 6]`.
- `Pose { translation: [f64; 3], rotation: [f64; 4] }`, the wire form itself, with `to_affine()`/`from_affine()`
  converting to and from `DAffine3`. (A `DAffine3` inside could not round-trip exactly.) `Frame { World, Base(ArmId),
  Flange(ArmId), Tcp(ArmId), Camera(String) }`, on the wire as `world`, `base/<arm>`, … .
- `Source`, `Stamped<T, S>` and `Freshness`, as in the conventions in [README](README.md). The source is a type
  parameter (`Measured`, `Simulated`, …), so mixing sources is a compile error, and a sample can't be deserialized as
  another source's.
- `StationDef`:
  - top level: `{ id, name, arms: Vec<ArmDef>, equipment: Vec<EquipmentDef>, objects: Vec<ObjectDef>, excluded_pairs: Vec<(ShapeId, ShapeId)>, omissions: Vec<String> }`;
  - `equipment` is fixed (tables, conveyors, panels): `EquipmentDef { id, name, kind, pose: Pose, boxes: Vec<BoxProxy> }`,
    one per component, its boxes in its frame (step 12 grouped it so: a flat list of boxes lost the components).
    `objects` are the movable items (cubes, stackable boxes), the same shape: `ObjectDef { id, name, kind, pose: Pose,
    boxes: Vec<BoxProxy> }`. M0 treats objects as fixed obstacles; from M5 on, skills move them.
  - `ArmDef { id, name, model, t_world_base: Pose, home: Joints, tool: ToolDef, link_capsules: Vec<CapsuleDef>, attachments: Vec<BoxProxy>, limits: JointLimitsDef }`
    (`JointLimitsDef` is the serde form of `ur_kinematics::JointLimits`);
  - `ToolDef { t_flange_tcp: Pose, mass_kg, cog_m }`;
  - `CapsuleDef { id, frame, a, b, radius }`: a segment in DH frame `frame` (0 = base … 6 = flange), with a radius.
- `StationDef::validate() -> Result<(), Vec<Problem>>`. Port of megatron `shared/contracts.ts::isStation`:
  - at least one arm; well-formed ids (`[a-z0-9][a-z0-9_-]*`, at most 64) and non-empty names; unique ids (across
    arms, objects and shapes); finite numbers; unit quaternions; positive sizes and radii; limits ordered and within
    the model's; `home` within limits; non-negative tool mass; excluded pairs naming two different real shapes, once.
  - Each `Problem` is a sentence that starts with where it is (`arms[ur10e-1].home[2]`) and says how to fix it.
- No command or event enums yet: M1 defines commands as gRPC messages, and they come with that API.
- Derives `serde` + `schemars::JsonSchema`. The schemas are reused by MCP in M2.

### 5.4 `vision-safety`

Pure logic: no threads, no clocks (time is passed in). This is the shield every backend goes through. Built in
[step 6](M0-steps/06-vision-safety.md).

```rust
pub struct Limits {
    pub joints: JointLimits,           // the arm's limits narrowed by a margin (default 2°) on each side
    pub max_joint_vel: [f64; 6],       // rad/s
    pub max_joint_acc: [f64; 6],       // rad/s²; stops decelerate at these too
    pub max_tcp_speed: f64,            // m/s
    pub workspace: Workspace,          // TCP, in the arm's base frame
}
pub struct Workspace { pub aabb: [(f64, f64); 3], pub r_inner: f64, pub r_outer: f64 }  // box + keep-out cylinder + reach

pub enum Verdict { Pass(Joints), Limited { q: Joints, why: Intervention }, Reject(Refusal) }
impl Shield {
    pub fn new(limits, model, kinematics, start: Joints) -> Result<Shield, ShieldError>;
    pub fn check(&mut self, target: &Joints, dt: f64) -> Verdict;              // per tick
    pub fn preflight(&self, traj: &[Joints], dt: f64) -> Vec<PreflightProblem>; // a dry run of check
}
pub struct Watchdog { /* timeout */ }             // feed(t), expired(t), t: SessionTime
pub struct StopProfile { /* per-joint decel */ }  // stopj-like: each joint to 0 at its acceleration cap
```

**Policy:**
- The shield keeps the last target it let through and its velocity; the caller passes only the new target.
- Joint-limit and workspace violations, non-finite targets and bad time steps are **rejected**, and the caller must
  stop. A rejection **latches** the shield: everything after it is refused until the arm is stopped and re-armed.
- Velocity and acceleration excess is **limited**: the step is scaled down, keeping its direction, and logged as an
  intervention. When no scale fits (a reversal sharper than the deceleration allows), each joint is clamped instead.
- **Stopping distance:** each joint's speed towards a limit is capped so a stop at its acceleration cap ends inside
  the narrowed limits. (A 2° margin is far less than the 15.8° it takes to stop from 1.05 rad/s at 2.0 rad/s².)
- The TCP must be inside the AABB **and** have a horizontal distance from the base column between `r_inner` and
  `r_outer`.
- TCP speed is checked with `ur-kinematics` FK on consecutive targets. Over the cap, the step is slowed to 99% of it.
  It is rejected only if even braking cannot bring it under.
- `preflight` reports every sample `check` would limit, up to the first it would refuse.

**Type-state:** `Arm<S>` with `S ∈ {Disconnected, Monitoring, Armed}`.
- The motion method (`servo`) exists only on `Arm<Armed>`.
- `Arm<Monitoring>::arm(self, ArmToken, at)`. `ArmToken` has a private field and is neither `Copy` nor `Clone`; arming
  uses it up. In M0 the only way to get one is `ArmToken::simulation()`. M3 adds the operator-authenticated arming
  path and splits tokens by backend.
- `Arm<Armed>::stop(self)` disarms and returns the stop ramp, so arming again needs a new token (invariant 7).
- Compile-fail tests (`trybuild`) prove that `servo` on `Arm<Monitoring>` or `Arm<Disconnected>`, a forged or reused
  token, and `servo` after `stop` do not compile.

**Numbers.** Config may lower any of them, never raise them above the model's ceiling.

| Number | UR5e | UR10e | CB3 UR5 | Source |
|---|---|---|---|---|
| Joint velocity ceiling | 180°/s all | 120°/s base and shoulder, 180°/s the rest | 180°/s all | `ur_description` `config/<model>/joint_limits.yaml` (UR5e/UR10e manuals v5.8, UR5/CB3 manual v3.13) |
| Joint velocity default | 1.05 rad/s (60°/s) | 1.05 rad/s | 1.05 rad/s | bring-up choice |
| Joint acceleration | 2.0 rad/s² | 2.0 rad/s² | 2.0 rad/s² | choice; UR publishes no acceleration limits, so it is also the ceiling |
| TCP speed | 0.25 m/s | 0.25 m/s | 0.25 m/s | bring-up choice; no cited ceiling, so it is also the ceiling |
| Joint margin | 2° | 2° | 2° | choice |
| `r_inner` / `r_outer` | 0.20 / 0.80 m | 0.20 / 1.20 m | 0.20 / 0.80 m | UR5e: v1 `python_urtde` `REACH`; UR10e: choice; CB3 UR5: the UR5e's |
| AABB | ±`r_outer` on x, y, z | same | same | the box around the reach cylinder; stations narrow it |

The force cap (F/T) comes with M3.

### 5.5 `vision-station`

**Load:** `config/station.toml` → `StationDef` → validate → `Station`. A `Station` holds per-arm
`ArmKinematics { kin: ur_kinematics::Kinematics, t_world_base, limits }` and the collision model.

**Kinematics source of truth: UR DH, not megatron's chain.**
- megatron models each arm as a Visual Components chain: per-joint 4×4 `offset`, axis `['Z','Y','Y','Y','X','Z']`,
  `sign`, degrees, millimetres. Each robot's `base` matrix comes from the recovered scene.
- Vision uses `ur-kinematics` DH for each model. Real UR controllers speak DH, and the same crate runs in the 500 Hz runtime.
- **The mapping** (decision 0003, step 10): the chains are UR-nominal, and map exactly onto `DhParams::UR5E`/`UR10E`
  with `q_dh = deg2rad(q_vc)`, the same base frame, and the VC flange a quarter turn about the flange axis
  (`T_world_vcflange = T_world_vcbase · FK_dh(q_dh) · Rz(+90°)`). Over megatron's 10,000 FK samples they agree within
  9.2e-13 mm and 3.9e-16 rad. No numerical fit was needed. `vision_vcmx::kinematics::check_chain` checks each imported
  robot against it, so a chain that isn't nominal is refused rather than mapped wrong.

**Collision model:**
- **Arm link proxies** come from Menagerie's collision geometry (`class="collision"` capsules and the wrist 3 cylinder
  in `ur5e.xml` and `ur10e.xml`): 9 per arm, each a capsule in the DH frame its body is rigid in. The cylinder
  becomes the capsule that contains it, and the base has none. This is closer to the real arm than megatron's
  frame-origin-to-frame-origin capsules, which overlap by construction ([decision 0004](../decisions/0004-menagerie-link-proxies.md),
  step 14; `cargo xtask station compare` measures the difference).
- Gripper attachments are boxes: megatron's tool boxes for RG2/RG6, re-expressed in the flange frame.
- Equipment and objects are the boxes the importer derives (megatron's rule: one box per visible mesh), in world
  metres. In M0 both are fixed obstacles.

**Kernels.** Port these from `megatron/src/simulation/collisions.ts`:
- `segment_segment_dist2` (capsule–capsule);
- `segment_box_dist2` (exact, piecewise: capsule–OBB);
- OBB–OBB separating axis test (three's `OBB.intersectsOBB`, Gottschalk).

New in Vision:
- `clearance` for every pair type: the distance between the two shapes, 0 when they touch or overlap, never negative.
  Box to box is the least exact distance from any of the 24 edges to the other box. Clearance becomes a shield margin
  later.
- A sweep-and-prune broadphase over world AABBs.

megatron's thresholds were in millimetres; the kernels use them converted to metres (built in
[step 13](M0-steps/13-collision.md), which checks them against megatron's answers on its own shapes).

**Pair filtering.** Port these rules exactly (megatron's `detectCollisions`):
- Skip pairs where neither shape belongs to an arm (equipment and objects).
- Within one arm:
  - skip links that are adjacent (|i−j| ≤ 1; a capsule's link number is its DH frame);
  - skip two attachments;
  - skip attachments against links 4–5.
- Skip `excluded_pairs`, which hold the base-mount pairs.
- Test only pairs whose world AABBs touch or overlap (inclusive, as three.js `Box3.intersectsBox`).

**API** (as built in step 13):
- `Station::load(path)` / `Station::new(&StationDef)`: validated, with the pair rules precomputed as a bit matrix.
- `Station::shape_set() -> ShapeSet` allocates once. `Station::update(&mut ShapeSet, &[Joints])` (one per arm, in
  order) then moves the arms' shapes without allocating, and refuses a wrong count or a non-finite value.
- `Station::detect(&mut ShapeSet) -> Vec<CollisionPair>` and `detect_into(.., &mut Vec)`: pairs of shape indices,
  sorted. `detect_exhaustive` is megatron's O(n²) loop, kept as the broadphase's oracle.
- `Station::clearance(&ShapeSet, a, b) -> Option<f64>`.

### 5.6 Station import and assets

The station's source is `DIGITAL_TWIN.vcmx`, a Visual Components 4.9.2 layout. Only Visual Components (Windows x64,
licensed) can open it, so Vision imports it with its own Rust importer. Nothing reads a `.vcmx` at run time: Vision runs on
`config/station.toml`.

**What the archive holds:** a zip with `model.xml`, `layout.rsc` (VC's ASCII record tree: 4.8 MB, 182,554 records),
materials, a texture and 5 small embedded 3DS meshes. PackAndGo is off, so the meshes of the 7 catalog components
(UR5e, UR10e, Table A, Conveyor, Block Geo, RG2, RG6; 79 meshes) are **not** inside. It also holds the lab's network
addresses (one RTDE server per arm), so it is never committed.

**`cargo xtask assets fetch`**
- Menagerie: a sparse, shallow git checkout of `google-deepmind/mujoco_menagerie` at the pinned commit into
  `.local/menagerie/` (`universal_robots_ur5e/`, `universal_robots_ur10e/`, `robotiq_2f85/`), then verifies the commit.
- The archives: copies `DIGITAL_TWIN.vcmx` (default source `~/Work/miercuri/twin/`, or `--vcmx <path>`) and the
  second archive (default `~/Work/proiect_miercuri/course/twin/`, or `--second-vcmx <path>`) to `.local/vcmx/`, each
  checked against its pinned SHA-256 before the copy is kept. What is already in place is left alone.
- Built in [step 8](M0-steps/08-vcmx-reader.md). The two archives differ only in 4 `PortIndex` values in a behaviour's
  connectivity settings, so their layouts are equal apart from hashes and `layout.rsc`'s size.

**`vision-vcmx`** ports the v1 chain (miercuri's importer, then megatron's scene and station builders) into one crate.
Only `xtask` depends on it.
1. **Archive** (its own small zip reader over `flate2`; the `zip` crate brought 50 crates): `model.xml` → `ModelUrl` → the `.rsc` entry. Limits on entry count, entry size and total size;
   entry names with `..` or absolute paths are refused. SHA-256 of the archive and of every entry is recorded.
2. **`.rsc` parser** (port of `vc-parser.mjs`): the `VCMD…COMPONENT` header, then records `Key value… { children }`
   with quoted strings and numbers. Source line numbers are kept. Errors name the line; the parser never panics.
3. **Layout model** (port of `import-vcmx.mjs`): components (`rSimResource`), scene nodes, shared node classes,
   feature trees, variables, DOFs, robots (`RobotModelID`; 6 rotational joints with value, limits and offset
   expression), embedded meshes, and missing catalog resources. Behaviours are kept as type, name and line only. Their
   contents (scripts, signals, connection settings) never enter the model, so no address can reach an output.
4. **VC expressions** (port of `vc-expression.js`): the same restricted grammar and functions (`min`, `max`, `sind`,
   `asind`, `Vector`, `Tx/Ty/Tz`, `Rx/Ry/Rz`, `Sx/Sy/Sz`, `.` for matrix composition, `?:`). `{mm}`/`{deg}` suffixes are
   stripped, depth is limited to 20, non-finite results are rejected, and unknown syntax or functions fail closed.
   Nothing in the archive is ever executed.
5. **Geometry** (port of `recovered-scene.js`): transform, switch, box, cylinder, cone and sphere features; embedded 3DS
   meshes (a small chunk parser); and the stand-in shapes megatron draws for the catalog components whose meshes are
   missing. Unsupported features (extrude, revolve, wedge and clones: 131 in this archive's layout, 66 of them reached
   by the scene) are skipped and listed with their line numbers, as megatron does: 85 skipped features in all, with
   9 node offsets whose expression fails and 10 switch choices megatron doesn't draw (measured in step 9).
6. **Station** (port of `station.ts::createStation`): robot bases, VC joint chains and saved joints; tool boxes in the
   flange frame; one box per visible mesh; base-mount exclusions. Then the split: nodes from `Cube.vcmx` and
   `Stackable Box.vcmx` become **objects**, everything else that isn't a robot is **equipment**. The list of object
   components is configurable.
7. **Outputs:** the station in megatron's shape (millimetres, megatron's ids; `xtask station import` converts it to a
   `StationDef`, and refuses an unknown robot model there), `station.glb` (equipment only; robots come from Menagerie, and objects are drawn from
   their boxes so they can move later), and an import report: counts, skipped features with lines, missing catalog
   meshes and the archive hash. No addresses.

**`cargo xtask station import [--vcmx <path>]`** runs `vision-vcmx` and converts the result to Vision's form: SI units,
Vision ids (from names: `UR5e #4` → `ur5e-4`), model names, and the VC→DH mapping (decision 0003; a robot whose chain
isn't its model's is refused). Its link capsules are megatron's (segments between the VC joint origins, constant in DH
frame `i`) until decision 0004 (step 14) chooses Menagerie's. Tool mass and centre of gravity are 0, listed as an
omission: no source gives them. Built in [step 12](M0-steps/12-station-import.md).
- If `config/station.toml` doesn't exist, it is written. If it exists, the import writes `config/station.imported.toml`
  and `docs/reports/station-import-diff.md` (what was added or removed, and what moved and by how much) and changes
  nothing else. Hand edits are never overwritten.
- It writes `assets/station/station.glb`, `docs/reports/vcmx-import.md` and `assets/station/PROVENANCE.md`; all of them,
  and `config/station.toml`, are committed, and a test checks that none holds an address from the archive.

**`assets/tools/export-megatron-oracle.mjs`** is a one-off, run with megatron's own `node_modules`, so Vision has no JS
dependencies. It records megatron's outputs; Vision's station data never comes from it. Built in
[step 7](M0-steps/07-megatron-oracle.md): it runs on plain Node 22.18.0 (`--experimental-transform-types`, plus
`megatron-loader.mjs` for megatron's extensionless imports), refuses another Node version or a megatron tree that differs
from its commit, and `--check` re-runs it without writing.
1. Load the station exactly like `megatron/tests/fixture.ts`: `parseManifest`, then `buildRecoveredScene` with
   `TDSLoader` on `public/assets/recovered/*.3ds`, then `createStation`. Write `station.v1.json` and copy the manifest.
2. Evaluate every expression the scene and station builders evaluate, with the same variables, using megatron's
   `evaluate`. Write `expressions.json`, including failures and their messages.
3. `forwardKinematics` at 2,000 random joint samples within limits, per arm → `fk-samples.json`. (2,000 rather than
   10,000: the mapping's error is systematic, and 10,000 would be 18 MB.)
4. **Jog sessions.** Drive megatron's `SimulationEngine` directly with **explicit** `now` and `elapsed` (deterministic):
   - every robot × axis {0,1,2} × direction {−1,+1} × speed {10,25,50};
   - 2 s of 20 ms ticks with a heartbeat every 80 ms (as megatron's app sends them), recording per tick: joints, tool
     position, collisions, message, and whether the jog stopped.
   - Plus 3 scripted stop cases: heartbeat gap > 250 ms, elapsed > 100 ms, and an unreachable target (jog until the solver stops).
5. `collisionShapes` → `shapes/`: the static shapes once, and the moving arm's shapes at every 10th tick and wherever
   the collision set changes. (Every tick would be 16 MB. megatron's shapes are a fixed function of its joint chain in
   `station.v1.json`, so step 13 can rebuild the rest.) Plus 20,000 random shape pairs, stored as small integers, with
   megatron's `shapesIntersect` → `pairs.json`.
6. Scan every output for the archive's network addresses and host settings, and write nothing on a match.
7. Write `PROVENANCE.md`: megatron commit, Node version, three version, seed, SHA-256 of every output and tool. Re-running
   must give identical hashes; policy rule 9 re-checks them on every commit.

**`cargo xtask station check`** ports `megatron/scripts/check-station.ts`. It compares `config/station.toml` with
megatron's `utils/station.json`, allowing 0.5 mm per coordinate and 0.5° of yaw (the reference rounds to whole units;
megatron's yaw wrap), and writes `docs/reports/station-check.md`; it exits 1 on any mismatch.
- **The reference** holds the lab's RTDE server addresses, so only an extract without them is committed:
  `assets/oracle/station-reference.json`, written by `assets/tools/extract-station-reference.mjs`.
- **What it compares:** all 78 reference components (robots, tables, conveyors, boxes, cubes, button panels, LEDs and
  floor labels), matched by name. The gate counts megatron's 13 (5 robots, 3 tables, 5 conveyors).

**Asset rights.** The status goes in `assets/station/PROVENANCE.md` (open question 5). The archive is never committed.
Menagerie licences are copied alongside the fetched models.

### 5.7 `vision-telemetry`

Rerun `=0.43.2`, features `sdk`, `glam`, `server`.

**Sinks:**
- `Telemetry::start(cfg)` builds a `RecordingStream` with `set_sinks((GrpcServerSink::new(bind, port, opts), FileSink::new(path)))`.
  - Defaults: bind `127.0.0.1`, port 9876, `.rrd` at `runs/<session>/session.rrd`.
  - Verified from the 0.43.2 source: `RecordingStreamBuilder::set_sinks(impl IntoMultiSink)` takes a tuple, and
    `GrpcServerSink::new(bind_ip, port, ServerOptions)` exists.
- Memory limit: 25% of RAM (Rerun's default for `serve_grpc`). `ServerOptions::default()` is 1 GiB, so Vision sets
  `MemoryLimit::from_fraction_of_total(0.25)` itself (step 15).

**Robot visual model.**
- Parse the Menagerie MJCF into a body tree: `pos`, `quat`, joint axis, visual geoms with mesh file and material rgba.
  The parser is its own crate, `vision-mjcf` (`roxmltree`; built in step 11), because step 14 needs its collision
  geoms before this crate exists.
- Log each link's meshes once per arm and source, as static `Mesh3D` with `albedo_factor` set from the material.
  Step 15 measured why not `Asset3D` (OBJ): Menagerie's OBJs are 30 MB of text per arm. Welded by position, with
  area-weighted normals, a UR5e is 63,861 vertices for 121,783 triangles.
- Each tick, log one `Transform3D` per body in the arm's base frame: the station's (nominal) DH frame `k` times the
  body's offset from it (`vision_station::proxies::body_offsets`), the offsets the link proxies use. Meshes and proxies
  therefore move together; on nominal DH the meshes are up to 1.478 mm (UR5e) and 1.534 mm (UR10e) from Menagerie's own
  placement.
- **Test:** the Menagerie body-chain TCP matches `ur-kinematics` with `UR5E_MENAGERIE` to 1e-9 m. Measured in step 11:
  1.1e-15 m for both arms (the UR10e's site moved out 17 mm to the flange), and 8.5e-16 m against MuJoCo's own poses.

**Entity paths:**

| Path | What | Kind |
|---|---|---|
| `world/station` | `station.glb` | static Asset3D |
| `world/station/proxies/{shape}` | equipment boxes | static Boxes3D, hidden in blueprint by default |
| `world/objects/{object}` | movable objects (cubes, boxes), drawn from their boxes | Boxes3D (static in M0; moved from M5) |
| `world/arms/{arm}` | `T_world_base` | static Transform3D |
| `world/arms/{arm}/{source}/{body}/{geom}` | link meshes + per-tick body transforms; `source` ∈ `measured`, `simulated`, `commanded`, `planned`, `estimated`; commanded/planned/estimated drawn translucent ("ghost", alpha 0.35) | Mesh3D + Transform3D |
| `world/arms/{arm}/{source}/tcp` | TCP axes | Transform3D + axes |
| `world/arms/{arm}/{source}/tcp_trail` | last 200 TCP positions (per source, invariant 3) | LineStrips3D |
| `world/arms/{arm}/proxies/link_{k}/{shape}` | link capsules and attachment boxes, under DH frame `k` at the checked pose | Capsules3D/Boxes3D |
| `world/collisions` | colliding pairs highlighted (both shapes redrawn red) | Capsules3D/Boxes3D |
| `world/arms/{arm}/shield/workspace` | workspace box | static Boxes3D |
| `plots/{arm}/q/{j}/{source}` | joint angles (deg for readability) | Scalars |
| `plots/{arm}/tcp_speed/{source}`, `plots/{arm}/loop_period_us` | | Scalars |
| `events/{arm}`, `events/shield/{arm}`, `events/session` | human-readable events with level | TextLog |
| `cameras/…`, `mind/…`, `plans/…` | reserved for M2, M6 | |

**Rates:** robot transforms and plots are decimated to 50 Hz per arm and source. A sample older than the last one
logged is dropped. Events are logged immediately.

**Blueprint:**
- Layout: a 3D view of `world/**`, a time-series panel per arm (q measured vs commanded), a TextLog panel for `events/**`,
  and a selection panel.
- Built with the SDK's blueprint API (decided in step 15: `re_sdk::blueprint` in 0.43.2 covers it). The proxies are
  hidden by a second 3D tab: "Station" leaves `world/**/proxies/**` out, and "Collision proxies" shows everything.

### 5.8 `vision-viewer`

A binary wrapping Rerun's viewer at exactly the SDK's version.
- **Option A:** depend on `re_viewer =0.43.2` and wrap `re_viewer::App` in an eframe app that preloads the Vision
  blueprint and connects to `rerun+http://<host>:9876/proxy` or opens an `.rrd` path.
- **Option B (fallback):** depend on `rerun =0.43.2` with features `run` and `native_viewer`, and call its CLI entry
  point with fixed args. This is how `rerun-cli` itself is built.
- Spike: half a day reading the 0.43.2 source and Rerun's `extend_viewer_ui` example, then pick an option.
- Option A is also how the M1 console embeds the viewer ([decision 0002](../decisions/0002-egui-console-with-embedded-viewer.md)),
  so decision 0005 records the embedding API it uses. If only option B works, the console falls back to a second window.
- Either way the viewer and the SDK never drift. A plain `rerun` install is *not* required.
- **Decided in step 16: option A** ([decision 0005](../decisions/0005-viewer-embedding.md)). `vision-viewer` holds
  `re_viewer::App` in its own eframe app (`ViewerApp`), through `re_viewer::external::{eframe, egui}` 0.37.0, with
  `re_viewer`'s default features off.

## 6. Work breakdown

| # | Task | Done when |
|---|---|---|
| 1 | Bootstrap: workspace, toolchain, lints, `.gitignore` (`target/`, `.local/`, `runs/`), `xtask check` with policy checks, README/AGENTS.md/CLAUDE.md | `cargo xtask check` green on the empty workspace; every policy rule has a failing-case test |
| 2 | Decision records 0001 (Rust + Python training split), 0002 (egui console with the Rerun viewer embedded) | merged |
| 3 | Copy `ur-kinematics` + PROVENANCE; add UR10E, UR5_CB3, UR10E limits; zero-allocation test | the 18 copied tests, the new constant tests and the zero-allocation test pass |
| 4 | UR10e Menagerie FK fixture + test | Vision FK matches MuJoCo UR10e TCP ≤ 1e-6 m over the fixture |
| 5 | `vision-types` (with `equipment` and `objects`) + validation + serde/JSON-schema round trips | proptest: serialize→deserialize = identity; every validation rule has a failing case |
| 6 | `vision-safety`: limits, shield, preflight, watchdog, stop profile, type-state, trybuild | proptests in §7 green; compile-fail tests green |
| 7 | `export-megatron-oracle.mjs` → `assets/oracle/` + PROVENANCE | outputs committed; re-running gives identical hashes |
| 8 | `vision-vcmx` part 1: archive reader, `.rsc` parser, layout model; `xtask assets fetch` copies the archive | the layout equals megatron's manifest on the real archive; parser property and malformed-input tests green |
| 9 | `vision-vcmx` part 2: VC expressions, geometry, station extraction with the equipment/objects split, `station.glb`, import report | expressions match `expressions.json`; the station matches `station.v1.json` within 1e-6 mm; the second archive gives an identical station |
| 10 | Decision 0003: VC→DH mapping fit + FK differential test | per-arm FK agreement numbers recorded; test asserts the recorded tolerance |
| 11 | Menagerie fetch + MJCF parser (bodies, visual and collision geoms) + equivalence test | ≤ 1e-9 m vs `UR5E_MENAGERIE` |
| 12 | `xtask station import` → `config/station.toml`; `xtask station check` | 13/13 PASS within 0.5 mm / 0.5°; re-importing the same archive gives an empty diff |
| 13 | Collision kernels + pair rules + broadphase; differential test on **identical shapes** | 100% agreement (§7) |
| 14 | Decision 0004: Menagerie link proxies; collision-pair comparison report vs megatron at saved poses | report lists pairs only one side finds, each explained |
| 15 | `vision-telemetry` sinks, entity conventions, robot visual model, blueprint | `.rrd` written; a test reads it back and checks entity paths exist |
| 16 | `vision-viewer` spike (A or B) + decision 0005 | viewer opens the demo `.rrd` with the blueprint |
| 17 | `xtask demo-rrd`: station + saved poses + jog fixtures replayed through Vision's IK | demo opens; jog paths visible |
| 18 | Benchmarks (criterion) + `docs/reports/M0.md` | table filled with measured numbers |

Each step gets its own plan in [`M0-steps/`](M0-steps/), approved before it is built.

## 7. Tests

**Property tests:**
- `ur-kinematics` (copied): `fk(ik(x)) ≈ x`, the Jacobian matches finite differences, IK solutions respect limits.
- Shield:
  - for random sequences of targets, no emitted `Pass`/`Limited` target leaves the joint limits or the workspace, and no
    step exceeds the velocity or acceleration caps;
  - a `Reject` never emits a target;
  - `StopProfile` brings every joint to 0 velocity in ≤ `max(|qd_i|)/a_i + dt`, with monotonically falling speed;
  - the watchdog expires exactly after its timeout.
- Collision kernels: symmetry (`d(a,b) = d(b,a)`), translation invariance, `intersects ⇔ clearance ≤ 0`.

**Differential tests:** oracles are committed as fixtures, so tests don't need Node.
- **FK:** for each of the 5 arms, 2,000 random joint samples within limits. megatron's `forwardKinematics` (evaluated by
  the export script, stored as fixtures) vs Vision's mapped DH. The tolerance from decision 0003 is asserted.
- **Collision on identical shapes:** feed megatron's own shapes (exported per fixture pose) to Vision's kernels.
  - Pair sets must be identical at every jog-fixture tick, plus 20,000 random shape pairs on the boolean intersect.
  - The jog sessions don't exercise much: in every recorded session the collision set stays the same throughout (step
    7). The random pairs carry most of the coverage.
  - Pairs within 1e-6 mm of touching are excluded as numerical ties.
- **IK accept/reject on jog fixtures:** Vision's solver (`dls_step` / `ik_dls` seeded like megatron's) must reproduce
  megatron's per-tick continue/stop decisions. Disagreements are allowed only where megatron's 3°-per-step rule or its
  finite-difference Jacobian differs from Vision's analytic one; each one is listed and explained in the report.
  - This is a *report*, not 100% agreement: the solvers differ by design. The gate checks positions while both continue.

**`.vcmx` importer:**
- **Parser:** one hand-written case per syntax form (nesting, quoted strings with escapes, empty values, numbers, line
  numbers); randomly generated record trees print and parse back to themselves (proptest); random bytes never panic;
  the real `layout.rsc` gives exactly 182,554 records.
- **Differential, on the real archive:**
  - the layout equals `oracle/layout-manifest.json` field by field (271 nodes, 100 components, 5 robots, 79 missing meshes);
  - every expression equals `oracle/expressions.json` (values within 1e-9; failures fail for the same reason);
  - the station equals `oracle/station.v1.json` (bases, joint chains, tool and equipment boxes, excluded pairs) within
    1e-6 mm.
- **Second archive:** gives an identical station, and `report::differences` names `layout.rsc` as the only entry that
  differs (its 4 differing values are behaviour connection settings, outside the layout model).
- **No addresses:** a test scans every output for IP addresses and host names found in the archive.
- **Malformed input,** from small archives the tests build, so they run on any checkout. Each fails with a specific
  sentence: not a zip; not a VC archive; `model.xml` missing or pointing to a missing entry; a truncated `.rsc`; entry
  names that escape the output folder; oversized entries; a robot without exactly 6 rotational joints; an unknown
  robot model (step 12, where models are mapped); circular or non-finite expressions; duplicate ids. An archive with PackAndGo on uses its embedded meshes.
- Tests that need the real archive read `.local/vcmx/`. If it is missing they fail with the command that fetches it;
  they are never silently skipped.

**Other tests:**
- **`ur-kinematics` zero allocation:** see §5.2.
- **Station check:** 13 components.
- **MJCF:** body-chain FK equivalence.
- **Telemetry:** write an `.rrd`, read it back with the SDK's decoder (`rrd` feature or `re_log_encoding` decoder), and
  check the expected entity paths and that the static assets exist.
- **Benchmarks** (criterion): FK, analytic IK (all 8), `ik_nearest`, one DLS step, `Station::shapes` and
  `Station::detect` for 5 arms + all equipment. Numbers go in the report.

## 8. Gate

Checked in [`docs/reports/M0.md`](../reports/M0.md) (step 18), box by box with its evidence. All boxes are met: the viewer
window was checked by hand on 2026-12-08.

- [x] `cargo xtask check` green: policy, fmt, clippy `-D warnings`, all tests (including zero allocation in `ur-kinematics`).
- [x] The `.vcmx` import reproduces megatron's manifest, expressions and station definition from the same archive, and
      the second archive gives an identical station.
- [x] The station check passes 13/13 within 0.5 mm / 0.5°.
- [x] FK differential within the tolerance recorded in decision 0003, for all 5 arms.
- [x] Collision differential on identical shapes: 100% agreement, excluding numerical ties.
- [x] Jog fixtures: while both kernels continue, the TCP positions agree within 0.1 mm per tick. The stop-decision
      differences are listed and explained in `M0.md`.
- [x] `vision-viewer` opens `runs/demo/station.rrd` with the Vision blueprint, showing the station, 5 arms with meshes,
      toggleable proxies, and the jog replays.
- [x] Benchmark table and decision records 0001–0005 written.

## 9. Risks and spikes

| Risk | Timebox | Fallback | Decision |
|---|---|---|---|
| VC chain ≠ UR DH (recovered model not nominal) | 1 day (closed in step 10: the chains are nominal, 9.2e-13 mm) | Use DH anyway; document the measured differences; megatron FK becomes a report, not an assertion. A future archive that fails `check_chain` falls back here | 0003 |
| The port misses a VC feature or a three.js geometry detail (e.g. how a mesh's bounding box comes out) | inside steps 8–9 | the differential tests find it; fix the port, or record the difference in the import report | import report |
| A future `.vcmx` (new layout, PackAndGo on, newer VC version) has records the importer doesn't know | n/a | unknown records are listed, never guessed; the import refuses only what it can't place | import report |
| Lab network addresses leak from the archive | n/a | archive never committed; behaviours kept as names only; a test scans every output for addresses | PROVENANCE |
| `re_viewer` embedding API unclear or unstable | 0.5 day | option B (`rerun` `run` + `native_viewer`) | 0005 |
| 8 GB RAM compiling `re_viewer` | n/a | `CARGO_BUILD_JOBS=2–4`; build the viewer in release once; it's a leaf crate | n/a |
| Asset rights unclear | n/a | keep station assets out of public releases; Menagerie only | PROVENANCE |

## 10. Open questions

- Q5 (asset rights).
- ~~Is the recovered station your real lab layout?~~ **Answered 2026-12-03: yes.** `config/station.toml` holds the real
  layout as Visual Components recorded it. It is not calibrated; calibration against the real arms is M3.

## 11. Reused from v1

| v1 path | Use |
|---|---|
| `ai-ur5/runtime/crates/kinematics/**` | copied as `crates/ur-kinematics` |
| `ai-ur5/runtime/crates/kinematics/tests/fixtures/mujoco_ur5e_fk.json` | FK oracle (TCP offset 0.1558 m along flange z) |
| `ai-ur5/scripts/export_kinematics_fixtures.py` | template for the UR10e fixture |
| `ai-ur5/ur5lab/robots/ur5e/sim/constant.py` | Menagerie commit, ready pose, safe joint target ranges |
| `megatron/megatron/shared/contracts.ts` | validation rules → `StationDef::validate` |
| `megatron/megatron/src/simulation/{kinematics,collisions,engine}.ts` | kernels to port; oracle via fixtures |
| `megatron/megatron/src/recovery/{station.ts,recovered-scene.js,vc-expression.js}` | ported into `vision-vcmx` (expressions, geometry, station) |
| `megatron/megatron/tests/fixture.ts` | the oracle export's loading path |
| `megatron/megatron/public/assets/recovered/layout-manifest.json` | oracle for the `.vcmx` parser and layout model |
| `miercuri/twin/DIGITAL_TWIN.vcmx` | the station source; copied to `.local/vcmx/`, never committed |
| `proiect_miercuri/course/twin/DIGITAL_TWIN.vcmx` | second test archive (differs only in RTDE port indices) |
| `miercuri/electron-viewer/scripts/{vc-parser,import-vcmx}.mjs` | ported into `vision-vcmx` (archive, parser, layout model) |
| `miercuri/VISUAL_COMPONENTS_FILE_GUIDE.md` | format notes, and what the archive lacks |
| `megatron/utils/station.json` | reference poses for `xtask station check` (committed as an extract without `twin_rtde_servers`) |
| `megatron/megatron/scripts/check-station.ts` | ported as `xtask station check` |
| `megatron/python_urtde/common/safety.py` | workspace and reach defaults; refusal wording |
