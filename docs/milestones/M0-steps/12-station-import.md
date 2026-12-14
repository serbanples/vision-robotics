# M0 · Step 12: `xtask station import` → `config/station.toml`, and `xtask station check`

**Status:** approved 2026-12-07 with all three choices as proposed (equipment grouped by component, all 78 reference
components checked, outputs committed), to be built without waiting.
**Milestone plan:** [M0 §6, row 12](../M0-foundations.md#6-work-breakdown), [§5.6](../M0-foundations.md#56-station-import-and-assets)
(the import and the check), [§5.5](../M0-foundations.md#55-vision-station) (kinematics, collision model), and the
carry-overs in the [step index](README.md).

## Goal

Turn the station that steps 9 and 10 recovered into Vision's own definition, `config/station.toml` (a validated
`vision_types::StationDef`, SI units, Vision ids). Write the station's other outputs, and check the result against
megatron's independent reference poses. Done when:
- `cargo xtask station import` writes `config/station.toml`, `assets/station/station.glb` and the import report; the
  definition validates; and importing again gives an empty diff;
- `cargo xtask station check` passes the 13 components (5 robots, 3 tables, 5 conveyors) within 0.5 mm and 0.5°;
- every converted shape equals megatron's, after mapping ids and units.

## What the conversion does

**Arms** (decision 0003):

| `ArmDef` field | Comes from |
|---|---|
| `model` | `RobotModelID`: `Universal Robots\|UR5e` → `ur5e`, `Universal Robots\|UR10e` → `ur10e`. Any other value is refused, naming the robot. |
| (check) | `check_chain` against the model's `DhParams` must be within 0003's 1e-12 mm and 1e-15 rad, else the robot is refused. |
| `t_world_base` | The VC base, converted to metres (0003: the DH base is the VC base). |
| `home` | The saved joints, through `VcDhMapping::UR.joints_to_dh`. |
| `limits` | The model's hardware limits. VC's ±360° on every joint is wider, so it is not used. `validate()` then checks `home`. |
| `tool.t_flange_tcp` | megatron's TCP is the VC flange, which in the DH flange frame is `Rz(+90°)` (0003). Keeping it keeps megatron's TCP, so the jog differentials (step 13) compare like with like. |
| `tool.mass_kg`, `cog_m` | 0, with an omission saying so. Neither the archive nor megatron gives them, and numbers are never estimated. |
| `attachments` | megatron's tool boxes, moved from VC flange to DH flange coordinates: `flange · T`. |

**Link capsules: megatron's, for now.** `ArmDef` needs `link_capsules`, but M0 fills them from Menagerie only in step
14 (decision 0004).
- megatron's capsule for link `i` runs from the origin of its chain frame `i` to the origin of frame `i + 1`. Both
  points are fixed in DH frame `i` (0003), so each is a constant `CapsuleDef { frame: i, a, b }`.
- The radii are 82, 62, 62, 48, 48 and 42 mm.
- Importing them now gives step 13 identical shapes to compare. Step 14 decides whether Menagerie's replace them.

**Ids.** Vision's must match `[a-z0-9][a-z0-9_-]*` (at most 64 characters), so they come from names, which survive a
re-import, rather than from VC's node numbers:

| What | Id |
|---|---|
| Arm | `slug(name)`: `UR5e #4` → `ur5e-4`, `UR10e` → `ur10e` |
| Link capsule | `<arm>-link-<i>`, i = 0…5 (megatron's `<robot>:link:<i>`) |
| Attachment | `<arm>-<slug(tool name)>`: `ur5e-4-rg2-5` |
| Equipment or object component | `slug(name)` |
| Box | `<component>-<n>`, n counting that component's boxes in megatron's order |

`slug` lowercases, turns every run of other characters into `-`, and trims `-` at the ends. A clash, an empty slug or
an id over 64 characters is resolved deterministically (the VC node id is appended, and the result is cut to 64). The
mapping from megatron's ids is kept, and tested, so that the differential compares like with like.

**Choice 1: equipment grouped by component.** `StationDef.equipment` is a flat `Vec<BoxProxy>` today (step 5). That
loses the component: a table becomes a few unrelated boxes with no origin. So the station check can't compare tables
and conveyors with the reference, and step 15 can't name them.
- **I propose** changing it to `Vec<EquipmentDef { id, name, kind, pose, boxes }>`, the same shape as `ObjectDef`:
  boxes in the component's frame, and the component's pose in the world.
- **The change:** `vision-types` gets the new type, its validation (ids, unique across components and boxes), its
  schema and its tests. M0 §5.5's `StationDef` text is updated to match.
- **The alternative** keeps the flat list and checks tables and conveyors against the archive instead of the TOML.
  Then hand edits to them are never checked.

**Objects** group the 70 object boxes by component into 40 `ObjectDef`s: 35 cubes and 5 stackable boxes. Each has its
component's pose and its boxes in that frame; `kind` is the catalog file's stem (`Cube`, `Stackable Box`).

**Excluded pairs:** megatron's 6, with mapped ids. **Omissions:** megatron's 4, plus the tool mass, plus "link capsules
are megatron's until decision 0004".

**Where the code goes:**
- `vision-vcmx` gains `src/convert.rs`: `Import::to_station_def() -> Result<StationDef, VcmxError>`. It depends on
  `vision-types`, and is tested on the small layouts the tests build.
- `vision-vcmx`'s `Station` gains the components' frames (needed for objects and equipment), and `StationBox` gains
  its `component_id`.
- `xtask` does the file work: reading, writing, the diff and the check.

## `cargo xtask station import [--vcmx <path>]`

Defaults to `.local/vcmx/DIGITAL_TWIN.vcmx`.
- **Station definition:** `config/station.toml`, serialized by `toml`, after `validate()` passes. If the file exists and
  differs, it writes `config/station.imported.toml` and `docs/reports/station-import-diff.md` instead and changes
  nothing else: hand edits are never overwritten.
  - The diff lists what was added and removed, and what moved and by how much (mm and °), by id.
  - If the file exists and is equal, it says so and writes nothing.
- **Visuals:** `assets/station/station.glb` (`Import::glb()`).
- **Report:** `docs/reports/vcmx-import.md` (`Import::report()`).
- **Provenance:** `assets/station/PROVENANCE.md`: the archive's SHA-256, the importer's commit, and the asset-rights
  status (open question Q5: "not for public release until Q5 is settled").

The outputs are committed in this step, after a check that no address reaches them (the step 9 scan, plus policy
rule 10).

## `cargo xtask station check`

A port of megatron's `check-station.ts`, but comparing Vision's `config/station.toml`, not megatron's manifest:
- **Arms:** `t_world_base`'s position and yaw.
- **Equipment and objects:** each component's pose, matched by name.
- **Rule:** within 0.5 mm and 0.5°, with megatron's yaw wrap.
- **Output:** `docs/reports/station-check.md`; the exit code is 1 on any mismatch.

**The reference:** megatron's `utils/station.json` (`429418c`, SHA-256 `f8e087d5…`) holds the lab's RTDE server
addresses in its `twin_rtde_servers` section, so it **can't be copied as is**.
- `assets/tools/extract-station-reference.mjs` writes `assets/oracle/station-reference.json`, which holds every section
  except `twin_rtde_servers`.
- The extract gets a row in the oracle `PROVENANCE.md` (rule 9). Rule 10 keeps it free of addresses.

**Choice 2: compare all 78 reference components, not just 13.** The reference also lists 5 boxes, 35 cubes, 10 button
panels, 10 LEDs and 5 floor labels. megatron checked only the 13. I propose comparing all of them: with Choice 1 they
are all in the TOML. M0's gate stays "13/13". If any of the other 65 fails for a reason that isn't Vision's (say, the
reference used a parent-relative pose), I'll stop and bring it to you rather than loosen the check.

## Choice 3: what this step commits

`config/station.toml`, `assets/station/station.glb` (370 KB), `assets/station/PROVENANCE.md`,
`docs/reports/vcmx-import.md`, `docs/reports/station-check.md` and `assets/oracle/station-reference.json`. These are
derived from the lab's archive, and M0's layout always planned to commit them. If you'd rather keep `station.glb` out of
git until Q5 is settled, it can go in `.local/` and be rebuilt by `xtask station import`.

## Files

| File | Change |
|---|---|
| `crates/vision-types/src/station.rs`, `validate.rs`, tests | `EquipmentDef` (Choice 1); validation and schema follow. |
| `crates/vision-vcmx/src/convert.rs` (new), `station.rs`, `Cargo.toml` | The conversion; component frames; `component_id`; depends on `vision-types`. |
| `crates/vision-vcmx/tests/convert.rs`, `tests/real_import.rs` | Below. |
| `xtask/src/station.rs` (new), `cli.rs`, `Cargo.toml` | `station import` and `station check`; depends on `vision-vcmx` and `vision-types`. |
| `xtask/tests/station.rs` | Below. |
| `assets/tools/extract-station-reference.mjs`, `assets/oracle/station-reference.json`, `assets/oracle/PROVENANCE.md` | The reference without addresses. |
| Outputs | As in Choice 3. |
| Docs | M0 §5.5, §5.6 and §4; AGENTS.md's command table; the step index; this file's Results. |

## Tests

**`vision-vcmx/tests/convert.rs`:** small layouts, one per rule.
- **Ids:**
  - slugs (`UR5e #4` → `ur5e-4`);
  - a clash resolved by the node id;
  - an all-symbol name;
  - a 100-character name cut to 64;
  - every id passes `vision_types::is_valid_id`.
- **Units:** a 100 mm box becomes 0.1 m, and its centre is in metres.
- **Refusals:** an unknown `RobotModelID` is refused, naming the robot; a chain edited by 1 mm is refused (from
  `check_chain`).
- **Arm fields:** `home` is the saved joints in radians, the attachment is in DH flange coordinates (the quarter turn),
  and `t_flange_tcp` is `Rz(+90°)`.
- **Grouping:** objects grouped, with boxes in the object's frame; equipment grouped the same way.
- **Result:** `validate()` passes.

**`vision-vcmx/tests/real_import.rs`:** needs `.local/vcmx/`.
- **The converted station equals megatron's,** shape by shape, through the id mapping:
  - every equipment and object box's world pose and size within 1e-9 m;
  - every attachment's world pose at all 10,000 `fk-samples.json` joint vectors;
  - every capsule's endpoints against megatron's chain frame origins at the same vectors, within 1e-12 m (0003's
    tolerance, in metres);
  - the excluded pairs, equal after mapping.

  The largest differences are recorded.
- **Validation and TOML:** `validate()` passes. TOML written, read back and written again is byte-identical, and the
  value read back is equal.
- **Counts:** 5 arms, 40 objects, and the equipment components and boxes (154 boxes).

**`xtask/tests/station.rs`:**
- **Import into a temporary folder:**
  - with no TOML, it writes one;
  - with an equal one, nothing changes (the empty diff);
  - with a hand-edited one (an arm moved by 10 mm, a box removed), the TOML is untouched, and `station.imported.toml`
    plus a diff saying "moved 10.0 mm" and "removed `<id>`" are written.
- **Check:**
  - the committed TOML passes all components;
  - an arm moved by 0.6 mm fails, naming it;
  - a yaw of 179.8° against −180° passes (the wrap);
  - a component missing from the TOML fails, naming it;
  - exit codes 0 and 1.
- **Reference:** the extract holds no `twin_rtde_servers` section and no address.

**Hand checks, recorded in Results:** each of these, applied to the source, must turn a test red:
- attachments without the flange turn;
- capsules in DH frame `i + 1` instead of `i`;
- the import overwriting a TOML that differs;
- the check comparing without the yaw wrap.

## Done when

- [x] You have approved this plan and its three choices.
- [x] `config/station.toml` is written, validates, matches megatron shape by shape, and re-imports with an empty diff.
- [x] `cargo xtask station check` passes 13/13 (and the other components, per Choice 2) within 0.5 mm and 0.5°.
- [x] `cargo xtask check` is green, the Results section is filled in, and the step is one commit on `m0`.

## Not in this step

- Menagerie link proxies (step 14).
- The collision kernels (step 13).
- Telemetry and the viewer (steps 15–16).
- Tool mass and centre of gravity: they wait for a measured or datasheet source.

## Results

Built 2026-12-07, as planned apart from the differences below.

**What was built:**
- **`vision-types`:** `EquipmentId` and `EquipmentDef { id, name, kind, pose, boxes }` (Choice 1). Equipment is
  validated like objects through one `component()` helper; ids are unique across components and their boxes. The tests
  gained strategies for it and a failing case for each rule it touches (ids, names, uniqueness, finiteness, sizes).
- **`vision-vcmx`:**
  - `Station` gains `components` (every non-robot component: id, name, catalog file, world frame, kind), and
    `StationBox` gains `component_id`.
  - `kinematics::vc_frames` (megatron's chain frames), and the decision 0003 tolerances as constants.
  - `convert.rs`: `Station::to_station_def() -> Converted { def, ids }`, with `slug` and the id mapping from megatron's
    ids. The result is checked with `validate()`. A pose that scales, shears or mirrors (or isn't finite) is refused.
- **`xtask`:** `station import [--vcmx]` and `station check`, in `src/station.rs`.
- **The reference:** `assets/tools/extract-station-reference.mjs` writes `assets/oracle/station-reference.json`. It
  checks the source's SHA-256 and refuses an output with anything IPv4-shaped in it. Both files have rows in the oracle
  `PROVENANCE.md`.
- **Committed outputs:** `config/station.toml` (89,433 bytes, 5 arms, 50 equipment components with 154 boxes, 40 objects
  with 70 boxes, 6 excluded pairs, 6 omissions), `assets/station/station.glb` (370,064 bytes),
  `assets/station/PROVENANCE.md`, `docs/reports/vcmx-import.md`, `docs/reports/station-check.md`.

**Measured** (by committed tests; `real_import.rs` and `xtask/tests/station.rs` print them):

| What | Largest difference |
|---|---|
| 224 equipment and object boxes, world pose vs megatron | 4.6e-13 m, 6.4e-13 rad; sizes 0 |
| 5 arm bases vs the VC bases | 0 m |
| Attachments at all 10,000 `fk-samples.json` vectors | 1.4e-15 m, 6.9e-16 rad |
| Capsule endpoints vs megatron's chain frame origins, same vectors | 1.4e-15 m |
| `station check`, 78 components vs the reference | 0.497 mm (`Conveyor`), 0.478° |

- **Station check:** 78/78 pass; M0 gate 13/13. The reference rounds to whole units, so several components sit near the
  0.5 limit (`Conveyor` 0.49 mm, `HMI Button #8` 0.47 mm, `Cube #33` 0.46 mm). They are within megatron's rule, but
  they leave no room for a looser converter.
- **Re-import:** an import into an empty folder writes the committed files byte for byte. Importing again reports
  "equals the import" and writes no diff.
- **No address** from the archive is in any committed output: `real_import.rs` runs the step 9 scan over all six
  files. Policy rule 10 passes too.
- **Gate:** `cargo xtask check` is green with 390 tests, in 48.4 s warm (71 s after a rebuild).

**Hand checks.** Each mutation was applied to the source, the tests were run, and the source was restored:

| Mutation | Red test |
|---|---|
| Attachments without the flange turn | `convert::a_small_workcell_converts` |
| Capsules measured in DH frame `i + 1` | `convert::a_small_workcell_converts` |
| Capsules labelled frame `i + 1` | `convert::a_small_workcell_converts` |
| Import overwriting a TOML that differs | `station::a_hand_edited_definition_is_never_overwritten` (and 2 more) |
| The check without the yaw wrap | `station::yaw_wraps_as_megatrons_did` |

**Differs from the plan:**
- **The conversion is `Station::to_station_def()`, not `Import::to_station_def()`.** It needs only the station. It
  returns the id mapping too, which the differential tests use.
- **Box ids are `<component>-box-<n>`, not `<component>-<n>`.** In the planned form, `Table A`'s third box is
  `table-a-2`, which is also `Table A #2`'s id. On the real station that pushed `Table A #2`, `Table A #3`,
  `Conveyor #5` and `Conveyor Sensor #5` onto the node-id fallback (`table-a-2-n115`). With `-box-`, every component
  keeps its plain slug, and no id uses the fallback (`-n<node>`).
- **`assets/station/PROVENANCE.md` holds no importer commit.** A commit there would change the file on every re-import,
  so the import could never be byte-for-byte stable. It holds the archive's and the outputs' SHA-256s instead; the
  importer's version is the file's own commit.
- **Equipment includes the 5 floor labels** (`Text In 3d-PDF.vcmx`, one box each), so all 78 reference components can be
  checked: 50 equipment components, not the 45 that tables, conveyors, panels, LEDs and blocks alone would give.
- **The check compares each coordinate separately,** as megatron did, not the Euclidean distance.
- **Diff report:** besides added, removed and moved, it reports "changed (not its pose)" for any other field, and a
  file that differs only in formatting is kept as well.

**Notes for later steps:**
- **Link 4's capsule has zero length** (a sphere of 48 mm): chain frames 4 and 5 share an origin, because their offset
  is a bare `Rx(90)`. megatron's shape is the same, so step 13's differential compares like with like.
- **Small-layout tests can't use `Table A.vcmx` or `Conveyor.vcmx`.** Those are stand-ins sized by component properties
  (`Length`, `Depth`, …), so without them their boxes are NaN, as in megatron. The conversion refuses them ("not a rigid
  transform").
- **Metres carry float noise from the mm conversion** (`1.9000000000000001`). It is deterministic, so re-imports stay
  identical.
- **Building xtask now also builds `vision-vcmx`.**
