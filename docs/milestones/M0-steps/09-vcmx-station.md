# M0 · Step 9: `vision-vcmx` part 2: expressions, geometry, station, `station.glb`, import report

**Status:** built, waiting for your review. You approved the plan in advance on 2026-12-06 ("start step 9 plan and
implementation after. i check it later"), so it was built without waiting; review the plan and the Results together.
**Milestone plan:** [M0 §6, row 9](../M0-foundations.md#6-work-breakdown), [§5.6](../M0-foundations.md#56-station-import-and-assets)
items 4–7, and the importer tests in [§7](../M0-foundations.md#7-tests).

## Goal

From step 8's `Layout`, build the station exactly as megatron does: evaluate VC expressions, build the scene's
geometry, and extract the station (robots with their joint chains and tool boxes, equipment boxes, base exclusions).
Then split equipment from movable objects, write `station.glb` and the import report. Done when:
- the evaluator gives what megatron's gave for all 943 calls in `expressions.json`;
- the station equals `station.v1.json` within 1e-6 mm;
- the second archive gives an identical station.

## What "exactly as megatron" takes

megatron builds the station from a three.js scene graph, so the numbers depend on three.js 0.187's arithmetic. Tool
sizes such as `55.00000342479705` show it: vertex positions are stored as float32. Within 1e-6 mm needs the same
operations in the same order. So the port includes a small faithful copy of the parts of three.js that are used:
- `Matrix4`: multiply, invert, compose, decompose, rotations, scale. `Quaternion.setFromRotationMatrix` and
  `setFromEuler`. `Vector3.applyMatrix4`. `Box3`: from points, `applyMatrix4` over 8 corners, `union`.
- **Object transforms:** a feature group's `applyMatrix4` decomposes into position, quaternion and scale, and is
  recomposed at `updateMatrixWorld`. Node groups keep their matrix as given.
- **Geometry:** `BoxGeometry`, `CylinderGeometry` (24 segments) and `SphereGeometry` (20×12) generate the same
  vertices. `translate` and `rotateX` round each vertex to float32 after transforming, as a `Float32Array` does.
- **3DS meshes:** the chunks `TDSLoader` reads (points, faces, mesh matrix, master scale), with its geometry baking and
  its tolerance of truncated chunks.

These live in a private module, `three`, with a comment per function naming its three.js source. Transcendentals come
from Rust's `f64::sin`/`cos`, which may differ from V8's in the last bit. That is far inside 1e-6 mm; the test records
the largest difference found.

## Scope

The station here is in **megatron's shape** (mm, degrees, megatron ids such as `84`, `equipment:115:85`): the form
the oracle can check. Converting it to `vision_types::StationDef` needs the VC→DH mapping (decision 0003, step 10) and
the Menagerie link proxies (decision 0004, step 14). Vision's ids and SI units come with it in step 12's
`xtask station import`. That is also where an unknown robot model is refused, since the `RobotModelID`→`ArmModel`
mapping belongs with the conversion. The step index records the move.

## Files

| File | Contents |
|---|---|
| `src/expr.rs` | Port of `vc-expression.js`: tokenizer, precedence-climbing parser, evaluator over JavaScript values. |
| `src/three.rs` | The three.js math above. |
| `src/geometry.rs` | Box, cylinder and sphere generators; float32 vertex buffers; the 3DS reader. |
| `src/scene.rs` | Port of `buildRecoveredScene`: node groups, features, the catalog-component stand-ins (megatron's "proxies"), robot joints (`jointMatrix`, `setJoints`), diagnostics. |
| `src/station.rs` | Port of `createStation`, plus the equipment/objects split; `Station::to_json` in `station.v1.json`'s shape. |
| `src/glb.rs` | `station.glb`: glTF 2.0 binary, equipment meshes only. |
| `src/report.rs` | The import report (Markdown). |
| `PROVENANCE.md` | Rows for `vc-expression.js`, `recovered-scene.js`, `station.ts` (megatron `429418c`), three.js 0.187's files, and `TDSLoader.js`. |
| `tests/expr.rs`, `tests/three.rs`, `tests/geometry.rs`, `tests/station.rs`, `tests/glb.rs`, `tests/real_station.rs` | Below. |

## Design

**Expressions** (`expr::evaluate(&Value, &Vars) -> Result<JsValue, ExprError>`):
- **Values:** JavaScript values: undefined, null, boolean, number, string, `Matrix4`, `Vector3`, and pass-through data
  (a variable that isn't an expression comes back as it is).
- **Grammar:** megatron's.
  - `{mm}`/`{deg}` are stripped; tokens follow its regular expression.
  - Precedence: `||` < `&&` < `== !=` < `> < >= <=` < `+ -` < `* / %` < `.`; unary `+ - !`.
  - `?:` only at the top level of an expression; calls; `A::B` names.
  - Depth is limited to 20, and every function and operator not listed fails.
- **JavaScript semantics where the data reaches them:**
  - `+` joins strings;
  - `*` on matrices gives NaN, so `Tz(4.546000)*Tz(213-TCP_depth)` is "Non-finite expression result", as in the oracle;
  - `==` is `===`;
  - `&&`/`||` return an operand;
  - truthiness;
  - `Math.min`/`max` with NaN;
  - an empty or missing expression gives the identity matrix.
- **Errors:** megatron's messages (`Missing property J1`, `Unsupported function f`, `Circular or overdeep
  expression`, …), since the oracle records them.

**Scene and station:** megatron's control flow is followed step by step.
- **Node transforms:** the location, else the evaluated offset if it is a matrix, else identity.
- **Features:**
  - `Visible === 0` skips a feature;
  - a switch with choice 0 hides its children, and any choice other than 0 or 1 is reported;
  - extrude, revolve, wedge and clones are reported unsupported;
  - a geometry reference outside the archive is reported missing;
  - every error is caught and reported against the feature's line.
- **Stand-ins for the 7 catalog components without meshes:** the same boxes megatron draws.
- **Robot links:** set to their saved joints.
- **The station:** tool boxes are world bounding boxes in flange coordinates; equipment is one box per visible mesh
  that a node owns; a robot's base exclusion applies when its base origin is within 5 mm of a box.
- **Error sentences** use Vision's words, which the oracle doesn't record; the count (85) and the lines are checked.

**The equipment/objects split** (§5.6 item 6): boxes from nodes whose component file is in
`StationOptions::object_components` become **objects**; the default list is `Cube.vcmx` and `Stackable Box.vcmx`. Every
other box is **equipment**. `Station::to_json` writes them merged, in megatron's order, for the comparison.

**`station.glb`:** the equipment meshes only.
- **Units and placement:** each mesh's float32 vertices are in its local millimetres, its node's matrix is its world
  matrix in metres (the scene root's 0.001 scale), and its colour is megatron's palette colour.
- **Format:** one buffer; triangles with indices and flat normals; deterministic bytes. A small reader in the tests
  checks it.

**Import report:**
- the archive's SHA-256;
- counts: nodes, components, robots, equipment and object boxes, primitives, embedded meshes, stand-ins;
- the skipped features with lines and reasons;
- the missing catalog components with their instance and mesh counts.

No address can reach it: it is built only from the layout, which holds none. `report::differences(&Archive, &Archive)`
names the entries in which two archives differ. For the two real archives that is `layout.rsc` alone, whose layout
model is equal, so only connection settings differ.

## Tests

| File | Tests |
|---|---|
| `tests/expr.rs` | **All 943 `expressions.json` calls:** strings, pass-throughs and errors exactly; numbers and matrix entries within 1e-9 relative (the largest difference recorded). **Unit cases** with values from Node 22.18.0: precedence, `?:` nesting, unary minus on `.`, string joining, `==` as `===`, `&&`/`||` operands, `{mm}`, `A::B`, empty expression → identity. **One failing case per rule:** unsupported character, unknown function, missing property, trailing tokens, `)` expected, circular variable, depth 21, non-finite, `.` on numbers. |
| `tests/three.rs` | Each three.js function against values printed by three.js 0.187 in Node: multiply, invert, compose(decompose(m)) for a rotation, a mirror and a scale, `setFromRotationMatrix`'s four branches, `Box3.applyMatrix4`. |
| `tests/geometry.rs` | Box, cylinder and sphere vertex buffers and bounding boxes against three.js's (counts, every vertex, float32 bits). 3DS: a mesh the test writes (points, faces, matrix, master scale) reads to the right vertices; a truncated file gives what `TDSLoader` gives, never a panic; proptest: random bytes never panic. |
| `tests/station.rs` | Small layouts in test archives: a box feature becomes one equipment box of the right size and pose; `Visible 0` and switch 0 hide; an object component becomes an object; a tool under a robot becomes an attachment in flange coordinates; a base inside a box gives an exclusion; an unsupported feature, a missing mesh and a bad expression are each reported with their line. A PackAndGo-style archive whose geometry reference names an embedded 3DS entry uses it. |
| `tests/glb.rs` | The glb parses (header, JSON, binary chunk), every accessor's count and bounds are consistent, there is one mesh per equipment box and none for objects or robots, every node's mesh bounds map onto its box, and the bytes are the same on a second run. |
| `tests/real_station.rs` | Needs `.local/vcmx/`. **The station equals `station.v1.json`:** ids, names, order, joints, initial values exactly; every number within 1e-6 (the largest difference recorded). 85 skipped features. **The second archive gives an identical station** (exactly), and `differences` names only `layout.rsc`. **No addresses** in the station JSON, the glb or the report. |

**Hand checks, recorded in Results:** each of these, applied to the source, must turn a test red: skipping
decompose/compose for feature groups; float64 vertices instead of float32; a box's centre from the transformed
corners only. Plus the glb opened in a glTF validator, if one is available offline (otherwise noted).

## Done when

- [ ] You have reviewed this plan (approved in advance; review pending).
- [x] Expressions match `expressions.json`; the station matches `station.v1.json` within 1e-6 mm; the second archive gives
      an identical station.
- [x] `station.glb` and the import report are produced and tested; no addresses in any output.
- [x] `cargo xtask check` is green, the Results section is filled in, and the step is one commit on `m0`.

## Not in this step

- `vision_types::StationDef`, Vision ids, SI units, `RobotModelID`→`ArmModel` and unknown models (step 12).
- The VC→DH fit (step 10), Menagerie link proxies (step 14), writing files to `assets/station/` and `docs/reports/`
  (step 12's `xtask station import`).

## Results

Built 2026-12-06. All numbers below were measured on the dev Mac (Rust 1.99.0, debug test build).

### What was built

| File | Contents |
|---|---|
| `src/three.rs` | `Matrix4`, `Quaternion`, `Vector3`, `Box3`: the three.js 0.187 functions the station uses, one comment per function naming its source. |
| `src/expr.rs` | `evaluate(&Value, &Object) -> Result<JsValue, ExprError>`: megatron's tokenizer, parser and evaluator over JavaScript values. |
| `src/geometry.rs` | `Geometry` (float32 positions, optional `u32` index): `cuboid`, `cylinder`, `sphere`, `translate`, `rotate_x`, `apply_matrix4`, `bounding_box`; `read_tds` for embedded 3DS meshes. |
| `src/scene.rs` | `Scene::build`: node groups, features, stand-ins, robot joints at their saved values, world matrices, `Diagnostics` (`primitives`, `embedded_meshes`, `proxies`, `skipped` with lines). |
| `src/station.rs` | `Station::build(&Layout, &Archive, &StationOptions) -> Import`; `StationRobot`, `StationJoint`, `StationBox` (`BoxKind::Equipment` / `Object`), `excluded_pairs`, `omissions`; `Station::to_json` in `station.v1.json`'s shape. New error `VcmxError::Station`. |
| `src/glb.rs` | `Import::glb()`: glTF 2.0 binary of the equipment meshes. |
| `src/report.rs` | `Import::report(&Layout)` (Markdown) and `differences(&Archive, &Archive)`. |
| `tools/export_three_fixture.mjs` | Writes `tests/fixtures/three-0.187.json` (32,495 bytes) from megatron's installed three.js, which it only reads. It checks the version is 0.187.0. |
| `PROVENANCE.md` | 13 new rows: megatron `429418c`'s three files and 10 three.js 0.187.0 files, each with its SHA-256. |

Tests: 27 new, 346 in the workspace.

| File | Tests | What they found |
|---|---:|---|
| `tests/expr.rs` | 3 | All 943 calls give megatron's result: the 9 errors with megatron's message, the 10 strings and 35 pass-throughs exactly. **942 of 943 are bit-identical**; the other differs by 1.1e-16 (one unit in the last place, from a sine or cosine). Unit cases and one failing case per rule. |
| `tests/three.rs` | 4 | multiply, invert, decompose and compose (a rotation, a mirror and a non-uniform scale), all four `setFromRotationMatrix` branches, `setFromEuler`, `Box3.applyMatrix4`: **bit-identical** to three.js. |
| `tests/geometry.rs` | 6 | Box, cone and sphere vertices and indices, and a 3DS mesh with its matrix and master scale: **every coordinate equal** to three.js's (JSON writes −0 as 0, so 42 sphere coordinates that are −0 in Rust compare by value). Every truncation of the 3DS file, 2,000 random byte strings and 2,000 one-byte mutations: no panic. |
| `tests/station.rs` | 8 | Small layouts: a box feature, `Visible 0` and switches, object vs equipment (and the configurable list), a tool as a flange attachment, a base exclusion, an unsupported feature, an external geometry and a bad expression reported at their lines, an embedded 3DS mesh used (and missing), and a sheared transform losing its shear as three.js does. |
| `tests/glb.rs` | 2 | Read back by a small reader in the test: header, chunks, accessor counts and bounds, indices in range, one node per equipment box, each node's mesh centre within 1e-6 mm of its box, same bytes twice. On a small layout and on the real station. |
| `tests/real_station.rs` | 4 | Below. |

### The real archive

- **The station equals `station.v1.json` exactly:** the largest difference over every number is **0 mm**, though the
  plan allowed 1e-6 mm. Ids, names, order, joints and initial values match, as do the 85 skipped features.
- **The second archive** gives an identical station and identical `station.glb` bytes. `differences` names
  `layout.rsc` alone.
- **No addresses:** none of the address or host strings found in either archive appear in the station JSON, the glb
  or the report. The scan helper moved from `tests/real_archive.rs` to `tests/common/`, so both files use it.
- **Counts, from the import report:**

| What | Count |
|---|---:|
| Scene nodes / components | 271 / 100 |
| Robots, tool boxes, excluded pairs | 5, 5, 6 |
| Equipment boxes | 154 |
| Object boxes | 70: 35 cubes (one box each) and 5 stackable boxes (7 boxes each: the body and 6 `Link_*` parts) |
| Primitive meshes / embedded 3DS meshes / stand-ins | 164 / 5 / 28 |
| Skipped features | 85: 66 unsupported features, 10 switch choices megatron doesn't draw, 9 node offsets whose expression fails |
| `station.glb` | 370,064 bytes, 154 nodes |

The layout holds 131 unsupported features (35 extrude, 10 revolve, 59 wedge, 20 linear and 7 angular clones), of which
the scene reaches 66. M0 §5.6 said "119"; no count gives that, so it now gives these measured numbers.

### Hand checks

Each change below was applied to the source, the crate's tests were run, and the source was restored:

| Change | Result |
|---|---|
| Feature transforms kept as a fixed matrix (no decompose/compose) | red: `a_sheared_feature_transform_loses_its_shear_as_three_js_does`. The real station doesn't show it: none of its feature transforms shear, so the station still matched. That shear test was added for this. |
| Box corners rounded to float32 once, from exact values (no centred float32 step) | red: the real station, by 1.2e-5 mm (`equipment[218].size[0]`). |
| `Box3.applyMatrix4` over 2 corners instead of 8 | red: `box_apply_matrix4` and the real station (4.5e-3 mm). |
| A matrix times a matrix composing instead of giving NaN | red: 4 tests, among them the 943 calls and the real station (81 skipped features instead of 85). |
| The robot model written into the report without escaping its `\|` | red: `equipment_objects_and_report`. |

My first try at the float32 check was a mutation that computed the same values as `translate`, so it changed nothing.
The one above replaces it.

**glTF validator:** none is installed offline (`gltf_validator` isn't on this Mac), and fetching one is outside the
step. The test reader checks the structure; Khronos's validator remains to be run once, by hand.

### Differences from the plan

- **Bugs found while building:**
  - The robot model `Universal Robots|UR5e` broke the report's Markdown table. Cells are now escaped, and a test
    counts the robot rows' cells.
  - My first object count (40, one box per object) was wrong: stackable boxes are 7 boxes each.
- **`station.glb` has no normals**, where the plan said "flat normals". glTF defines a primitive without normals as
  flat-shaded, so writing them would only add bytes.
- **`three`, `expr`, `geometry` and `report` are public modules,** where the plan said `three` would be private.
  Tests reach a crate only through its public API (AGENTS.md), and these tests check them against three.js directly.
- **The expression tolerance is 1e-12 relative,** tighter than the plan's 1e-9.
- **Not covered:** the plan's unit case "unary minus on `.`" (`-Tx(1)`). Its JavaScript value wasn't printed from
  Node, so it isn't asserted. No `expressions.json` call uses it.
- **Gate time:** the warm `cargo xtask check` takes **36.1 s**, up from 29.5 s. The new 2,000-case 3DS properties and
  the real-archive builds account for most of it.

### For later steps

- **Step 12** converts `Station` into a `StationDef`. It must:
  - map the ids (`tool:<id>`, `equipment:<node>:<n>`, `<robot>:link:0` contain `:`);
  - convert mm to SI;
  - map `RobotModelID` (`Universal Robots|UR5e`, …) and refuse an unknown model;
  - **group object boxes by node into `ObjectDef`s**: 5 stackable boxes of 7 boxes each, and 35 single-box cubes.
- `StationBox` keeps `node_id` (to group by) and `component_file` (to tell objects' kinds apart) for that conversion.
