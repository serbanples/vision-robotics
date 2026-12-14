# Provenance: `vision-vcmx`

**Source:** `miercuri` (`~/Work/miercuri`), commit `9f6c808` (`9f6c808ce4e4f5cba43939f2f96848b6bbf2acec`), directory
`electron-viewer/scripts/`. `electron-viewer/` is not tracked at that commit, so each file is identified by its SHA-256
alone.
**Source (steps 9 and 10):** `megatron` (`~/Work/megatron`), commit `429418c`, directories `megatron/src/recovery/` and
`megatron/src/simulation/`, and the
three.js 0.187.0 it installs (`megatron/node_modules/three/`, from npm). In the table below, a source path starting
with `megatron/` is in megatron's repository, and one starting with `three/` is in that three.js package.
**Ported:** 2026-12-06, in [M0 step 8](../../docs/milestones/M0-steps/08-vcmx-reader.md) (miercuri) and
[M0 step 9](../../docs/milestones/M0-steps/09-vcmx-station.md) (megatron, three.js).

These are ports, not copies: JavaScript rewritten in Rust. They keep the scripts' semantics exactly, because megatron's
`layout-manifest.json` (`assets/oracle/`) was made with them and `tests/real_archive.rs` checks the layout against it
field by field. Step 9's ports keep megatron's and three.js's arithmetic, operation by operation, because
`tests/real_station.rs` checks the station against `station.v1.json` within 1e-6 mm and `tests/expr.rs` checks the
evaluator against all 943 calls in `expressions.json`.

## Files

| Vision path | Source path | Source SHA-256 | Status |
|---|---|---|---|
| src/rsc.rs | electron-viewer/scripts/vc-parser.mjs | edb393ac02118b99040f36489bf3afd421ebfd7452fbc475a67ac8914f4551d7 | changed: `parseVC`, `walk`, `child`, `children` and `value` ported to Rust; iterative with a nesting limit of 256; adds `print` |
| src/layout.rs | electron-viewer/scripts/import-vcmx.mjs | 7dd41fc8276a148dc07af8932c242cdc292fd73a65d6c0b4a90f0ecddf5ce469 | changed: the manifest's construction ported to Rust (`data`, `fields`, `properties`, `feature`, `convert`, robots, missing geometry, stats); reads the archive in memory; adds checks for the header, duplicate node ids and 6 joints per robot; writes nothing |
| src/js.rs | electron-viewer/scripts/vc-parser.mjs | edb393ac02118b99040f36489bf3afd421ebfd7452fbc475a67ac8914f4551d7 | changed: `scalar`'s `Number()` and `import-vcmx.mjs`'s `decodeURIComponent`, as Rust functions that follow ECMAScript |
| src/expr.rs | megatron/src/recovery/vc-expression.js | 0d294a99d033093e6e08d4bc654743551d2b67e5020fa283acdf78b6704d4c41 | changed: tokenizer, parser and evaluator ported to Rust over JavaScript values; the parser's nesting is limited to 200 |
| src/scene.rs | megatron/src/recovery/recovered-scene.js | 3ee42a11e4ba613c040c717c3c570e0ff53992909820ffcaeb8eccbf1239420e | changed: `buildRecoveredScene`, its stand-ins, `jointMatrix` and `setJoints` ported to Rust over an arena of objects; materials reduced to megatron's palette colour |
| src/station.rs | megatron/src/recovery/station.ts | bd04fd5d3c812ab96da6fee158e90d8bb42000c37c3a771cfdd63089cbe67f94 | changed: `parseManifest`'s checks and `createStation` ported to Rust; adds the equipment/objects split |
| src/three.rs | three/src/math/Matrix4.js | f37121b58e71b0b9fb05a69a2a8e5d76e7d1751fd24320d650bdf1a0c6f9ae83 | changed: multiply, premultiply, invert, compose, decompose, rotations, scale and translation, in Rust |
| src/three.rs | three/src/math/Quaternion.js | 6c18e09a14f2d2fa7813e23bb257b3a9df542c5f7ad605f79ab8a99fa3bd8497 | changed: `setFromRotationMatrix` and `setFromEuler` (XYZ), in Rust |
| src/three.rs | three/src/math/Vector3.js | ecb0f310d3ce795b802937552356fa421c2b8d0b01386d7a7f25b5f2da1bd2ce | changed: `applyMatrix4`, `length`, `setFromMatrixPosition` and `setFromMatrixScale`, in Rust |
| src/three.rs | three/src/math/Box3.js | 433fd2e46599a670b25205f1da89c247f8d75b1eac1fde78b8653dede1dd8a19 | changed: `expandByPoint`, `setFromPoints`, `union`, `applyMatrix4`, `getCenter` and `getSize`, in Rust |
| src/scene.rs | three/src/core/Object3D.js | 5cd0ab0914f006ad4c5a88eeefbe114e964409be46ee005938875b11408613f0 | changed: `applyMatrix4`, `updateMatrixWorld` and `traverse`, in Rust |
| src/geometry.rs | three/src/geometries/BoxGeometry.js | 9b3799b446b031e55ac60795859f3f941cb8bd32579ea43d29f32d98cd661d7c | changed: the generator in Rust, without normals, UVs or groups |
| src/geometry.rs | three/src/geometries/CylinderGeometry.js | ec4aaa60e490afaf76c6ee6e2c11a373f647381eb737d1d6f095f4cbb0c063ff | changed: the generator in Rust, without normals, UVs or groups |
| src/geometry.rs | three/src/geometries/SphereGeometry.js | 3a824a3cb7bbc16516b8ed5a40a6815857e5d6a3c9406d445e34175179bf9081 | changed: the generator in Rust, without normals or UVs |
| src/geometry.rs | three/src/core/BufferGeometry.js | cceef6122cb36ceec880d460730134327b59c3baa0e73a062531ffcead8e8ec1 | changed: `applyMatrix4`, `translate`, `rotateX` and `computeBoundingBox` over float32 positions, in Rust |
| src/geometry.rs | three/examples/jsm/loaders/TDSLoader.js | f895205fe4acc5f18d6d101a43b49894d41bb76eb47760050a2a513252914fcb | changed: the chunks megatron's meshes use (points, faces, mesh matrix, master scale), in Rust; materials are not read; a chunk of size 0 ends its parent instead of looping |
| src/kinematics.rs | megatron/src/simulation/kinematics.ts | a2c8b83c1c207e8f2e17fde39bb861b8457d86ff72b0075ce942162ba6f93089 | changed: `forwardKinematics`'s flange as `vc_fk`, in Rust over the three.js `Matrix4` port; adds the DH mapping and `check_chain` (decision 0003) |

## Changes

- **Kept on purpose:** a record's line is where it ends; `Number()`'s grammar (hex, `1.`, whitespace-only is 0);
  JavaScript's `\s` as white space (U+FEFF yes, U+0085 no); a repeated key's last value wins, in its first key's place;
  array-index keys first; `undefined` left out of objects; `convert`'s `null` defaults; the last `NodeClass` with an id
  wins; a `__proto__` variable never becoming a key.
- **Different:** `import-vcmx.mjs` ran `unzip` and wrote files; the port reads the zip itself, in memory, within size
  limits, refusing names that escape their folder, and writes nothing. It finds the layout through `model.xml`'s
  `<ModelUrl>` rather than by the name `layout.rsc`. It doesn't compute `source` or `inventory[].extractedCopyMatches`,
  which came from miercuri's folder rather than the archive. The recovery report and the mesh and texture extraction
  are not ported (step 9 decides what it needs).
- **Step 9, kept on purpose:** float32 vertex buffers re-rounded after each geometry transform; a feature group's
  transform decomposed and recomposed (so a shear is lost, as in three.js); `Box3.applyMatrix4` over 8 corners; a
  matrix times a matrix giving NaN (`Tz(..)*Tz(..)` fails as "Non-finite expression result"); megatron's error messages.
- **Step 9, different:** the scene holds only what the station needs (no materials, textures, lights or normals). A
  3DS file's materials aren't read; a size-0 chunk ends its parent, where `TDSLoader` would loop. Every error in a
  feature is reported against its line, as megatron reports it, with Vision's own sentences where megatron's came from
  a JavaScript `TypeError`.
- **Errors instead of crashes:** where the scripts would throw a `TypeError` (no `PackAndGo` field, no `materials.dat`
  or `Materials` record) or a `URIError`, the port returns a [`VcmxError`](src/error.rs) naming the entry and line.
