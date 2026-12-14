# M0 · Step 13: `vision-station`: collision kernels, pair rules, broadphase; differential on identical shapes

**Status:** approved 2026-12-07 ("plan and build"), built without waiting.
**Milestone plan:** [M0 §6, row 13](../M0-foundations.md#6-work-breakdown), [§5.5](../M0-foundations.md#55-vision-station)
(collision model, kernels, pair filtering, API), [§7](../M0-foundations.md#7-tests) (collision on identical shapes,
kernel properties), and the carry-overs in the [step index](README.md).

## Goal

A new crate, `vision-station`, loads `config/station.toml` into a `Station`, builds its collision shapes for any joint
values, and finds the colliding pairs with megatron's rules and kernels. Done when Vision and megatron agree 100% on
megatron's own shapes:
- the 20,000 random pairs of `pairs.json` (the boolean intersect);
- the shapes themselves: `static.json`, and the moving arm's shapes in `shapes/*.json` at every recorded tick;
- the pair sets at every tick of all 93 jog sessions (`jog/*.json`).

A pair within 1e-6 mm of touching is a numerical tie and is excluded, but only if it disagrees, and each one is counted
and listed (none is expected).

## What megatron does (`collisions.ts`, 117 lines, read at `429418c`)

**Shapes** (`collisionShapes`):
- every equipment box, which includes the objects;
- per robot, 6 link capsules from chain frame `i`'s origin to frame `i + 1`'s, and its attachments (tool boxes) on the
  flange.

**Kernels:**
- capsule–capsule: `segmentDistanceSquared` (Ericson's clamped closest points) ≤ (r₁ + r₂)²;
- capsule–box: the segment moved into the box's frame, then `segmentBoxDistanceSquared`, which is exact and piecewise:
  the segment is cut where it crosses a face plane, and each piece is minimized in closed form;
- box–box: three.js `OBB.intersectsOBB`, Ericson's 15-axis separating axis test, with `Number.EPSILON` added to `|R|`.

**Pair rules** (`detectCollisions`), in this order:
1. skip if neither shape belongs to a robot;
2. within one robot:
   - skip links with |i − j| ≤ 1;
   - skip two attachments;
   - skip an attachment against links 4–5;
3. skip `excludedPairs`;
4. skip if the world AABBs don't touch (`Box3.intersectsBox`, inclusive);
5. otherwise, test with the kernel.

Two of these are missing from M0 §5.5: "skip two attachments of one arm" and the AABB prefilter. §5.5 gets them.

## Design

**Crate** `crates/vision-station`. Dependencies: `ur-kinematics`, `vision-types`, `thiserror`, `toml`. Dev
dependencies: `proptest`, `serde_json`, `vision-vcmx` (for the id mapping, and three.js's `compose` for `pairs.json`).

**Loading:**
- `Station::load(path)` reads the TOML, parses a `StationDef`, validates it, and builds the station:
  `StationError { Io, Toml, Invalid(Vec<Problem>) }`.
- `Station::new(&StationDef)` takes a definition already in memory.
- Each arm becomes `ArmKinematics { id, kin: Kinematics (model DH, tool = t_flange_tcp), t_world_base: DAffine3,
  limits: JointLimits }`.

**Shapes**, in metres:
- `Capsule { a: DVec3, b: DVec3, radius }` and `Obb { centre: DVec3, axes: DMat3, half: DVec3 }`;
- `Shape::Capsule | Shape::Box`;
- `ShapeInfo { id: ShapeId, name, owner: Owner }`, with `Owner::Static` or `Owner::Arm { arm, link: Option<u8> }`.
  `link` is the capsule's `frame`: for megatron's capsules, frame `i` is link `i`.
- **Order:** equipment boxes, then object boxes (both static, placed in the world once), then for each arm its
  capsules and its attachments.

**`ShapeSet`** holds the world shapes, their AABBs and the broadphase's buffers.
- `Station::shape_set()` allocates it once.
- `Station::update(&self, &mut ShapeSet, joints: &[Joints])` rewrites only the arms' shapes, without allocating, from
  `Kinematics::frames` (capsules) and `fk_flange` (attachments).
- `joints` is in arm order. A wrong length is an error, not a panic.

**Pair rules** become a precomputed bit matrix of allowed pairs (n² bits: 259 shapes take 8.4 KB). Rules 1–3 and
`excluded_pairs` are applied once, in `Station::new`.

**Broadphase:** sweep and prune on x, over AABBs built as megatron's: a capsule's endpoints grown by its radius, a box's
8 corners. The sort is an insertion sort, kept between calls, so a small motion costs little. Candidates must also
overlap on y and z (inclusive, as `intersectsBox`), be allowed, and pass the kernel.

**API:**
- `detect(&self, &mut ShapeSet) -> Vec<CollisionPair>`, and `detect_into(.., &mut Vec)`, which doesn't allocate once
  the vector is big enough. `CollisionPair { a, b }` holds shape indices, `a < b`, sorted; `Station::shape(i)` gives
  the `ShapeInfo`.
- `detect_exhaustive` is megatron's O(n²) loop, kept public as the broadphase's oracle for tests and benchmarks.
- `clearance(&self, &ShapeSet, a, b) -> f64`, and the free function `kernels::clearance(&Shape, &Shape)`: the distance
  between the two shapes, 0 when they touch or overlap, never negative. It is new in Vision (§5.5); later the shield
  uses it as a margin.
  - capsule–capsule: `√d² − r₁ − r₂`;
  - capsule–box: `√segment_box_d² − r`;
  - box–box: the minimum over the 24 edges (12 of each box) of the exact segment–box distance to the other box.
    This is exact. For two disjoint boxes, some closest pair has a point on an edge of one of them. For two that
    overlap, either one holds a vertex of the other, or an edge of one crosses a face of the other, so the minimum is 0.

**Kernel thresholds** are megatron's, converted to metres:
- the degenerate-segment test, 1e-12 mm², becomes 1e-18 m²;
- the "segment parallel to a face" test, 1e-12 mm, becomes 1e-15 m.

The OBB epsilon is dimensionless and kept as is.

**Ported code** gets a `PROVENANCE.md`: `src/kernels.rs` from `megatron/src/simulation/collisions.ts` (`205cb69d…`)
and `three/examples/jsm/math/OBB.js` (`6c0ec2e2…`); `src/station.rs`'s pair rules from `collisions.ts`.

## Tests

**`tests/kernels.rs`:** hand cases and properties (proptest).
- **Hand cases:**
  - capsules parallel, crossing, touching end to end, or degenerate (a point, as link 4 is);
  - a segment through a box, along a face, or outside a corner;
  - boxes axis-aligned 0.1 m apart, rotated 45° and touching an edge, and one nested in the other.
- **Properties:**
  - symmetry: `clearance(a, b) = clearance(b, a)` within 1e-12 m, and `intersects` is symmetric away from ties;
  - translation and rotation invariance within 1e-9 m;
  - `intersects ⇒ clearance ≤ 1e-9 m` and `¬intersects ⇒ clearance > 0`;
  - `clearance ≥ 0`;
  - segment–box against dense sampling: sampled ≥ exact, and within the grid's spacing;
  - box–box bracketed by two independent bounds: the largest separating-axis gap ≤ clearance ≤ the sampled
    point-to-box minimum.

**`tests/station.rs`:** small stations built in code.
- **Rules:** each pair rule has a case that would collide without it (adjacent links, two attachments, an attachment
  against link 4, an excluded pair, two static boxes), and one that collides with it.
- **Arguments:** a wrong `joints` length is refused; `load` reports a TOML error, and a validation problem with its
  path.
- **Broadphase vs exhaustive:** a proptest over random joints for all 5 arms of the committed station gives the same
  pairs.

**`tests/differential.rs`:** megatron's oracle against the committed `config/station.toml`. It needs `.local/vcmx/`
for the id mapping (`Converted::ids`), and fails with the fetch command if it is missing.
- **`pairs.json`:** all 20,000 pairs, converted to metres and built as megatron's exporter built them (three.js
  `compose` with the normalized integer quaternion). 100% agreement on the boolean, with the tie rule below.
- **`static.json`:** every shape equals Vision's at home: capsule endpoints within 1e-12 m, box centres and axes within
  1e-9 m, half sizes within 1e-12 m.
- **`shapes/*.json`:** the moving arm's 7 shapes at every recorded tick, at that tick's joints (from `jog/`), with the
  same tolerances.
- **`jog/*.json`:** all 93 sessions, at every tick. The other arms are at home. Vision's pair set, mapped to megatron's
  ids, must equal megatron's.
- **Ties:** a disagreeing pair is a tie only if growing both shapes by 1e-9 m (1e-6 mm) makes it intersect and
  shrinking them by 1e-9 m makes it not. The test prints the number of ties, and the largest differences.

**Hand checks, recorded in Results:** each of these, applied to the source, must turn a test red:
- drop the OBB epsilon;
- drop the "two attachments" rule;
- make the AABB overlap strict;
- remove the attachment rule's `≥ 4`;
- break the broadphase's insertion sort (stop after one pass).

## Files

| File | Change |
|---|---|
| `crates/vision-station/` (new): `Cargo.toml`, `src/lib.rs`, `error.rs`, `shape.rs`, `kernels.rs`, `station.rs`, `broadphase.rs`, `PROVENANCE.md` | The crate. |
| `crates/vision-station/tests/kernels.rs`, `station.rs`, `differential.rs`, `common/mod.rs` | Above. |
| `docs/milestones/M0-foundations.md` §5.5 | The two missing rules; clearance's definition; the API as built. |
| `docs/milestones/M0-steps/README.md` | Index, handover. |

## Done when

- [x] 100% agreement on `pairs.json`, the shapes and every jog tick, with any ties counted and listed.
- [x] The kernel properties and the rule cases pass; the broadphase equals the exhaustive loop.
- [x] The hand checks turn tests red; `cargo xtask check` is green; Results filled in; one commit on `m0`.

## Not in this step

- Menagerie link proxies (step 14, decision 0004): the capsules stay megatron's.
- Benchmarks of `shapes` and `detect` (step 18).
- Using clearance in the shield (M1).

## Results

Built 2026-12-07, as planned, plus one test the hand checks showed was missing.

**What was built:** the crate `vision-station`:
- `kernels.rs`: `segment_segment_dist2`, `segment_box_dist2`, `obb_intersects`, `intersects` and `clearance`;
  `Capsule`, `Obb`, `Shape` (with `aabb` and `grown`) and `Aabb`.
- `station.rs`: `Station` (`load`, `new`, `shape_set`, `update`, `detect`, `detect_into`, `detect_exhaustive`,
  `clearance`, `allowed`), plus `ShapeSet`, `ShapeInfo`, `Owner`, `CollisionPair` and `ArmKinematics`.
- `error.rs`: `StationError`.
- `PROVENANCE.md`: three rows.
- 25 tests: 4 differential, 9 kernel, 12 station. The properties run 2,000 cases; the broadphase proptest runs 256.

**Measured** (`tests/differential.rs` prints them):

| Comparison | Result |
|---|---|
| `pairs.json`, boolean intersect | 20,000 of 20,000 agree (4,320 intersecting); 0 ties |
| `static.json`, all 259 shapes at home | capsule ends 4.5e-16 m, box centres 4.6e-13 m, axes 5.0e-13, sizes 0 |
| `shapes/`, the moving arm at 1,025 recorded ticks (7,175 shapes) | capsule ends 1.3e-15 m, boxes 9.3e-16 m, axes 8.9e-16, sizes 0 |
| `jog/`, pair sets at every tick | 93 sessions, 9,417 ticks, 141,255 pairs: all equal; 0 ties |

- **Pairs at home:** megatron's 15. The tie rule was never needed.
- **Box precision:** the box differences at home (4.6e-13 m) are step 12's TOML precision: equipment poses are
  composed from component and box poses. The arm's own shapes agree to 1e-15 m.
- **Gate:** `cargo xtask check` is green with 415 tests, in 56.9 s warm (84.9 s after touching every source).

**Hand checks.** Each mutation was applied to the source, the crate's tests were run, and the source was restored:

| Mutation | Red test |
|---|---|
| Drop the OBB epsilon | `kernels::boxes` |
| Drop the "two attachments" rule | `station::two_attachments_of_one_arm_are_skipped` |
| Strict AABB overlap | `kernels::bounding_boxes_count_touching`, `station::shapes_that_touch_exactly_collide` |
| Attachments skip every link of their arm (no `≥ 4`) | `station::attachments_skip_links_4_and_5_only` |
| The insertion sort stops after one pass | the broadphase proptest, the jog differential, `the_pairs_at_home_are_megatrons_15` |
| The sweep drops shapes that touch in x (`>` for `>=`) | `station::shapes_that_touch_exactly_collide` |

- **Three mutations first survived:** the OBB epsilon, strict AABB overlap, and the sweep's `>`. None of megatron's
  data has a near-parallel box edge with rounding, or two shapes touching exactly in x. Two tests were added:
  - a box inside another whose axis carries 1e-17 of rounding, which needs the epsilon;
  - a station where a link capsule touches a box exactly, all its numbers exact in binary.

  The touching check also covers both argument orders on each axis.
- **My mutation script had a bug.** It restored files from a copy that kept an older modification time, so cargo
  reused the last mutated build and a correct test seemed to fail. The script now touches what it restores, and every
  result above comes from a clean rebuild. Step 12's results hold: each of its mutations wrote a new file, and its gate
  ran after a rebuild. This step's gate also rebuilt every source.

**Differs from the plan:**
- **`clearance` returns `Option<f64>`** (`None` for an index out of range), so a bad index is never a panic.
- **`ArmKinematics` also holds `home`,** and the station gives `home()` for all arms: the jog differential and
  `shape_set` start from it.
- **Capsule names are `"<arm> / link <frame>"`.** megatron's counted from 1 (`link 1`); the id is what is compared.
- **M0 §5.5's API** now says `detect` takes `&mut ShapeSet`, because the broadphase keeps its sort order in the set
  between calls.

**Notes for later steps:**
- **Step 14** compares Menagerie's link proxies with these capsules. A capsule's link number for the pair rules is its
  DH frame: if Menagerie puts two capsules in one frame, the adjacency rule treats them as the same link, so the plan
  for 0004 has to choose the numbering deliberately.
- **Step 18** benchmarks `update` and `detect`. Both are allocation-free after `shape_set` and the first `detect_into`.
- **Ties** are defined in `differential.rs` (grow both shapes by 1e-9 m and they intersect; shrink them and they
  don't), ready if a later model produces one.
