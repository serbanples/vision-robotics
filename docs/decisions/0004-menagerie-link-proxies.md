# 0004: The arms' link proxies are Menagerie's collision geoms

**Status:** accepted 2026-12-08
**Related:** [M0 §5.5](../milestones/M0-foundations.md#55-vision-station),
[M0 step 14](../milestones/M0-steps/14-link-proxies.md), [0003](0003-vc-to-dh-mapping.md) (the DH frames they are
placed on), [`docs/reports/link-proxies.md`](../reports/link-proxies.md)

## Context

Collision checking needs a proxy for each arm link. Two sources exist.
- **megatron's capsules:** one per link, joining chain frame `i`'s origin to frame `i + 1`'s, with radii of 82, 62, 62,
  48, 48 and 42 mm. Step 13 matches them exactly, and they remain its test oracle.
- **Menagerie's collision geoms** (at the pinned commit, read by `vision-mjcf`): 9 per arm, in 6 bodies.
  - The shoulder has 1, the upper arm 2, the forearm 2, wrist 1 has 1, wrist 2 has 2.
  - Wrist 3 has a cylinder (`eef_collision`), 40 mm in radius on the UR5e and 46 mm on the UR10e, 40 mm long.
  - The `base` body has none.

Measured in step 14 (`vision-station/tests/proxies.rs`, `xtask station compare`):
- **Each Menagerie body `k` is rigid in DH frame `k`** of Menagerie's own DH (`UR5E_MENAGERIE`, `UR10E_MENAGERIE`). So
  each geom is a constant segment in that frame: placed through those frames, the proxies sit where MuJoCo puts the
  geoms within 1.2e-15 m over 200 poses.
- **The station's arms use nominal DH** (0003). Menagerie rounds the arm's dimensions (0.163 for 0.1625), so on the
  nominal frames the same proxies are up to 1.48 mm from where Menagerie's own model puts them.
- **At the saved poses** (every arm at home), megatron's capsules find 11 collisions, by what collides, that the
  Menagerie proxies don't:
  - 5 are arms colliding with themselves, from capsules that overlap by construction (links 0–2 and 3–5). Menagerie's
    closest compared pair is 36.4 mm apart on a UR5e and 46.2 mm on the UR10e.
  - 6 are an arm against a box beside its mount. megatron's link 0 is 82 mm in radius from the mounting point, so it
    reaches 82 mm below the mount, into boxes whose tops are 28 to 78 mm below it. Menagerie's nearest proxy is 30 to
    80 mm from each.

  The Menagerie proxies find nothing that megatron doesn't.
- **Over 1,000 random poses,** both find 10,862 collisions. megatron alone finds 9,829 (3,810 of them an arm with
  itself), and the Menagerie proxies alone find 1,688. The report has the table.
- **Pair rules:** with each proxy's link number as its DH frame, megatron's rules need no new exception. Over 2,000
  random poses of a UR5e and of the UR10e, no self pair the rules compare intersects at every pose.

## Options

- **A. Menagerie's collision geoms.** They follow the real arm, and Menagerie's authors drew them for collision. They
  find none of megatron's false collisions at the saved poses. Against them: up to 1.48 mm off Menagerie's own
  model on nominal DH, and no base geom.
- **B. megatron's capsules.** They are identical to v1, but they report 11 collisions at the saved poses that are
  artefacts. A shield would have to ignore them, and an ignored collision hides real ones.
- **C. Both:** megatron's for comparison with v1, Menagerie's for safety. That is what the tests do. A station holds
  one set.

## Decision

**A**, with megatron's capsules kept only as step 13's oracle in the tests.
- **Built by `cargo xtask station import`** into `config/station.toml`, as data (`CapsuleDef { frame: k, a, b,
  radius }`), with ids `<arm>-shoulder`, `<arm>-upper-arm-0` … `<arm>-wrist-3`.
- **The wrist 3 cylinder** becomes the capsule on its axis with its radius. That capsule contains it, and reaches one
  radius past each end: into the gripper on one side and into wrist 2 on the other. Both belong to the same arm, and
  the rules never compare them with it.
- **No base proxy:** Vision adds no geometry Menagerie doesn't have. The shoulder capsule reaches down to 2.5 mm above
  the mounting plane on a UR5e, and to 32.7 mm above it on the UR10e.
- **Base-mount exclusions** are megatron's rule, ported exactly: a box that holds the base point within 5 mm is
  excluded against the arm's first proxy (the shoulder). That gives the same 6 exclusions as megatron's.
- **A model whose bodies aren't rigid in the DH frames** (within 1e-12 at 8 fixed poses) is refused, naming the body.

## Consequences

- **The station's collisions differ from v1's.** `cargo xtask station compare` measures by how much, explains every
  difference at the saved poses, and fails on one it can't explain.
- **Step 13's 100% agreement** is a statement about the kernels and rules on megatron's shapes, which the tests still
  build from the archive. It is not a statement about the committed station.
- **The base is not covered** outside the shoulder capsule's 60 mm (UR5e) or 78 mm (UR10e) radius, nor below it: the
  UR10e's lowest 32.7 mm has no proxy at all. The base never
  moves, so this matters only for another arm, or a moved object, near a mount. A base proxy would reopen this
  decision.
- **Reopen if:**
  - Menagerie's pinned commit changes its collision geoms;
  - a model's bodies stop being rigid in the DH frames (the import then refuses);
  - the shield needs a margin finer than the 1.48 mm shift.
