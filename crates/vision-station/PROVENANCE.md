# Provenance: `vision-station`

**Source:** `megatron` (`~/Work/megatron`), commit `429418c` (`429418cd249b86bc564532dad9dc0a63c31e3475`), file
`megatron/src/simulation/collisions.ts`, and the three.js 0.187.0 it installs (`megatron/node_modules/three/`, from
npm). In the table below, a source path starting with `megatron/` is in megatron's repository, and one starting with
`three/` is in that three.js package.
**Ported:** 2026-12-07, in [M0 step 13](../../docs/milestones/M0-steps/13-collision.md).

These are ports, not copies: TypeScript and JavaScript rewritten in Rust. They keep megatron's and three.js's
arithmetic, with megatron's millimetre thresholds converted to metres, because `tests/differential.rs` checks them
against megatron's answers on its own shapes: 20,000 random pairs and every tick of 93 jog sessions.

## Files

| Vision path | Source path | Source SHA-256 | Status |
|---|---|---|---|
| src/kernels.rs | megatron/src/simulation/collisions.ts | 205cb69df9efae8d0461eb64095f303be571d41e9b5c264e149333ee8151b525 | changed: `segmentDistanceSquared`, `segmentBoxDistanceSquared`, `shapesIntersect` and `bounds` ported to Rust, thresholds in metres; adds `clearance` |
| src/kernels.rs | three/examples/jsm/math/OBB.js | 6c0ec2e20fac26819dc3ece3b742ad115894c3a5ce3551ae9e371bd211e21696 | changed: `intersectsOBB` ported to Rust, with its epsilon |
| src/station.rs | megatron/src/simulation/collisions.ts | 205cb69df9efae8d0461eb64095f303be571d41e9b5c264e149333ee8151b525 | changed: `collisionShapes` over DH frames (decision 0003) and `detectCollisions`'s pair rules, precomputed; adds a sweep-and-prune broadphase |
