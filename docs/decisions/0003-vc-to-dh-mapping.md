# 0003: The VC joint chain maps exactly onto UR DH

**Status:** accepted 2026-12-08
**Related:** [M0 plan](../milestones/M0-foundations.md) (§5.5 kinematics source of truth, §7 FK differential, §9 risk
0003), [M0 step 10](../milestones/M0-steps/10-vc-dh-mapping.md), `crates/vision-vcmx/src/kinematics.rs`

## Context

- **megatron's chain.** megatron moves each arm along the Visual Components (VC) joint chain recovered from the
  archive. For each joint, the chain applies a fixed 4×4 `offset`, then a rotation through `sign·q` about the joint's
  axis (`Z Y Y Y X Z`), in degrees and millimetres (`forwardKinematics` in megatron's `src/simulation/kinematics.ts`).
  The station has 4 UR5e and 1 UR10e (`assets/oracle/station.v1.json`).
- **Vision's kinematics.** Vision moves arms with `ur-kinematics`: UR's DH parameters, in metres and radians. Real UR
  controllers speak DH, and the same crate runs in the 500 Hz loop.
- **The chains are UR-nominal.** Their offsets hold UR's published lengths:
  - UR5e: d1 162.5, a2 425, a3 392.2, d4 133.3, d5 99.7, d6 99.6 mm;
  - UR10e: 180.7, 612.7, 571.55, 174.15, 119.85, 116.55 mm.

  These are exactly `DhParams::UR5E` and `DhParams::UR10E`. The VC `sign` is +1 on joints 1 and 6 and −1 on joints
  2–5, and every joint's VC limits are ±360°.
- **The oracle.** `assets/oracle/fk-samples.json` holds 2,000 samples per arm: joints uniform within ±360°, in integer
  millidegrees, with megatron's flange pose at each.
- **How the mapping was found.** While planning step 10, a throwaway script searched per-joint signs (±1) and
  quarter-turn zero offsets for joints 2–5, using pose invariants that don't depend on a base or flange transform.
  For the candidate those invariants accepted, it then solved for the base and flange transforms. Only the numbers
  below, which step 10's tests measure, are evidence.
- **Measured** (`crates/vision-vcmx/tests/dh_mapping.rs`, 2026-12-06, macOS, Rust 1.99.0), with the mapping below.
  "Rotation" is the angle of `R_megatronᵀ·R_vision`.

  | Arm | DH | Samples | Largest position difference | Largest rotation difference |
  |---|---|---:|---:|---:|
  | 84, UR5e #4 | `UR5E` | 2,000 | 9.2e-13 mm | 3.5e-16 rad |
  | 122, UR5e #3 | `UR5E` | 2,000 | 5.4e-13 mm | 3.2e-16 rad |
  | 183, UR5e #2 | `UR5E` | 2,000 | 7.0e-13 mm | 3.1e-16 rad |
  | 205, UR5e | `UR5E` | 2,000 | 9.2e-13 mm | 3.1e-16 rad |
  | 227, UR10e | `UR10E` | 2,000 | 9.0e-13 mm | 3.9e-16 rad |

  Other DH parameters, under the same mapping, for reference:

  | DH | Chains | Largest position difference |
  |---|---|---:|
  | `UR5E_MENAGERIE` | the 4 UR5e | 1.488 mm |
  | `UR10E_MENAGERIE` | the UR10e | 1.600 mm |
  | `UR5_CB3` | the 4 UR5e | 95.260 mm |

- **The port of megatron's FK** (`vc_fk`) reproduces 5,881 of the 10,000 samples to the bit; the rest differ by at
  most 9.1e-13. The difference comes from the sines and cosines:
  - V8's `Math.sin`/`cos` and macOS's libm, which Rust uses, disagree in the last bit on 5,154 of the 60,000 sample
    angles;
  - every one of the 4,119 samples that aren't bit-identical contains such an angle.

## Options

**(a) M0's plan: fit numerically.** Least squares over joint samples, solving for a base transform and per-joint zero
offsets.
- For: needs no insight into the chain.
- Against: it lands on the exact answer only approximately. It also has no flange term, so it can't fit the flange
  turn below at all.

**(b) A closed-form mapping read from the chain's structure, verified on every sample.**
- For: exact. It's one constant shared by the importer and the tests, and each of its parts is shown to be necessary.
- Against: it holds for chains built like these. A different chain has to be checked, not assumed.

**(c) Keep the VC chain in Vision.**
- Against: UR controllers, the IK and the 500 Hz loop all work in DH. Ruled out by M0 §5.5.

## Decision

**(b).** For UR arms (`VcDhMapping::UR`):
- **Joints:** `q_dh[i] = deg→rad(q_vc[i])` for every joint, with no sign change and no zero offset. VC's `sign` only
  compensates for which way its Y and X axes point; megatron's joint values are already in UR's convention.
- **Base:** `T_vcbase_dhbase` is the identity. The DH base frame is the VC base frame.
- **Flange:** `T_dhflange_vcflange = Rz(+90°)`. VC's flange frame is UR's flange frame turned a quarter turn about
  the flange axis.

So `T_world_vcflange = T_world_vcbase · FK_dh(rad(q_vc)) · Rz(+90°)`.

**Tolerance:** 1e-12 mm and 1e-15 rad. That is the largest measured difference rounded up to the next power of ten,
and it is what the test and `check_chain` assert.

## Consequences

- **Imports are checked, not trusted.** `vision_vcmx::kinematics::check_chain` compares a robot's chain with its DH
  model at 64 fixed joint vectors. Step 12's importer refuses a robot outside the tolerance and names it.
- **Tool boxes,** which megatron stores in VC flange coordinates, move into DH flange coordinates through the flange
  turn (step 12).
- **Joint limits:** VC allows ±360° on every joint, while `JointLimits` allows ±180° on the elbow. FK is unaffected.
  Vision keeps its own limits, and the station's saved joints lie inside them.
- **Menagerie's rounded DH** differs from megatron's chains by up to 1.6 mm. Steps 11 and 14 compare Menagerie with
  `UR5E`/`UR10E`, not with VC.
- **The tolerance's margin is small.** It sits within a factor of 1.1 of the macOS measurement, because both sides
  round in the last bits, and a different libm (Linux, or a later Rust) may round differently. If a platform measures
  more, re-measure, and supersede this record with the new number. The mapping itself doesn't change.
- **What would reopen it:** a future archive whose chain fails `check_chain` (a non-UR arm, or a recovered model
  that isn't nominal). That chain's fallback is M0 §9's: use DH, and record the measured differences.
