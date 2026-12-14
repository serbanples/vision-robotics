# M7 Skill library

## 1. Goal and demo

Grow the registry from Reach to the skills the orchestrator needs: **push**, **pick & place** (and colour-sort / stack
as compositions), **peg-in-hole** ("fit through a hole"), **handshake** (new), and **two-arm handover**. Each skill
follows the same path:
1. a task spec and a scripted oracle in sim;
2. training through Vision's trainer;
3. twin validation through Vision's skill runner;
4. shadow, then real validation with recorded evidence;
5. a policy card;
6. availability to the Mind's skill mode.

**Demo:**
1. In the console, tell the Mind: "sort the cubes by colour into the bins, then put the peg in the 2 mm hole".
2. The Mind composes validated skills into one plan. The operator approves it.
3. The real UR5e executes it, with success verified by perception, and everything recorded in Rerun.
4. Separately, a supervised handshake demo under the lab's safety approval.

## 2. Prerequisites

- M5: trainer, registry, skill runner. M6: perception and Mind skill mode. M3: real arm.
- **Force/torque:** the UR5e's built-in flange F/T sensor (e-Series), read via RTDE `actual_TCP_force` / `ft_raw_wrench`
  (M3 recipe).
- **Compliance:** URScript `force_mode` (with `force_mode_set_damping` and `force_mode_set_gain_scaling` on e-Series) and
  `zero_ftsensor()`. Vision's servo script gets a `FORCE` command mode (§5.2).
- **Fixtures:** push mat with goal markings; bins; coloured cubes (as in M6); a **peg-and-hole fixture** (3D-printed or
  machined, holes at **3, 2, 1, 0.5 mm** clearance); AprilTags on objects and fixtures.
- **Ground truth for real success:** RealSense + AprilTags (always), or OptiTrack rigid bodies if available (open
  question 6). **No gate depends on OptiTrack.**
- **Handshake:** the lab's written safety approval for human–robot contact (open question 9); the controller's safety
  configuration in a reduced, collaborative setting (§5.5); trained participants only (the operator first).
- **Two arms** for real handover: requires a second physical arm (open question 3). Otherwise handover is twin-only.
- GPU training (cluster) is strongly recommended from here on: pick & place and peg-in-hole need many more samples than
  Reach.

## 3. Scope

**In scope:**
- The five skills above: task specs, oracles, training, validation, cards.
- Force-mode support in Vision's servo script and the shield.
- Real success verification via perception.
- Base-to-base calibration for two arms.
- Mind integration (skill descriptions, composition into plans).
- Instruction suite extension.

**Out of scope:**
- Toss (ai-ur5 T8; needs a cage).
- Shape sorter (T3) as its own policy: it's a composition of pick & place and peg.
- Language-conditioned single policies (T13): the Mind composes instead.
- Learned handshake: v1 is a composed controller (§5.5).

## 4. Deliverables

```
trainer/ur5lab/tasks/{push,pick_place,peg_insert,handover}/   task.py mdp.py reset.py ur5e/task.py oracle.py
trainer/vision_trainer/oracles.py                              scripted oracles (sim, ~100%)
crates/vision-rtde/src/script/   + FORCE mode (force_mode params via registers), zero_ftsensor on entry
crates/vision-safety/            + force/torque caps, contact-rate limits, per-skill cap sets
crates/vision-core/src/skills/   + composed skills (handshake), two-arm synchronised runner
crates/vision-perception/        + hand tracking (handshake), object pose via AprilTags, success checkers per task
assets/fixtures/                 CAD/STL of fixtures (peg/hole, bins) + MuJoCo models
config/scenarios/                push, pick_place, peg_{3,2,1,0_5}mm, handshake_dummy, handover
models/<skill>/<version>/        cards + evidence
docs/acceptance/M7-<skill>.md    per-skill real validation records
docs/safety/handshake.md         hazard analysis, caps, procedure, sign-off
docs/reports/M7.md
```

## 5. Design

### 5.1 Skill specs

Every task follows ai-ur5's pattern: reaf `TaskLayer`, `DeviceLayer`, robot-specific `ur5e/task.py`, and a scripted
**oracle** that solves it about 100% of the time in sim, proving solvability and correct success detection. The
deterministic eval uses 3 seeds.

| Skill | Obs (state first; RGB-D later if needed) | Action | Success (sim and real) | Sim gate | Real gate |
|---|---|---|---|---|---|
| **Push** (T7) | proprio + object pose + goal | joint Δ, EE height held | object ≤ 20 mm from goal | oracle ~100%; PPO ≥ 90% (3 seeds) | ≥ 70% over 50 trials |
| **Pick & place** (T4/T5) | proprio + object pose (+ colour/target id) + gripper | joint Δ + gripper | object inside bin volume, released | ≥ 90% | ≥ 70% over 50 trials |
| **Peg-in-hole** (T2 v2) | proprio + **F/T** + hole pose (+ wrist RGB-D later) | EE Δ (IK) under force mode | peg ≥ 15 mm deep | ≥ 90% (curriculum 3 → 0.5 mm) | ≥ 70% at **2 mm** clearance |
| **Handshake** (new) | hand pose + F/T + proprio | composed controller (§5.5) | see §5.5 | twin with a scripted dummy hand | supervised acceptance (§5.5) |
| **Handover** (T12) | both arms' proprio + object pose | 2 × (joint Δ + gripper), centralised | object held by arm B only | ≥ 85% | only if two real arms exist |

**Colour-sort and stack** aren't separate policies. The Mind composes them from pick & place with targets from
perception, as in M6 instructions 3 and 5.

**State-first policy, then vision:** real runs use object poses from perception (AprilTags or colour + depth) as the
observation, as ai-ur5 planned with mocap. Image-input students are a later option, and the policy spec already allows
image observations.

### 5.2 Force mode (peg-in-hole, handshake)

**Servo script** gets a `FORCE` command:
- `force_mode(task_frame, selection, wrench, type=2, limits)` with damping and gain scaling.
- Parameters are carried in input double registers.
- `zero_ftsensor()` runs when entering force mode with the arm still.
- `end_force_mode()` runs on exit or STOP.
- **STOP during force mode** ends force mode, then stops. This is tested in URSim.

**Shield additions (per skill cap set from the card):**
- maximum flange force and torque magnitude, a hard stop above it;
- maximum force rate;
- maximum TCP speed while in contact;
- a contact-only workspace (a small box around the hole or the handshake zone);
- force mode allowed only inside that box.

**Twin:** the twin approximates force mode with an admittance controller on the flange site sensor. The twin-vs-real
contact behaviour is measured and recorded on the peg fixture. This is the main sim-to-real risk.

### 5.3 Real success verification (no OptiTrack dependency)

- **Per task checker** in `vision-perception`:
  - push: object tag pose vs goal;
  - pick & place: object tag inside the bin volume, plus gripper empty;
  - peg: wrist-camera tag on the peg plus the TCP depth along the hole axis (from FK) ≥ 15 mm;
  - handover: object tag moves with arm B; arm A's gripper open.
- **OptiTrack** (if available): NatNet client in Rust, rigid bodies on objects, mocap→world registration from
  point-set correspondences. Used as **additional** ground truth and to measure the perception checkers' error.
- Every real trial records its `.rrd`, checker result, and operator override (if the operator disagrees, both are kept).

### 5.4 Two arms (handover)

- **Base-to-base calibration:** each arm observes the same AprilTag board (wrist camera, hand-eye from M6). Compose
  `T_world_base_A` and `T_world_base_B`; residuals are reported. The result updates `config/station.toml` through an
  operator-reviewed diff.
- **Synchronised runner:** one skill thread drives both arms' targets on the same 10 Hz tick. Each arm keeps its own
  control thread and shield. The station guard checks arm–arm clearance **every tick** with a tighter margin (config).
- **STOP** of either arm stops both while a two-arm skill is running.

### 5.5 Handshake: a composed skill (new), safety first

**Concept:** the robot **offers** its hand. It never closes the gripper on a person.
- The end effector is a soft, rounded handle (a 3D-printed cover on the gripper, or a dedicated tool) with a known TCP.
- The person grasps it.
- The robot performs a small, compliant up-and-down shake.
- The robot withdraws when the person lets go.

**State machine** (in core, each state logged):
```
Idle ─(hand detected in offer zone ≥ 1 s, operator armed the skill)─► Approach
Approach: reach-style motion to a point 150 mm in front of the tracked palm, ≤ 0.10 m/s  ─► Offer
Offer: hold still, force mode with low stiffness; wait for grasp = sustained |F| > grasp threshold (≤ 5 s, else Withdraw)
Shake: force mode, vertical sinusoid ≤ 30 mm amplitude at ~1.5 Hz, ≤ 3 cycles; lateral compliant
Release: |F| < release threshold for 0.3 s ─► Withdraw (back to offer pose, then home) ≤ 0.10 m/s
Any: |F| > cap, hand lost > 200 ms during Approach, person leaves zone, STOP ─► Freeze (zero velocity, compliant) then Withdraw on operator command
```

**Perception:**
- RealSense colour + depth, with an ONNX hand-landmark model run via `ort`. A palm pose is fitted from the landmarks and
  depth.
- With OptiTrack, a glove rigid body as an alternative source. The offer zone is a fixed box in world.

**Caps:**
- **Initial values, to be set with the lab's safety officer, never raised without review:**
  - approach speed ≤ 0.10 m/s, shake amplitude ≤ 30 mm;
  - force cap in the Vision shield well below the controller's limit;
  - the controller safety configuration in a reduced mode with its own force and speed limits as the hardware backstop.
- The relevant standard for power- and force-limiting collaborative operation is **ISO/TS 15066**. Values come from
  the lab's risk assessment against it, not from this document.

**Validation:**
1. Twin with a scripted, compliant dummy hand (a mocap body with a spring).
2. Real with a **force gauge or dummy hand fixture** in place of a person: verify the caps, the release, and the freeze
   behaviours.
3. Only then the operator, under the procedure in `docs/safety/handshake.md`.

**Gate (real, operator as participant, ≥ 20 trials):**
- measured peak force always below the cap;
- release detected within 300 ms of letting go;
- every abort path exercised: STOP, hand removed mid-approach, over-force with the dummy.
- A learned handshake (comfort, timing) is a later option.

### 5.6 Mind integration

- Each card has an **agent-facing description**: what the skill does, its parameters with units, preconditions ("cube
  ≤ 50 mm, on table, gripper empty"), validation level, and failure modes. `list_skills` returns it.
- Plans can mix skills and primitives. The M2 approval UI shows the skill, its version, its validation level and the
  rehearsal for each step.
- **Instruction suite v2** (twin, then a real subset): colour-sort 3 cubes, stack 2, push to goal, peg into 2 mm, and
  "hand me the red cube" (handover to a fixed drop zone, not to a person).

## 6. Work breakdown (per skill, in this order: push → pick & place → peg → handover → handshake)

| # | Task | Done when |
|---|---|---|
| 1 | Task spec + fixtures (CAD + MuJoCo model) + scenario | scene exports; fixture printed/measured |
| 2 | Scripted oracle | ~100% in sim; success detection verified by inspection in Rerun |
| 3 | Train (3 seeds, cluster) + eval + export + parity | sim gate met; card created (`trained`) |
| 4 | Twin validation via Vision's runner | `twin_validated` |
| 5 | Real success checker + accuracy vs ground truth (OptiTrack or manual measurement) | checker error recorded |
| 6 | Shadow on real | `shadow_validated` |
| 7 | Real trials (50) under approval | real gate met; `real_validated` |
| — | Force mode in script + shield caps + URSim tests (before peg) | STOP in force mode tested |
| — | Base-to-base calibration + sync runner (before handover) | residuals recorded |
| — | Handshake: hazard analysis + approval → twin → dummy fixture → operator | `docs/safety/handshake.md` signed; gate met |
| — | Mind instruction suite v2 | results in `M7.md` |

## 7. Tests

- **Oracles:** success ~100% per task in sim. If the oracle fails, the task or the checker is wrong.
- **Checkers:** sim checker vs ground-truth state on recorded episodes, with zero disagreements. Real checker vs
  OptiTrack (or manual measurement), with error recorded.
- **Force mode:** URSim: enter, exit, STOP in force mode, register handoff. Shield force caps on recorded wrench streams
  (property tests).
- **Two-arm runner:** STOP propagation, clearance margin enforcement, per-arm shield independence.
- **Handshake state machine:** every transition and abort path, with injected perception and force streams. Then the
  dummy-fixture hardware tests.

## 8. Gate

- [ ] Push, pick & place and peg-in-hole meet their **sim** gates (3 seeds) and **real** gates (50 trials,
      perception-verified, evidence recorded). Peg at 2 mm clearance.
- [ ] Handover meets its sim gate in the twin. Real only if two arms are available; otherwise deferred with a note.
- [ ] Handshake: hazard analysis approved, dummy-fixture tests passed, operator trials meet §5.5, every abort path
      exercised.
- [ ] Every skill has a card with its validation level and evidence. The Mind composes them in instruction suite v2.

## 9. Risks and spikes

| Risk | Fallback |
|---|---|
| Contact sim-to-real gap (peg) | force-mode compliance absorbs error; curriculum; real fine-tuning later (ai-ur5 R2) |
| Perception success checks less accurate than mocap | AprilTags on objects; OptiTrack where available; manual measurement for the gate sample |
| Only one real arm | handover is twin-only; documented |
| Handshake approval not granted | handshake stays twin and dummy-fixture only |
| Training cost (GPU) | cluster; state-based policies first |

## 10. Open questions

- Q3, Q6 and Q9 from [README](README.md).
- What are the exact fixture dimensions and objects in the lab (cube sizes, bins, peg diameter)? These should be
  decided before training, so the sim matches reality.

## 11. Reused from v1

| v1 path | Use |
|---|---|
| `ai-ur5/docs/PLAN.md` (task catalog T7, T4/T5, T6, T2, T12; R1/R2 gates; oracles; curriculum; mocap plan) | task specs and gates |
| `ai-ur5/ur5lab/tasks/reach/**` | task structure template |
| Playground `manipulation/pick_cube` (in the venv) | base for pick & place (`InsideSiteDevice`, `MultiAssetDevice`) |
| `leesweqq/DRL_Peg-in-Hole_UR5` (referenced in ai-ur5 PLAN) | prior art for peg-in-hole |
| megatron `utils/station.json` | which arms are physically adjacent for handover |
