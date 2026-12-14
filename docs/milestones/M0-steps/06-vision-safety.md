# M0 · Step 6: `vision-safety`

**Status:** approved 2026-12-06 and built 2026-12-06.
**Milestone plan:** [M0 §6, row 6](../M0-foundations.md#6-work-breakdown), [§5.4](../M0-foundations.md#54-vision-safety)
and the shield properties in [§7](../M0-foundations.md#7-tests).

## Goal

The shield every backend goes through: limits with sourced defaults, the per-tick `check`, `preflight` for a whole
trajectory, the watchdog, the stop profile, and the `Arm<S>` type-state that makes motion on an unarmed arm a compile
error. Pure logic: no threads, no clocks, no I/O; time is passed in. Done when the §7 shield properties pass and the
compile-fail tests pass.

## Changes to M0 §5.4, proposed

1. **The shield keeps its own previous target.** §5.4 has `check(&mut self, prev, target, dt)`. The acceleration cap
   needs the previous *emitted* velocity, which the shield must remember anyway, and a caller passing the measured
   position (or anything else) as `prev` would silently break both caps. So: `Shield::new(limits, kinematics, start)`
   and `check(&mut self, target, dt)`. The shield's state is the last emitted target and velocity.
2. **Stopping distance near joint limits.** A 2° margin is far smaller than the stopping distance at the default
   speeds: 1.05 rad/s at 2.0 rad/s² takes 1.05² / (2 × 2.0) = 0.276 rad (15.8°) to stop. So the shield also caps each
   joint's speed *towards* a limit so that a stop at `max_joint_acc` ends inside the narrowed limits. Moving away from
   a limit is not slowed. Without this, a `Pass` near a limit followed by STOP could leave the narrowed limits and, at
   a hardware limit, trip the controller.
3. **`preflight` returns its own type,** `PreflightProblem { index, kind }`, not `vision_types::Problem` (that one is a
   station-file path plus a sentence; a trajectory problem is a sample index plus a refusal or an intervention).
4. **`force_cap_n` waits for M3.** Nothing uses it before the F/T sensor, and it has no sourced default yet.
5. **The watchdog takes `vision_types::SessionTime`** (monotonic nanoseconds since the session started), so tests
   choose exact times and there is no clock in the crate.

## Files

| File | Contents |
|---|---|
| `crates/vision-safety/Cargo.toml` | Depends on `ur-kinematics`, `vision-types`, `thiserror`. Dev: `proptest`, `trybuild`. Lints: workspace, plus `clippy::unwrap_used` and `expect_used` denied (crate-level `#![deny]` in `lib.rs`, since a member's `[lints]` can only take the workspace table). |
| `src/lib.rs` | Re-exports, crate docs, the denies. |
| `src/limits.rs` | `Limits`, `Workspace`, `ModelCeilings`, defaults per model, `Limits::validate`. |
| `src/shield.rs` | `Shield`, `Verdict`, `Intervention`, `Refusal`, `PreflightProblem`. |
| `src/watchdog.rs` | `Watchdog`, `JOG_HEARTBEAT` (250 ms), `TARGET_TIMEOUT` (100 ms): invariant 4's numbers as constants. |
| `src/stop.rs` | `StopProfile`, `StopRamp`. |
| `src/arm.rs` | `Arm<S>`, `Disconnected`, `Monitoring`, `Armed`, `ArmToken`. |
| `tests/*.rs`, `tests/ui/*.rs` + `.stderr` | Below. |
| `docs/milestones/M0-foundations.md` | §5.4 updated to the changes above and the sourced numbers, once approved. |

## Design

### Limits and their numbers

```rust
pub struct Limits {
    pub joints: JointLimits,       // the arm's limits narrowed by `joint_margin_rad` on each side
    pub max_joint_vel: [f64; 6],   // rad/s
    pub max_joint_acc: [f64; 6],   // rad/s²
    pub max_tcp_speed: f64,        // m/s
    pub workspace: Workspace,      // TCP, in the arm's base frame
}
pub struct Workspace { pub aabb: [(f64, f64); 3], pub r_inner: f64, pub r_outer: f64 }
```

- `Limits::defaults(model, arm_limits: JointLimits)`: the defaults below, with the arm's (station) limits narrowed by
  the margin. Errors if narrowing leaves a joint with `min >= max`.
- `Limits::validate(&self, model) -> Result<(), Vec<LimitsError>>`: config may lower any number, never raise it above
  the model's ceiling, and every number must be finite and positive (`r_inner` may be 0; `r_inner < r_outer`; each
  AABB range ordered). `Shield::new` calls it, so a shield can't be built on bad limits.

**Ceilings** (config can't go above them) and **defaults**:

| Number | UR5e | UR10e | CB3 UR5 | Source |
|---|---|---|---|---|
| Joint velocity ceiling, rad/s | 3.1416 (180°/s) all | 2.0944 (120°/s) base and shoulder, 3.1416 the rest | 3.1416 all | `ur_description` `config/<model>/joint_limits.yaml` `max_velocity` (citing the UR5e/UR10e User Manual v5.8 and the UR5/CB3 manual v3.13); fetched 2026-12-06, rolling at `0eb1a861` |
| Joint velocity default, rad/s | 1.05 (60°/s) | 1.05 | 1.05 | §5.4's bring-up choice; below every ceiling |
| Joint acceleration, rad/s² | 2.0 | 2.0 | 2.0 | §5.4's choice. UR publishes no acceleration limits (every `joint_limits.yaml` says "acceleration limits are not publicly available"), so **the default is also the ceiling** until a source is recorded. |
| TCP speed, m/s | 0.25 | 0.25 | 0.25 | §5.4's bring-up choice; with no cited ceiling, **the default is the ceiling** too. |
| Joint margin | 2° | 2° | 2° | §5.4's choice; a margin may grow, never shrink below 0. |
| Workspace `r_inner` / `r_outer`, m | 0.20 / 0.80 | 0.20 / 1.20 | 0.20 / 0.80 | UR5e: v1 `python_urtde/common/safety.py` `REACH` ("pulled in from the arm's nominal reach"). UR10e: §5.4's choice. CB3 UR5: the UR5e's numbers, since both have the same nominal reach. The reach figures (850 mm UR5e and CB3 UR5, 1300 mm UR10e) get cited from UR's datasheets when this is built; if they can't be, these rows say "chosen". |
| Workspace AABB, m | x, y, z each ±`r_outer` | same | same | Derived: the box around the reach cylinder, so by default it adds nothing. A station narrows it (M1 config). |

The ceilings live in `ModelCeilings::of(model)`, one place, each with its source in a doc comment, and a test pins them
to the YAML's degrees.

### The shield

```rust
pub enum Verdict { Pass(Joints), Limited { q: Joints, why: Intervention }, Reject(Refusal) }
impl Shield {
    pub fn new(limits: Limits, model: ArmModel, kinematics: Kinematics, start: Joints) -> Result<Self, ShieldError>;
    pub fn check(&mut self, target: &Joints, dt: f64) -> Verdict;
    pub fn preflight(&self, traj: &[Joints], dt: f64) -> Vec<PreflightProblem>;
    pub fn last(&self) -> (Joints, Joints);   // last emitted target and velocity
}
```

`kinematics` carries the tool, so the workspace and TCP speed are the TCP's. `start` must itself be inside the limits
and the workspace (else `ShieldError`), and the starting velocity is 0.

**`check`, in order:**
1. **Refuse bad input:** a non-finite target, a non-finite or non-positive `dt`. → `Reject`.
2. **Refuse the target** if it is outside the narrowed joint limits or its TCP is outside the workspace (AABB *and*
   `r_inner ≤ hypot(x, y) ≤ r_outer`). → `Reject`, the caller must stop.
3. **Limit the step.** The requested velocity is `qd = (target − last) / dt`. Each joint has an allowed velocity
   interval: within `±max_joint_vel`, within `last_qd ± max_joint_acc·dt`, and, towards a limit, slow enough to stop
   inside it (change 2; the discrete-time bound, so it holds at the tick level, not just in the continuous limit).
   - **Scale first:** the largest `s ∈ [0, 1]` with `s·qd` inside every joint's interval keeps the direction of the
     step. Each interval constrains `s` linearly, so this is exact, not a search.
   - **If no `s` fits** (the arm is moving and the new target turns it faster than the deceleration allows), each
     joint is clamped to its own interval instead, and the intervention says the direction changed.
   - **TCP speed:** if the step's TCP displacement (FK at `last` and at the candidate) exceeds `max_tcp_speed·dt`, `s`
     is lowered by bisection within the joints' feasible range until it fits. If even the lowest feasible `s` is too
     fast (the arm can't slow down within its acceleration cap), it's a `Reject` with that sentence.
4. **Re-check the emitted position** against the joint limits and workspace: a clamped step can overshoot the target.
   It is `Reject` if it fails.
5. `Pass(target)` if nothing was changed, else `Limited { q, why }`. The shield records the emitted `q` and its
   velocity. A `Reject` records nothing.

**After a `Reject`, the shield latches:** every later `check` returns `Reject(Refusal::Latched)` until it is rebuilt
(in `Arm`, by stopping and re-arming with a new token). This makes "the caller must stop" hold even if the caller
ignores the first refusal.

**`Refusal`** (`thiserror`, every variant's message a sentence with numbers, in SI):
`JointLimit { joint, value, min, max }` ("joint 3 (elbow) target 3.120 rad is outside the allowed −3.107..3.107 rad"),
`Workspace` (which bound, the TCP position and the bound), `NonFinite { joint }`, `BadTimeStep { dt }`,
`TcpTooFast { speed, cap }`, `Latched { first: Box<Refusal> }`.
**`Intervention`:** which constraint bound the step (joint velocity, acceleration, stopping distance, or TCP speed), the
joint where it applies, the requested and allowed values, and the scale; `Redirected` for the per-joint clamp.

**`preflight(traj, dt)`** runs the same checks on a copy of the shield's state, without latching, and returns every
problem with its sample index: each refusal, and each step that `check` would limit (a plan should not depend on the
shield to slow it down). An empty list means the trajectory would pass tick by tick, unchanged.

### Watchdog

`Watchdog::new(timeout, now)` starts fed at `now`. `feed(t)` keeps the latest time (an older `t` is ignored).
`expired(t)` is true when `t − last_feed > timeout`, so at exactly the timeout it has not expired, 1 ns later it has.
A `t` before the last feed (a clock or session mix-up) counts as expired: the safe side, like `Stamped::age`.

### Stop profile

`StopProfile::new(max_joint_acc)`, `ramp(q, qd) -> StopRamp`. The ramp is **synchronized**: every joint stops at the
same time `T = max_i |qd_i| / a_i`, each decelerating at `|qd_i| / T ≤ a_i`. So the arm stops along the line it was
moving on, in joint space, as `stopj` does, and the joint that needs longest decelerates at its full cap.
`StopRamp::at(t)` gives position and velocity (closed form), and `StopRamp::ticks(dt)` yields a target per tick, the
last one at exactly `T` with velocity 0. Any non-finite input gives a ramp that holds `q` (velocity 0).

### Type-state

```rust
pub struct Arm<S> { id: ArmId, shield: Option<Shield>, state: S }    // fields private
impl Arm<Disconnected> { pub fn new(id, limits, model, kinematics) -> Result<Self, ShieldError>; pub fn connect(self) -> Arm<Monitoring>; }
impl Arm<Monitoring>   { pub fn arm(self, token: ArmToken, at: Joints) -> Result<Arm<Armed>, (Self, ShieldError)>; pub fn disconnect(self) -> Arm<Disconnected>; }
impl Arm<Armed>        { pub fn servo(&mut self, target: &Joints, dt: f64) -> Verdict; pub fn stop(self, qd: Joints) -> (Arm<Monitoring>, StopRamp); }
```

- `servo` exists only on `Arm<Armed>`. Arming takes an `ArmToken` by value and builds a fresh shield at `at`.
- **Stopping disarms:** `stop` consumes the armed arm and returns it monitoring, with the ramp to follow. Arming again
  needs a new token, so nothing re-arms by itself (invariant 7).
- **`ArmToken`** has a private field, so code outside the crate can't write one. In M0 the only way to get one is
  `ArmToken::simulation()`. M3 adds the operator-authenticated path and splits tokens by backend, so a simulation
  token can't arm a real arm; that split needs the backends, which don't exist yet.
- In M0 there are no backends, so `connect` only changes the state. M1 gives the states their backend handles.

## Tests

All in `crates/vision-safety/tests/`; `PROPTEST_CASES` overrides the case counts, as in the other crates.

| File | Tests |
|---|---|
| `limits.rs` | Ceilings equal the YAML's degrees, converted, per model (the source cited in the test). Defaults narrow the arm's limits by 2° and validate. **One failing case per rule:** velocity above the ceiling (UR10e base at 2.1 rad/s), acceleration above 2.0, TCP speed above 0.25, a NaN, a zero, `r_inner ≥ r_outer`, an AABB range reversed, a margin that leaves `min ≥ max`; each one error, with its sentence. |
| `shield_props.rs` | proptest, 2000 cases, all three models, random tools, random sequences of 1–200 targets (in and out of limits, near limits, reversing, NaN) and `dt` from 1 ms to 100 ms: no `Pass`/`Limited` position leaves the narrowed limits or the workspace; no emitted step exceeds the velocity cap, the acceleration cap or the TCP speed cap (within 1e-9); a `Reject` emits no target and changes no state; after a `Reject` every check is `Latched`; **from every emitted state, the stop ramp stays inside the narrowed joint limits** (change 2); `Pass` returns the target exactly. |
| `shield.rs` | One case per rule: a target past a joint limit, below `r_inner`, beyond `r_outer`, outside each AABB face, NaN, `dt` 0 and negative; a too-fast step scaled (and the scale checked); an acceleration-bound step; a reversal that needs `Redirected`; a TCP-speed-bound step; slowing towards a limit but not away from it; the full refusal sentences. `preflight`: a clean trajectory gives no problems; one with a joint-limit sample and a too-fast step gives exactly those two, with their indices; it doesn't change or latch the shield. |
| `watchdog.rs` | proptest: for any timeout and feed times, `expired(t)` ⇔ `t − last > timeout`; at the timeout not expired, 1 ns later expired; a stale `feed` is ignored; `t` before the last feed is expired. The two invariant constants are 250 ms and 100 ms. |
| `stop.rs` | proptest: every joint reaches 0 by `max_i(|qd_i| / a_i) + dt`; speed never rises from tick to tick; no joint decelerates faster than its cap; the ramp's positions stay on the line of motion; `qd = 0` gives one tick at `q`; NaN input holds still. |
| `arm.rs` | Connect, arm, servo, stop, re-arm with a new token; `stop` returns the ramp from the last emitted velocity; arming at a position outside the limits fails and gives the arm back. |
| `compile_fail.rs` + `tests/ui/` | `trybuild`: `servo` on `Arm<Monitoring>` and on `Arm<Disconnected>`; `ArmToken { .. }` built outside the crate; using an arm after `stop` moved it. Each `.stderr` committed. |

**`tests/ui/` and the policy rules:** rule 6 scans only `src/`, and cargo doesn't treat `tests/ui/*.rs` as targets, so
neither rule 6, fmt nor clippy sees them. I'll check that by running the gate, and record it.

**Gate time:** `trybuild` builds its cases in its own target directory. The first run builds `vision-safety` and its
dependencies again; later runs reuse it. I'll measure the gate before and after.

**Deliberate failures,** as in step 5, in a scratch copy: no stopping-distance cap; no re-check after clamping; no
latch; `Pass` without the TCP-speed check; an `ArmToken` with a public field. Each must turn the gate red at test.

## Done when

- [x] You have approved this plan (and the five changes to §5.4).
- [x] The §7 shield properties and the compile-fail tests pass; every rule has a failing-case test.
- [x] `cargo xtask check` is green.
- [x] The "Results" section is filled in, and the step is one commit on `m0`.

## Not in this step

- Backends, and wiring the shield and watchdog into a control loop (M1).
- Collision checks (steps 13–14); the shield's workspace is the TCP's only.
- Stopping distance against the *workspace* (only joint limits get it here). The shield checks the TCP's position at
  each target, so a stop can carry the TCP past the workspace boundary. I'll measure the worst overrun at the default
  limits in a test and record it in Results; whether to cap it is for M1, when the stop is wired in.
- The force cap and the hardware arming path (M3).

## Results

Built 2026-12-06.

**What exists:** the `vision-safety` crate (`limits.rs`, `shield.rs`, `watchdog.rs`, `stop.rs`, `arm.rs`) with 42 tests
in `tests/` (arm 4, compile_fail 1 running 5 cases, limits 9, shield 14, shield_props 2, stop 6, watchdog 5, doctest 1).
M0 §5.4 describes what was built, including the approved changes and the sourced numbers. README lists the crate.

**Different from the plan:**
- **The stop is per joint, not synchronized.** Every joint decelerates at its own cap, so each stops in the shortest
  time and distance it can (`qd_i²/(2·a_i)`), like `stopj`. A synchronized stop stretches every joint's stop to the
  slowest joint's time. A joint moving slowly near its limit would then travel up to `|qd_i|·T/2`, more than the
  stopping-distance cap allows for, and the cap is per joint. The stop test checks that each joint moves steadily
  towards its rest position and stops at exactly `qd²/(2a)`, in place of "stays on the line of motion".
- **`preflight` is a dry run of `check`, and ends at the first refusal.** The plan judged each sample "as if the
  previous one had been sent exactly". In the first build, that put the dry run in states the shield never reaches
  (already over the TCP cap), which gave long runs of misleading `TcpTooFast` refusals. Now `preflight` reports what
  `check` would do on each tick, and stops at a refusal, because `check` would latch there.
- **The TCP cap aims at 99% when it limits, and has a second braking candidate.** The first build refused on 4 of
  560,000 drifting ticks (`TcpTooFast` during ordinary motion). Two causes: limiting to exactly the cap left no
  headroom for the next tick's change in geometry, and moving every joint towards 0 can *raise* the TCP speed when
  joints' contributions cancel. The fix slows to 99% of the cap. Its floor is the slower of every joint towards 0 and
  the previous velocity braked uniformly (which keeps the joints' mix). It blends towards the request by bisection
  (32 steps); the per-joint ranges form a box, so every blend stays inside them. The refusal stays as the last resort.
  It was never hit afterwards (below).
- **The reach cylinder is checked before the box,** so a TCP past both gets the reach sentence ("move the target
  closer"), the more useful of the two. With the default box around the cylinder, only a narrowed box reports a face.
- **`Arm::stop` takes no velocity:** it uses the shield's last emitted target and velocity (the plan's `arm.rs` test
  already said so). `Arm::arm` returns `Box<ArmRefused { arm, error }>` on failure (clippy's `result_large_err`
  refused the plain tuple).
- **Two more compile-fail cases:** a token reused after arming and an arm used after `stop`, as well as `servo` while
  monitoring or disconnected and a forged token. Each `.stderr` holds exactly one error, the intended one.
- **Sources:** the velocity ceilings were checked against `ur_description` (rolling, `0eb1a861`, fetched 2026-12-06).
  UR's datasheet reach figures were not fetched, so the CB3 UR5's 0.20 / 0.80 m are recorded as "the UR5e's numbers"
  and the UR10e's 1.20 m as a choice, as the plan allowed.
- **Proptest case counts** honour `PROPTEST_CASES` through `common::cases` (as `ur-kinematics` does). The drift
  property runs 256 cases by default, since each runs up to 2,000 ticks.

**Measured:**

| What | Result |
|---|---|
| Soak, release, `PROPTEST_CASES=100000`: random sequences (all models, random tools, near-limit starts, 1–200 targets each) | pass, 17.1 s |
| Soak, release, `PROPTEST_CASES=20000`: drift (4 s of steady push per case, 2 / 8 / 20 ms ticks) | pass, 29.1 s |
| Soak, release, `PROPTEST_CASES=100000`: stop, watchdog | pass, 1.4 s and 0.1 s |
| Verdicts over 20,000 drift cases (5.77 M ticks, scratch counter): limited by TCP speed / acceleration / velocity / stopping distance / redirected | 4,225,300 / 1,185,627 / 125,827 / 116,799 / 92,349 |
| … passed; refused at a joint limit / the workspace (the drifting targets themselves crossed them) | 5,278; 15,751 / 2,336 |
| … `TcpTooFast` refusals | **0** (4 in 560 k ticks before the fix above) |
| Worst TCP overrun past the workspace during a stop, from every emitted state of those 20,000 drift cases, flange TCP, default limits | **73 mm** |
| `tests/ui/` and the policy rules | rule 6 scans only each member's `src/` (`xtask/src/policy/mod.rs`); `cargo fmt --all --check` passed with a misformatted `#[test]` appended to a ui case, so fmt doesn't see them either |

The 73 mm overrun is the gap the plan named. The shield keeps a stop inside the joint limits, not inside the
workspace. Whether to cap it is for M1 (noted in the step index).

**Hand checks: deliberate failures,** each in a scratch copy with its own target directory, formatted, through
`cargo xtask check`; each exit code 1, at **test**:

| Change | First failing test |
|---|---|
| no stopping-distance cap | `speed_towards_a_limit_is_capped_but_not_away_from_it` (and, run on their own, both `shield_props` properties: "joint 4 at 6.2226 moving 0.3409 stops at 6.2517", past the 6.2483 limit) |
| no re-check of the emitted position | `a_clamped_step_that_overshoots_out_of_the_workspace_is_refused`. **The first run stayed green:** no test had a clamped step overshooting its target out of the workspace. That test was added. |
| no latch | `a_refusal_latches_until_stopped_and_re_armed` |
| no TCP speed check | `the_tcp_speed_cap_slows_the_step` |
| `ArmToken` with a public field | `type_state` (`forge_token.rs` compiles) |

**Tests:** 246 in all, passing: 42 in `vision-safety`, 40 in `vision-types`, 62 in `ur-kinematics`, 102 in `xtask`.

**`cargo xtask check`:** green, exit code 0. With everything built: policy 0.01 s, fmt 0.20 s, clippy 0.39 s, test
27.10 s; 27.70 s in all (15.03 s after step 5). `vision-safety`'s share: `shield_props.rs` 6.26 s, `compile_fail.rs`
1.24 s (trybuild, once its own target directory is built), `stop.rs` 0.44 s.
