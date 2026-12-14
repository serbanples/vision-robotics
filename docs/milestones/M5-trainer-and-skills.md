# M5 Trainer and skills

## 1. Goal and demo

Close the loop from training to running:
1. **Train:** Python on CPU (Mac) or H100 (cluster), supervised by Rust.
2. **Export:** an ONNX policy plus a machine-readable spec of exactly what it observes and outputs.
3. **Register:** an immutable model registry with policy cards and eval results.
4. **Run:** Vision's **skill runner** executes the policy in core (`ort`, 10 Hz policy → 500 Hz servo) on any backend,
   gated by the card's validation level.

**Demo:**
1. Run `vision train UR5eReach --seeds 0,1,2 --where local`. The console shows the jobs.
2. When training ends, the registry has `reach@1` with its card and eval.
3. In the console (or through MCP), run "Reach to (−0.45, −0.10, 0.25)" on the twin arm. The viewer shows the policy's
   targets, the TCP and the target marker.
4. Run the shadow validation on the real arm (M3): the policy runs, but nothing is sent.

## 2. Prerequisites

- M4: the twin, exported scenes, and the `trainer/` skeleton. M3 only for shadow and real validation.
- Python via uv: the same lock as ai-ur5 (MuJoCo 4.0.1, mujoco-playground 1.0.1, rsl-rl 5.4.2, torch 2.13, warp, reaf).
- **Cluster** (open question 7): a SLURM account, an H100 partition, ssh access, and a scratch path.
  CPU-only training works on the Mac. ai-ur5's Reach reached 100% with 500 iterations, 64 worlds on CPU.
- `ort` 2.x with a matching ONNX Runtime. Use `ort`'s `download-binaries` for dev. On the robot PC, use a pinned runtime
  shipped with the release.

## 3. Scope

**In scope:**
- `trainer/` (ur5lab copied, plus export and eval-export scripts).
- The Rust job manager (local + SLURM).
- The model registry, policy spec and policy cards.
- `vision-policy` (`ort` runner) and the core skill runner.
- Rerun logging of training curves and eval rollouts.
- Parity tests; the skill tools in MCP; the validation levels.
- The first investigation using Vision's tools: **ai-ur5's open tool-tilt issue**.

**Out of scope:**
- New tasks (M7).
- Vision-based policies (camera input). The `policy_spec` format allows them; no task uses them yet.
- System identification is **in scope only as a measurement**: twin vs real step responses, recorded. Tuning the twin
  to match is a follow-up.

## 4. Deliverables

```
trainer/
  pyproject.toml uv.lock         same pins as ai-ur5 (copied lock; any change recorded)
  ur5lab/                        copied from ai-ur5 @1656393 (robots, tasks/reach, rl, eval) + PROVENANCE.md
  vision_trainer/
    export_deploy.py             checkpoint → policy.onnx + policy_spec.json (+ parity fixture)
    export_scene.py              (from M4)
    eval_export.py               eval → eval.json (ai-ur5 format) + per-episode rollouts (.npz) for Rerun
    progress.py                  JSON-lines progress on stdout for the Rust supervisor
  slurm/train.sbatch.tmpl
crates/vision-trainer/           job manager (lib + CLI `vision train|jobs|logs|cancel|register|eval`)
crates/vision-registry/          model registry (lib): store, cards, validation levels
crates/vision-policy/            ort runner + policy_spec + obs/action pipelines (no I/O)
crates/vision-core/src/skills/   skill runner (10 Hz policy, 500 Hz interpolation), skill tools
models/                          registry root (gitignored blobs; cards + eval JSON committed)
docs/reports/M5.md, docs/reports/tilt-investigation.md
```

## 5. Design

### 5.1 Training engine (Python, supervised by Rust)

- `trainer/ur5lab` is a **copy** of ai-ur5's `ur5lab`; ai-ur5 itself is never modified. The copy keeps the Playground
  registration (`UR5eReach`), the `ReachRunnerCfg` (PPO; MLP 256-256-128, ELU, `obs_normalization = True`; `nworld`
  4096 on GPU / 64 on CPU; `num_steps_per_env` 24; `save_interval` 100), and `ur5lab.rl.train` and `ur5lab.eval.evaluate`.
- The Rust supervisor runs `uv run python -m ur5lab.rl.train --env=… --seed=… --device=… --logdir=… --overrides='{…}'`
  (the `train_seeds.sh` invocation) as a child process.
  - It captures stdout and stderr to `runs/train/<job>/seed<k>.log`.
  - It parses `progress.py`'s JSON lines: iteration, mean reward, episode length, success metric, fps.
  - It streams those into Rerun under `train/<job>/seed<k>/…`.
- **Job spec** (`jobs/<job>.toml`):
  - `{ task, seeds, iterations, nworld, device, where = "local" | "slurm", overrides }`;
  - plus the git hash of `trainer/` and the `uv.lock` hash, recorded into the job.
- **SLURM** (`where = "slurm"`):
  1. rsync `trainer/` and `assets/scenes/` to the cluster scratch path.
  2. Render `train.sbatch.tmpl` (job array over seeds; `--gres=gpu:1`; time and partition from config) and submit it
     with `sbatch` over ssh.
  3. Poll `squeue`/`sacct` every 30 s, and tail the logs over ssh.
  4. rsync the checkpoints back when the job completes.
  - Nothing runs on the cluster except through SLURM. Credentials stay in the user's ssh config, never in Vision config.
- **Eval:** the same as ai-ur5: deterministic (mean) action, 512 episodes per seed, latest checkpoint.
  - `eval.json` keeps ai-ur5's format exactly: per run `{episodes, success_rate, final_distance_mm_p50,
    final_distance_mm_p95, reached_at_least_once, time_to_success_s_p50}`, plus
    `aggregate {runs, success_rate_mean, success_rate_std, success_rate_min}`.
  - `eval_export.py` also saves rollouts: per episode, joints, TCP, target, actions, rewards. They're replayed into
    Rerun (`eval/<model>/<seed>/<episode>/…`) for debugging.

### 5.2 Deploy export and `policy_spec.json`

**`export_deploy.py`** loads a run's checkpoint with rsl_rl `OnPolicyRunner` and calls
`runner.export_policy_to_onnx(dir, filename="policy.onnx")`. This uses `alg.get_policy().as_onnx()`, which includes the
**observation normalizer** because `obs_normalization = True`. It also writes:
- **`policy_spec.json`**, the contract between trainer and runner (the field list is below).
- **`parity.npz`**: 1000 recorded observation→action pairs from PyTorch (deterministic), used by the Rust parity test.

`policy_spec.json` fields:

| Field | Reach value (verify on export; read from the env config, never typed by hand) |
|---|---|
| `task`, `robot`, `menagerie_commit`, `trainer_git`, `mujoco_version` | `UR5eReach`, `ur5e`, `370c439…`, …, `4.0.1` |
| `control_hz` | 10 |
| `obs` (ordered terms, each `{name, dim, frame, units, source}`) | `joint_pos` 6 (q − READY_QPOS, rad); `joint_vel` 6 (rad/s); `tcp_to_target` 3 (target − TCP, m, base frame); `last_action` 6 (raw action in [−1, 1]); total **21** |
| `action` | `delta_joint`: `a ∈ [−1,1]^6` (clipped), smoothing `s = 0.5`: `d_t = (1−s)·a_t + s·d_{t−1}`; target `x_t = clip(x_{t−1} + 0.05·d_t, JOINT_TARGET_MIN, JOINT_TARGET_MAX)`; `x_0 = READY_QPOS` |
| `tcp` | site 0.145 m on the gripper (flange-to-TCP 0.1558 m in the M0 fixture) |
| `success` | `distance < 0.01 m`; `episode_length_s` 6.0 |
| `training_conditions` | sim timestep 0.01 s; command delay 0–20 ms; actuator gain DR ×[0.8, 1.2]; obs noise; joint perturbation 0.1 rad at reset; target box x[−0.65, −0.33], y[−0.33, 0.07], z[0.08, 0.40] |

The training conditions are copied into the card, so an operator can see the envelope the policy was trained in.

**To verify in task 1:**
1. The observation concatenation order in the exported graph. Fixed by the `parity.npz` test, not by assumption.
2. Whether `DeltaActions` resets `x_0` to `READY_QPOS` or to the perturbed joints at episode reset. The runner must copy
   the training behaviour exactly.
3. That `last_action` is the raw policy output, before or after clipping. Decide by reading `reaf`'s source.

### 5.3 Registry and policy cards

`models/<skill>/<version>/` is **immutable once registered**. Blobs are content-addressed: `sha256` in the card.
- `policy.onnx`, `policy_spec.json`, `parity.npz`, and `eval.json` (training-sim eval).
- **`card.toml`:**
  - identity: skill name and version, task, robot model, gripper, created date, job id, trainer git, lock hash, seeds,
    best seed;
  - the training conditions, and the intended use ("reach a point in the target box with the tool pointing down");
  - **known limits**, including tilt (median 9°, p95 23° in ai-ur5's report);
  - safety caps that the shield *adds* when this skill runs, for example `max_tcp_speed 0.15 m/s`;
  - `validation`, plus the evidence for each level (report paths).
- **Validation levels:** each is recorded with date, operator, the evidence `.rrd` and the numbers.
  - `trained`: training-sim eval exists.
  - `twin_validated`: Vision's skill runner in the twin meets the task gate (e.g. Reach ≥ 95%).
  - `shadow_validated`: N episodes in shadow on the real arm, with the targets the policy would have sent within the
    shield and the plausibility checks (§5.5).
  - `real_validated`: N supervised real episodes meet the real gate.
- **Gating:**
  - A skill runs on `sim`/`twin` from `trained` on.
  - On a **real** arm it runs in shadow from `twin_validated`, and for real only from `shadow_validated`, **and** only
    inside an approved plan (M2 rules apply to skills).
  - A card can never be edited to raise its level; levels come only from recorded validation runs.

### 5.4 `vision-policy` (ort)

- `PolicyRunner::load(dir)`:
  1. Verify the card hashes.
  2. Load `policy_spec.json`.
  3. Create an `ort` session (CPU execution provider, 1 intra-op thread, graph optimisation level 3).
  4. **Warm up** with 10 runs.
- `ObsBuilder` and `ActionDecoder` are generated from the spec, not handwritten per task. They use preallocated buffers,
  so building observations doesn't allocate.
- **Timing:** inference runs on the skill thread, not the 500 Hz control thread. A 10 Hz budget of 100 ms is generous;
  measure p99 (expected well under 1 ms for this MLP) and record it.
- **Parity:** for every row of `parity.npz`, |Rust action − PyTorch action| ≤ **1e-4**. Checked at load time against 10
  rows (refuse on failure) and in tests against all rows.

### 5.5 Skill runner (core)

- A skill runs as a **step in a plan** (`Step::Skill { arm, skill, version, params, timeout_s }`) or, on sim/twin, as a
  direct command (console or MCP).
- **Threads:**
  - **Skill thread (10 Hz):** reads the latest arm snapshot, builds the observation, runs inference, decodes the action
    into the next joint target `x_t`, and publishes `x_t` via latest-value to the arm's control thread.
  - **Arm control thread (500 Hz, unchanged):** each tick it interpolates from the current target toward `x_t` (linear
    over the 100 ms interval, capped by the shield), then station guard, then shield, then backend.
  - In training the MuJoCo position actuators track `ctrl = x_t`. On real hardware, servoJ tracks the interpolated
    stream. The difference is measured in the sim-to-real report.
- **Inputs by source:**
  - `joint_pos`/`joint_vel`: the arm snapshot (measured on real, simulated on twin).
  - `tcp_to_target`: the target comes from `params` (a point, in base frame) or from perception (M6), transformed into
    the arm's base frame.
- **Termination:** `success` (distance under the threshold for 0.5 s), `timeout` (the default is the training episode
  length), STOP, or any shield `Reject`.
- **Plausibility checks** (stop the skill): a target jump over 0.15 rad per policy step; the policy output saturated at
  ±1 on any joint for more than 1 s; the distance to target not decreasing for more than 2 s; staleness.
- **Rerun** (`skills/<arm>/<run_id>/…`):
  - the observation vector (scalars), actions, decoded targets as a ghost arm, the target marker, success distance;
  - the policy id and version in `events`.
  - The same layout as `eval_export.py` rollouts, so training-sim and Vision runs can be compared side by side.

### 5.6 Tools (registry, MCP, and later Mind)

| Tool | Effect | Input |
|---|---|---|
| `list_skills` | read | robot? → skills with versions, validation levels, intended use, limits |
| `get_skill_card` | read | `skill, version?` |
| `run_skill` | physical | `arm, skill, version?, params` (Reach: `target_position_mm`, `frame`); sim/twin: runs; real: becomes a single-step plan → approval |
| `train_skill` | read (starts a job) | `task, seeds, iterations, where` (operator confirmation in the console required for `slurm`) |
| `get_job` | read | `job_id` |

### 5.7 First investigation: tool tilt

ai-ur5's open issue: the Reach policy leaves the tool tilted (median 9°, p95 23°), even though there's a `tool_down`
reward (weight 0.2, std 0.3).

Use Vision's tools:
1. Rerun replays of eval rollouts.
2. Tilt over time.
3. Correlation with target position.
4. The reward-term breakdown per step.

Output: `docs/reports/tilt-investigation.md`, with hypotheses tested (reward weight, observation lacks orientation, action
smoothing) and a recommendation.

**Not a gate item.** It exists to prove the debugging workflow.

## 6. Work breakdown

| # | Task | Done when |
|---|---|---|
| 1 | Copy ur5lab → `trainer/` + PROVENANCE; uv env reproduces ai-ur5's Reach eval from its existing checkpoints | eval within ±1% of ai-ur5's `eval.json` |
| 2 | `export_deploy.py` + `policy_spec.json` + `parity.npz`; resolve the three "verify" items in §5.2 | spec reviewed against reaf/ur5lab source; notes in PROVENANCE |
| 3 | `vision-policy`: ort session, spec-driven obs/action, parity check | ≤ 1e-4 on all parity rows |
| 4 | `vision-registry`: store, cards, hashing, validation levels | tests: immutability, hash mismatch refusal, no level raise without evidence |
| 5 | `vision-trainer` local jobs + progress parsing + Rerun curves | 3-seed CPU job runs end to end from the CLI |
| 6 | SLURM backend (needs cluster access) | one array job trains + returns checkpoints |
| 7 | Skill runner in core + plausibility checks + tools | Reach runs on the twin from the console and MCP |
| 8 | Twin validation of Reach (3 seeds, 512 episodes each, ai-ur5 convention, twin timestep 2 ms) | gate numbers in `M5.md` |
| 9 | Shadow validation on the real arm (M3), N = 20 targets inside the target box | report with plausibility outcomes |
| 10 | Step-response measurement twin vs real (MoveJ small steps per joint) | numbers recorded (sysid follow-up) |
| 11 | Tilt investigation report | written |

## 7. Tests

- **Parity:** all `parity.npz` rows ≤ 1e-4 (Rust vs PyTorch). Plus a perturbed-input test: Rust and onnxruntime-python
  on the same inputs give identical results.
- **Spec-driven builders:** for recorded training-sim steps (from `eval_export` rollouts), Vision's `ObsBuilder` fed the
  same raw state reproduces the recorded observation within 1e-6. `ActionDecoder` reproduces the recorded `ctrl`.
  **This is the test that catches ordering and frame bugs.**
- **Registry:** immutability, hash checks, gating rules (a `trained` skill can't run in shadow on real; a
  `twin_validated` skill can't run on real outside shadow).
- **Skill runner:** termination conditions, plausibility stops, STOP mid-skill, and the shield still applies (inject a
  policy that drives toward a limit, then check `Limited`/`Reject`).
- **Job manager:** fake trainer process (scripted progress lines, crash, hang): status, logs, cancel and timeouts are
  correct.

## 8. Gate

- [ ] **Reach succeeds ≥ 95% in the twin through Vision's skill runner**: 3 seeds × 512 episodes, deterministic
      actions, ai-ur5's eval convention (success = final distance < 10 mm). `eval.json`-format output is committed.
- [ ] **Rust (`ort`) and PyTorch policies agree within 1e-4** on every parity row.
- [ ] The ObsBuilder and ActionDecoder replay test passes.
- [ ] The registry holds `reach@1` with its card and evidence. Gating is enforced by tests.
- [ ] Local training jobs run end to end from Vision, with live curves in Rerun. SLURM needs cluster access: it's
      demonstrated, or deferred with a note.
- [ ] Shadow validation report on the real arm (if M3 is done), and the step-response measurements are recorded.

## 9. Risks and spikes

| Risk | Fallback |
|---|---|
| Twin at a 2 ms timestep behaves differently from training's 10 ms | also run the twin eval with the scene's training timestep; report both; this is a sim-to-sim signal, kept as data |
| `as_onnx` export misses the normalizer or adds unsupported ops | export a custom `torch.nn.Module` wrapper (normalizer + actor mean) with `torch.onnx.export`; parity decides |
| `ort` binaries on the robot PC (Linux, glibc) | pin the ONNX Runtime version; vendor the `.so` with the release; `load-dynamic` feature |
| Cluster access delayed | train on CPU (Reach converges on CPU); SLURM later |

## 10. Open questions

- Q7 (cluster).
- Should skill versions be tied to a gripper model? Yes, by default: the card records it, and the runner refuses a
  mismatched arm.

## 11. Reused from v1

| v1 path | Use |
|---|---|
| `ai-ur5/ur5lab/**` | copied as `trainer/ur5lab` |
| `ai-ur5/scripts/train_seeds.sh` | invocation and eval conventions (the supervisor reproduces it) |
| `ai-ur5/ur5lab/eval/evaluate.py` | eval semantics and the `eval.json` format |
| `ai-ur5/logs/ur5e_reach/seed{0,1,2}/model_*.pt`, `logs/ur5e_reach/eval.json` | baseline checkpoints and numbers for task 1 |
| `ai-ur5/docs/reports/m0-ur5e-reach.md` | Reach results; tilt numbers |
| `ai-ur5/docs/PLAN.md` (M0/R1 gates) | gate conventions (3 seeds, deterministic eval) |
| `ai-ur5/docs/RUST_ROADMAP.md` | policy runner plan: `ort`, 10 Hz → 500 Hz, parity |
