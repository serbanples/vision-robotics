# 0001: Rust and Python training split

**Status:** accepted 2026-12-03
**Related:** [VISION.md](../VISION.md) (decisions: language), [M5 plan](../milestones/M5-trainer-and-skills.md),
[M4 plan](../milestones/M4-physics-twin.md)

## Context

- Vision is written in Rust. Its core is the only process that commands an arm, and it runs a 500 Hz control loop on
  the robot PC (invariant 1).
- Vision trains a model per task. ai-ur5 already does this in Python, on MuJoCo Playground, MuJoCo Warp and rsl_rl:
  its Reach skill reaches 100% success over 3 seeds. Its environment pins MuJoCo 4.0.1, Playground 1.0.1, rsl-rl 5.4.2
  and torch 2.13. These are Python libraries.
- Training runs on the dev Mac's CPU, or on the university's H100s through SLURM.
- ai-ur5's plan already runs trained policies from Rust: an ONNX graph at 10 Hz, interpolated to 500 Hz servo
  targets, with a parity rule (Rust and PyTorch agree within 1e-4 on recorded streams).
- In megatron, robot control was Python (`python_urtde`).

## Options

**(a) All Rust, training included.** Rewrite the trainer on a Rust ML stack (such as burn or candle) with MuJoCo
bindings.
- For: one language and one toolchain.
- Against: Playground, MuJoCo Warp and rsl_rl would all be rewritten, GPU-batched simulation included. ai-ur5's
  results would not carry over and would have to be earned again.

**(b) Python training as a worker that Rust supervises.** A `trainer/` Python project, run by a Rust job manager as a
separate process. The two sides meet only through files: an ONNX policy, `policy_spec.json` (exactly what it
observes and outputs) and a parity fixture. Rust runs the policy with `ort`.
- For: keeps ai-ur5's trained and evaluated pipeline and its exact pins. The trainer runs the same way on the Mac and
  on the cluster. A trainer crash cannot affect the core. The robot PC stays a Rust-only machine.
- Against: two toolchains (cargo and uv). The file contract between them must be tested.

**(c) Python on the robot too,** as megatron's `python_urtde` did.
- For: no export step.
- Against: the control loop's timing would depend on a Python process, and the shield and invariants would have to
  exist in two languages, or the process that commands the arms would be Python.

**(d) Python embedded in the Rust core** with `pyo3`.
- For: one process.
- Against: a Python interpreter would run inside the process that commands the arms, so a trainer crash or a memory
  blow-up takes the core down. And cluster training doesn't run where the core runs anyway.

## Decision

**(b).** Training stays in Python, as a worker that Rust supervises. The robot PC never runs Python. This keeps the
proven pipeline and its results, and keeps everything that touches an arm in one Rust binary, behind one shield.

## Consequences

- `trainer/` is a uv project that copies ai-ur5's `ur5lab` and its lock file. Any change to the pins is recorded (M5).
- A Rust job manager starts training runs locally or on SLURM, reads their progress as JSON lines, and records the
  trainer's git hash and lock hash with each job (M5).
- A trained skill crosses into Rust only as `policy.onnx` + `policy_spec.json` + `parity.npz`. Rust (`ort`) and
  PyTorch must agree within 1e-4 on every parity row; this is an M5 gate.
- The physics twin uses MuJoCo 4.0.1, the trainer's version, and loads the trainer's exported scene (M4).
- `cargo xtask check` covers the Rust side only. How the trainer's Python tests are run is left to M5's plan.
- **Reopen if** the Python-only pieces (Playground, MuJoCo Warp, rsl_rl) gain usable Rust equivalents, or a policy
  can't be expressed in the ONNX contract.
