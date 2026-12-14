"""Records UR joint/pose pairs from MuJoCo Menagerie for the ur-kinematics tests.

The Rust tests check forward kinematics against these (flange and TCP poses in the robot base frame) and IK against
the recorded joints, so Vision's kinematics and the simulator agree on what a joint vector means.

Adapted from ai-ur5's `scripts/export_kinematics_fixtures.py` (see ../PROVENANCE.md). It needs only `mujoco` and
`numpy`, and reads Menagerie from a local checkout at the pinned commit. Run once, by hand; the output is committed:

    ~/Work/ai-ur5/.venv/bin/python -I -B crates/ur-kinematics/tools/export_mujoco_fixture.py \
        --arm ur10e --menagerie .local/menagerie

The UR10e's flange: Menagerie's `universal_robots_ur10e` puts `attachment_site` 0.100 m past wrist 3, the UR5e's
value. The URDF it was converted from (ros-industrial `ur_e_description`, kinetic-devel) has `wrist_3_length = 0.117`,
its wrist-3 mesh ends at 0.1168 m, and UR's DH d6 is 0.11655 m. So for the UR10e this script adds its own `flange`
site at 0.117 m, with `attachment_site`'s orientation, and records both.
"""

import argparse
import json
import math
import subprocess
from pathlib import Path

import mujoco
import numpy as np

MENAGERIE_COMMIT = "370c43965323c0944b433b202aac5058b5f907a9"

# Arm joints in the order the real arm reports them (RTDE actual_q): base, shoulder, elbow, wrist 1, wrist 2, wrist 3.
JOINTS = (
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
)

# Where each arm's flange site goes, in `wrist_3_link`: None keeps Menagerie's `attachment_site`.
FLANGE_POS = {
    "ur5e": None,
    "ur10e": (0.0, 0.117, 0.0),
}

# The test tool: offset *and* tilted, so `Kinematics::with_tool` is checked too. The same tool as `properties.rs`:
# translation in the flange frame (m) and rotation vector (rad).
TOOL_P = (0.01, -0.02, 0.1558)
TOOL_ROTVEC = (0.1, -0.2, -math.pi / 2)

# Ready pose: elbow up, tool pointing down (ai-ur5's READY_QPOS).
READY_QPOS = (0.0, -math.pi / 2, math.pi / 2, -math.pi / 2, -math.pi / 2, 0.0)

_FIXTURES = Path(__file__).resolve().parents[1] / "tests/fixtures"


def _checkout_commit(menagerie: Path) -> str:
  """The checkout's commit, after refusing one that isn't the pinned commit or has local changes."""
  def git(*args: str) -> str:
    return subprocess.run(["git", "-C", str(menagerie), *args], check=True, capture_output=True, text=True).stdout
  head = git("rev-parse", "HEAD").strip()
  if head != MENAGERIE_COMMIT:
    raise SystemExit(f"{menagerie} is at {head}, not the pinned Menagerie commit {MENAGERIE_COMMIT}.")
  if git("status", "--porcelain").strip():
    raise SystemExit(f"{menagerie} has local changes; the fixture must come from the pinned files.")
  return head


def _normalized(q) -> np.ndarray:
  q = np.asarray(q, dtype=float)
  return q / np.linalg.norm(q)


def _tool_quat() -> np.ndarray:
  r = np.array(TOOL_ROTVEC)
  angle = float(np.linalg.norm(r))
  quat = np.zeros(4)
  mujoco.mju_axisAngle2Quat(quat, r / angle, angle)
  return quat


def _scene(menagerie: Path, arm: str) -> mujoco.MjModel:
  """The Menagerie arm with a `flange` site and a `tcp` site (flange times the test tool) on `wrist_3_link`."""
  spec = mujoco.MjSpec.from_file(str(menagerie / f"universal_robots_{arm}/{arm}.xml"))
  wrist3 = spec.body("wrist_3_link")
  attachment = spec.site("attachment_site")
  flange_quat = _normalized(attachment.quat)
  flange_pos = np.array(FLANGE_POS[arm] if FLANGE_POS[arm] is not None else attachment.pos, dtype=float)
  wrist3.add_site(name="flange", pos=flange_pos, quat=flange_quat)

  tcp_pos = np.zeros(3)
  mujoco.mju_rotVecQuat(tcp_pos, np.array(TOOL_P), flange_quat)
  tcp_quat = np.zeros(4)
  mujoco.mju_mulQuat(tcp_quat, flange_quat, _tool_quat())
  wrist3.add_site(name="tcp", pos=flange_pos + tcp_pos, quat=tcp_quat)
  return spec.compile()


def _pose(data: mujoco.MjData, site: str) -> dict:
  return {
      "p": data.site(site).xpos.tolist(),
      # Row-major rotation matrix: R[i][j] is component i of the site's axis j, in the base frame.
      "R": data.site(site).xmat.reshape(3, 3).tolist(),
  }


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
  parser.add_argument("--arm", choices=sorted(FLANGE_POS), required=True)
  parser.add_argument("--menagerie", type=Path, required=True, help="Menagerie checkout at the pinned commit")
  parser.add_argument("--n", type=int, default=128, help="random configurations to record")
  parser.add_argument("--seed", type=int, default=0)
  parser.add_argument("--out", type=Path, help="default: tests/fixtures/mujoco_<arm>_fk.json")
  args = parser.parse_args()
  out = args.out or _FIXTURES / f"mujoco_{args.arm}_fk.json"

  commit = _checkout_commit(args.menagerie)
  model = _scene(args.menagerie, args.arm)
  data = mujoco.MjData(model)
  lo = np.array([model.joint(j).range[0] for j in JOINTS])
  hi = np.array([model.joint(j).range[1] for j in JOINTS])
  rng = np.random.default_rng(args.seed)

  def record(q) -> dict:
    for j, v in zip(JOINTS, q):
      data.joint(j).qpos = v
    mujoco.mj_kinematics(model, data)
    return {
        "q": [float(v) for v in q],
        "flange": _pose(data, "flange"),
        "tcp": _pose(data, "tcp"),
        "attachment_site": _pose(data, "attachment_site"),
    }

  # Named poses first, then uniform samples over the model's full joint ranges (+-2 pi, elbow +-pi).
  samples = [record(READY_QPOS), record([0.0] * 6)]
  samples += [record(rng.uniform(lo, hi)) for _ in range(args.n)]

  # The TCP in the flange frame: constant, so it is the Rust model's tool transform.
  flange, tcp = samples[0]["flange"], samples[0]["tcp"]
  rf, rt = np.array(flange["R"]), np.array(tcp["R"])
  tool = {
      "p": (rf.T @ (np.array(tcp["p"]) - np.array(flange["p"]))).tolist(),
      "R": (rf.T @ rt).tolist(),
  }

  pos = FLANGE_POS[args.arm]
  fixture = {
      "description": (
          f"{args.arm.upper()} site poses from MuJoCo Menagerie. Poses are in the robot base frame (MuJoCo's world); "
          "R is row-major. q is in RTDE joint order. `tcp` is a test tool on the flange; `attachment_site` is "
          "Menagerie's own site."
      ),
      "generator": f"crates/ur-kinematics/tools/export_mujoco_fixture.py --arm {args.arm} --seed {args.seed}",
      "arm": args.arm,
      "mujoco_version": mujoco.__version__,
      "menagerie_commit": commit,
      "seed": args.seed,
      "joint_range": [lo.tolist(), hi.tolist()],
      "flange_site": (
          "Menagerie's attachment_site." if pos is None else
          f"Added at {list(pos)} in wrist_3_link with attachment_site's orientation: the URDF Menagerie was converted "
          "from has wrist_3_length 0.117, where Menagerie's attachment_site is at 0.100."
      ),
      "tool": tool,
      "samples": samples,
  }
  out.parent.mkdir(parents=True, exist_ok=True)
  # One sample per line keeps the file small and its diffs readable.
  samples_json = ",\n  ".join(json.dumps(s, separators=(",", ":")) for s in fixture.pop("samples"))
  head = json.dumps(fixture, indent=1)[:-2]
  out.write_text(f'{head},\n "samples": [\n  {samples_json}\n ]\n}}\n')
  print(f"wrote {len(samples)} samples to {out}")
  print(f"tcp in flange: p={np.round(tool['p'], 6).tolist()}")


if __name__ == "__main__":
  main()
