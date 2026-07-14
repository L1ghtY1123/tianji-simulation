#!/usr/bin/env python3
"""Verification suite for the Robotiq 2F-85 grippers in assets/Marvin_M6_Robotiq_jason.usd.

Checks, with the stage as-authored (no gain overrides):
  1. Gripper payloads compose (incl. the remote Isaac 6.0 Robotiq asset from S3).
  2. Both AssemblerFixedJoints (Link7_L/R <-> gripper base_link) exist and are enabled.
  3. Everything merges into the expected single 26-DOF articulation.
  4. Grippers stay attached to the flanges while settling under gravity.
  5. finger_joint / finger_joint_0 track close (0.70 rad) and re-open (0.0) commands,
     and the physical left/right mapping matches the runner convention.
  6. The five PhysX-mimic follower joints move with each master.
  7. The gripper follows the flange rigidly when the left elbow (Joint4_L) moves.

Headless (writes JSON report + screenshots to outputs/gripper_tests/run_<ts>/):
  $ISAACSIM_PYTHON_EXE test/test_gripper.py
Watch it live (runs the same phases, then the window stays open):
  $ISAACSIM_PYTHON_EXE test/test_gripper.py --gui
For the continuous open/close demo with grasp cubes, see scripts/gripper_loop_demo.py.
"""

import argparse
import json
import math
import os
import sys
import time

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO_ROOT)

from marvin import env as menv  # noqa: E402
from marvin.gripper import CLOSE as DEFAULT_CLOSE, FOLLOWER_JOINTS, MASTER_JOINT  # noqa: E402
from marvin.utils import rel_drift, relative_pose  # noqa: E402

parser = argparse.ArgumentParser()
parser.add_argument("--usd", default=menv.DEFAULT_USD)
parser.add_argument("--gui", action="store_true", help="run with the GUI; window stays open after the test")
parser.add_argument("--out", default=None, help="output directory (default: outputs/gripper_tests/run_<ts>)")
parser.add_argument("--close-rad", type=float, default=DEFAULT_CLOSE)
args = parser.parse_args()

OUT_DIR = args.out or os.path.join(REPO_ROOT, "outputs", "gripper_tests", time.strftime("run_%Y%m%d_%H%M%S"))
os.makedirs(OUT_DIR, exist_ok=True)

menv.launch(headless=not args.gui)

import numpy as np  # noqa: E402
from pxr import UsdPhysics  # noqa: E402

from marvin.robot import EXPECTED_NUM_DOF, MarvinM6  # noqa: E402

results = {"usd": args.usd, "checks": {}, "detail": {}}


def log(msg):
    print(f"[gripper-test] {msg}", flush=True)


def check(name, ok, detail=""):
    results["checks"][name] = {"pass": bool(ok), "detail": str(detail)}
    log(f"CHECK {name}: {'PASS' if ok else 'FAIL'} — {detail}")


# ---------------------------------------------------------------- Phase A: load + audit
log(f"opening stage: {args.usd}")
sim = menv.MarvinEnv(usd_path=args.usd)
robot = MarvinM6(sim)
stage = sim.stage

art_roots = [str(p.GetPath()) for p in stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
joint_paths = [str(p.GetPath()) for p in stage.Traverse() if p.IsA(UsdPhysics.Joint)]
log(f"articulation roots: {art_roots}")
results["detail"]["articulation_roots"] = art_roots
results["detail"]["joint_count"] = len(joint_paths)

for side in ("left", "right"):
    grip = getattr(robot, f"{side}_gripper")
    master_path = f"{grip.root_path}/Joints/{MASTER_JOINT}"
    master = stage.GetPrimAtPath(master_path)
    composed = master.IsValid() and master.IsA(UsdPhysics.RevoluteJoint)
    stiffness = master.GetAttribute("drive:angular:physics:stiffness").Get() if composed else None
    check(f"{side}_gripper_payload_composed", composed and stiffness is not None,
          f"{master_path} valid={composed} drive_stiffness={stiffness}")

    aj_path = f"{grip.base_path}/AssemblerFixedJoint"
    aj = stage.GetPrimAtPath(aj_path)
    aj_ok = aj.IsValid() and aj.IsA(UsdPhysics.FixedJoint)
    if aj_ok:
        j = UsdPhysics.Joint(aj)
        b0 = [str(t) for t in j.GetBody0Rel().GetTargets()]
        b1 = [str(t) for t in j.GetBody1Rel().GetTargets()]
        enabled = aj.GetAttribute("physics:jointEnabled").Get()
        aj_ok = b0 == [grip.flange_path] and b1 == [grip.base_path] and enabled is not False
        detail = f"body0={b0} body1={b1} enabled={enabled}"
    else:
        detail = f"{aj_path} missing"
    check(f"{side}_attach_joint", aj_ok, detail)

    mimic_count = 0
    for f in FOLLOWER_JOINTS:
        prim = stage.GetPrimAtPath(f"{grip.root_path}/Joints/{f}")
        if prim.IsValid() and any("MimicJointAPI" in s for s in prim.GetAppliedSchemas()):
            mimic_count += 1
    check(f"{side}_mimic_apis", mimic_count == len(FOLLOWER_JOINTS),
          f"{mimic_count}/{len(FOLLOWER_JOINTS)} followers carry PhysxMimicJointAPI")

# ---------------------------------------------------------------- Phase B: physics init
sim.reset()
robot.initialize()
log(f"dof_names={robot.dof_names}")
results["detail"]["dof_names"] = robot.dof_names
check("single_articulation_26dof",
      robot.articulation.num_dof == EXPECTED_NUM_DOF
      and robot.left_gripper.master in robot.dof_names
      and robot.right_gripper.master in robot.dof_names,
      f"num_dof={robot.articulation.num_dof}, left master={robot.left_gripper.master}, "
      f"right master={robot.right_gripper.master}")


def flange_rel(side):
    grip = getattr(robot, f"{side}_gripper")
    return relative_pose(robot.body_world_pose(grip.flange_path), robot.body_world_pose(grip.base_path))


def knuckle_rel(side):
    grip = getattr(robot, f"{side}_gripper")
    return relative_pose(robot.body_world_pose(grip.base_path), robot.body_world_pose(grip.knuckle_path))


def snapshot_phase(tag):
    sim.set_camera([2.6, 0.0, 1.7], [0.0, 0.0, 1.0])
    sim.capture(os.path.join(OUT_DIR, f"{tag}_wide.png"))
    sim.set_camera([0.75, 0.45, 1.45], [0.0, 0.95, 1.05])
    sim.capture(os.path.join(OUT_DIR, f"{tag}_left.png"))
    sim.set_camera([0.75, -0.45, 1.45], [0.0, -0.95, 1.05])
    sim.capture(os.path.join(OUT_DIR, f"{tag}_right.png"))


# ---------------------------------------------------------------- Phase C: settle
z0 = {s: float(robot.body_world_pose(getattr(robot, f"{s}_gripper").base_path)[0][2]) for s in ("left", "right")}
rel0 = {s: flange_rel(s) for s in ("left", "right")}
for _ in range(120):
    sim.step(render=False)
for side in ("left", "right"):
    z1 = float(robot.body_world_pose(getattr(robot, f"{side}_gripper").base_path)[0][2])
    dtr, drot = rel_drift(rel0[side], flange_rel(side))
    results["detail"][f"{side}_settle"] = {"z_drop_m": z0[side] - z1, "rel_drift_m": dtr, "rel_drift_deg": drot}
    check(f"{side}_stays_attached_settle", abs(z0[side] - z1) < 0.01 and dtr < 0.005 and drot < 2.0,
          f"z_drop={z0[side] - z1:+.4f} m, drift={dtr * 1000:.2f} mm / {drot:.2f} deg over 2 s")
snapshot_phase("1_settled")

# ---------------------------------------------------------------- Phase D/E: close then open
CLOSE = args.close_rad
side_of_master = {}
for side in ("left", "right"):
    grip = getattr(robot, f"{side}_gripper")
    knuckle_ref = {s: knuckle_rel(s) for s in ("left", "right")}
    grip.close(CLOSE)

    # which physical gripper moved? (pose-derived, independent of PhysX naming)
    deltas = {s: math.radians(rel_drift(knuckle_ref[s], knuckle_rel(s))[1]) for s in ("left", "right")}
    moved = max(deltas, key=lambda s: deltas[s])
    side_of_master[grip.master] = moved if deltas[moved] > 0.15 else None
    state = {grip.master: grip.position, **grip.follower_positions()}
    results["detail"][f"closed_state_rad[{grip.master}]"] = state
    results["detail"][f"knuckle_motion_rad[{grip.master}]"] = deltas

    err = abs(grip.position - CLOSE)
    check(f"{side}_close_tracks", err < 0.05,
          f"{grip.master}={grip.position:.3f} rad (target {CLOSE}), err={err:.3f} rad; "
          f"physical knuckle motion: left={deltas['left']:.3f} right={deltas['right']:.3f} rad")
    weak = {n: round(v, 3) for n, v in grip.follower_positions().items() if abs(v) < 0.5 * abs(grip.position)}
    check(f"{side}_mimic_followers_move", not weak,
          f"followers(rad)={ {n: round(v, 3) for n, v in grip.follower_positions().items()} }"
          + (f" WEAK={weak}" if weak else ""))
snapshot_phase("2_closed")

check("dof_side_mapping",
      side_of_master == {robot.left_gripper.master: "left", robot.right_gripper.master: "right"},
      f"{side_of_master} (convention: finger_joint=left, finger_joint_0=right)")

for side in ("left", "right"):
    grip = getattr(robot, f"{side}_gripper")
    pos = grip.open()
    results["detail"][f"reopened_state_rad[{grip.master}]"] = pos
    check(f"{side}_reopens", abs(pos) < 0.05, f"{grip.master}={pos:.3f} rad (target 0.0)")
snapshot_phase("3_reopened")

# ---------------------------------------------------------------- Phase F: arm-follow
try:
    flange = robot.left_gripper.flange_path
    p0 = np.array(robot.body_world_pose(flange)[0], dtype=float)
    rel_before = flange_rel("left")
    elbow = robot.ramp_joint("Joint4_L", -0.5, seconds=1.0, hold_steps=240)
    p1 = np.array(robot.body_world_pose(flange)[0], dtype=float)
    moved = float(np.linalg.norm(p1 - p0))
    dtr, drot = rel_drift(rel_before, flange_rel("left"))
    results["detail"]["arm_follow"] = {"flange_moved_m": moved, "rel_drift_m": dtr,
                                       "rel_drift_deg": drot, "elbow_rad": elbow}
    check("left_gripper_follows_arm", moved > 0.03 and dtr < 0.005 and drot < 2.0,
          f"elbow={elbow:.3f} rad, flange moved {moved * 100:.1f} cm, "
          f"gripper drift {dtr * 1000:.2f} mm / {drot:.2f} deg")
except Exception as exc:
    check("left_gripper_follows_arm", False, f"exception: {exc}")
snapshot_phase("4_arm_moved")

# ---------------------------------------------------------------- verdict
n_fail = sum(1 for c in results["checks"].values() if not c["pass"])
results["verdict"] = "PASS" if n_fail == 0 else f"FAIL ({n_fail} checks failed)"
with open(os.path.join(OUT_DIR, "report.json"), "w") as f:
    json.dump(results, f, indent=2)
log(f"report: {os.path.join(OUT_DIR, 'report.json')}")
log(f"GRIPPER_TEST_VERDICT: {results['verdict']}")

if args.gui:
    log("test done — GUI stays open (Ctrl+C to quit)")
    while sim.is_running():
        sim.step(render=True)

sim.close()
sys.exit(0 if n_fail == 0 else 2)
