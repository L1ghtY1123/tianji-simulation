#!/usr/bin/env python3
"""Continuous gripper demo: a floating cube at each gripper's grasp frame,
both grippers open/close in a loop.

Each cycle the cubes are teleported back to the grasp frames (releasing a
gravity-free cube gives it a push it never recovers from), then both masters
ramp closed, hold, and reopen. A finger stalling short of the close target
means it is squeezing the cube — a real grasp.

Watch it live (loops until you close the window / Ctrl+C):
  $ISAACSIM_PYTHON_EXE scripts/gripper_loop_demo.py --gui
Headless smoke run (default 5 cycles, screenshots of cycle 1):
  $ISAACSIM_PYTHON_EXE scripts/gripper_loop_demo.py
"""

import argparse
import os
import sys
import time

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO_ROOT)

from marvin import env as menv  # noqa: E402
from marvin.gripper import CLOSE as DEFAULT_CLOSE  # noqa: E402

parser = argparse.ArgumentParser()
parser.add_argument("--usd", default=menv.DEFAULT_USD)
parser.add_argument("--gui", action="store_true", help="run with the GUI (infinite loop by default)")
parser.add_argument("--cycles", type=int, default=0, help="open/close cycles (0 = infinite in GUI, 5 headless)")
parser.add_argument("--cube-size", type=float, default=0.03, help="cube edge length in meters")
parser.add_argument("--close-rad", type=float, default=DEFAULT_CLOSE)
parser.add_argument("--out", default=None, help="screenshot directory (default: outputs/gripper_tests/loop_<ts>)")
args = parser.parse_args()

OUT_DIR = args.out or os.path.join(REPO_ROOT, "outputs", "gripper_tests", time.strftime("loop_%Y%m%d_%H%M%S"))

menv.launch(headless=not args.gui)

import numpy as np  # noqa: E402

from marvin.robot import MarvinM6  # noqa: E402


def log(msg):
    print(f"[gripper-demo] {msg}", flush=True)


render = args.gui
cycles_limit = args.cycles if args.cycles > 0 else (0 if args.gui else 5)

sim = menv.MarvinEnv(usd_path=args.usd)
robot = MarvinM6(sim)
sim.reset()
robot.initialize()

# spawn a floating cube at each grasp frame while the sim is stopped, then re-init
sim.stop()
colors = {"left": (0.9, 0.1, 0.1), "right": (0.1, 0.3, 0.9)}
cubes = {}
for side in ("left", "right"):
    grip = getattr(robot, f"{side}_gripper")
    try:
        pos = grip.grasp_frame_world_pos()
    except ValueError as exc:
        log(f"WARNING: no cube for {side} gripper: {exc}")
        continue
    cube = sim.add_floating_cube(f"/World/GraspCube_{side}", pos, size=args.cube_size, color=colors[side])
    cubes[side] = (cube, pos)
    log(f"{side}: floating {args.cube_size * 100:.0f} cm cube spawned at grasp frame {np.round(pos, 3)}")
sim.reset()
robot.initialize()
for cube, _ in cubes.values():
    cube.initialize(sim.sim_view)
for _ in range(60):
    sim.step(render=render)


def snapshot_phase(tag):
    os.makedirs(OUT_DIR, exist_ok=True)
    sim.set_camera([0.75, 0.45, 1.45], [0.0, 0.95, 1.05])
    sim.capture(os.path.join(OUT_DIR, f"{tag}_left.png"))
    sim.set_camera([0.75, -0.45, 1.45], [0.0, -0.95, 1.05])
    sim.capture(os.path.join(OUT_DIR, f"{tag}_right.png"))


masters = [robot.left_gripper.master, robot.right_gripper.master]
snapshot_phase("0_spawned")
log("open/close loop started (%s)" % ("infinite — close the window or Ctrl+C to stop"
                                      if not cycles_limit else f"{cycles_limit} cycles"))
cycle = 0
while sim.is_running():
    for side, (cube, p0) in cubes.items():
        cube.set_world_pose(position=p0, orientation=np.array([1.0, 0.0, 0.0, 0.0]))
        cube.set_linear_velocity(np.zeros(3))
        cube.set_angular_velocity(np.zeros(3))

    robot.ramp_joints(masters, args.close_rad, render=render)
    report = []
    for side in ("left", "right"):
        grip = getattr(robot, f"{side}_gripper")
        grasping = " (stalled on cube => grasping)" if grip.is_grasping(args.close_rad) else ""
        report.append(f"{grip.master}={grip.position:.2f} rad{grasping}")
    for side, (cube, p0) in cubes.items():
        drift = float(np.linalg.norm(np.array(cube.get_world_pose()[0], dtype=float) - p0))
        report.append(f"{side}_cube_drift={drift * 100:.1f} cm")
    cycle += 1
    log(f"cycle {cycle} closed: " + ", ".join(report))
    if cycle == 1:
        snapshot_phase("1_closed")

    robot.ramp_joints(masters, 0.0, render=render)
    if cycle == 1:
        snapshot_phase("2_reopened")
    if cycles_limit and cycle >= cycles_limit:
        log(f"done: {cycle} cycles")
        break

sim.close()
