#!/usr/bin/env python3
"""Validate the digital twin using the REAL vendor SDK (fx_robot.py + libMarvinSDK.so).

Run scripts/run_digital_twin.py first, then (plain python3, NOT Isaac python):
    python3 test/test_twin_with_sdk.py --ip <twin host IP>

Exercises the exact call sequence of DEMO_PYTHON/showcase_position.py plus the
PLN planned-move pipeline and the RAG gripper API — all through the unmodified
vendor stack over UDP.
"""

import argparse
import json
import math
import os
import sys
import time

# ==================== SDK_CUROBO 修改开始：SDK 验证默认定位同级 tianji_base ====================
REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO_ROOT)
from marvin.project_paths import resolve_tianji_base_root

SDK_ROOT = str(resolve_tianji_base_root())
# ==================== SDK_CUROBO 修改结束 ====================
sys.path.insert(0, SDK_ROOT)
sys.path.insert(0, os.path.join(SDK_ROOT, "SDK_PYTHON"))

parser = argparse.ArgumentParser()
parser.add_argument("--ip", required=True, help="digital twin host IP")
parser.add_argument("--skip-gripper", action="store_true")
parser.add_argument("--skip-pln", action="store_true")
args = parser.parse_args()

from fx_robot import DCSS, Marvin_Robot  # noqa: E402  (unmodified vendor SDK)

results = {}


def check(name, ok, detail=""):
    results[name] = bool(ok)
    print(f"[twin-test] CHECK {name}: {'PASS' if ok else 'FAIL'} — {detail}", flush=True)


def joints_a(sub):
    return list(sub["outputs"][0]["fb_joint_pos"])


def wait_until(pred, timeout, period=0.05):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if pred():
            return True
        time.sleep(period)
    return False


robot = Marvin_Robot()
dcss = DCSS()

# 1. connect (SDK does the VERSION handshake internally)
ok = robot.connect(args.ip)
check("connect", ok == 1, f"connect('{args.ip}') -> {ok}")
if ok != 1:
    sys.exit(2)

ret, version = robot.get_param("int", "VERSION")
check("controller_version", version == 100343, f"VERSION={version}")

# 2. state stream alive: frame_serial increments
s1 = robot.subscribe(dcss)["outputs"][0]["frame_serial"]
time.sleep(0.05)
s2 = robot.subscribe(dcss)["outputs"][0]["frame_serial"]
check("state_stream_1khz", s2 > s1 and (s2 - s1) >= 20,
      f"frame_serial {s1} -> {s2} over 50 ms (expect ~50 at 1 kHz)")

# 3. enter position mode on both arms, exactly like showcase_position.py
robot.clear_set()
robot.set_state(arm="A", state=1)
robot.set_vel_acc(arm="A", velRatio=10, AccRatio=10)
robot.send_cmd()
time.sleep(0.2)
robot.clear_set()
robot.set_state(arm="B", state=1)
robot.set_vel_acc(arm="B", velRatio=10, AccRatio=10)
robot.send_cmd()
time.sleep(0.2)
sub = robot.subscribe(dcss)
check("position_mode", sub["states"][0]["cur_state"] == 1 and sub["states"][1]["cur_state"] == 1,
      f"cur_state A={sub['states'][0]['cur_state']} B={sub['states'][1]['cur_state']}")

# 4. stream a joint command on arm A (small, safe move from current pose)
start = joints_a(robot.subscribe(dcss))
target = list(start)
target[0] += 15.0
target[3] -= 10.0
robot.clear_set()
robot.set_joint_cmd_pose(arm="A", joints=target)
robot.send_cmd()

reached = wait_until(
    lambda: max(abs(a - b) for a, b in zip(joints_a(robot.subscribe(dcss)), target)) < 0.8,
    timeout=20.0)
fb = joints_a(robot.subscribe(dcss))
err = max(abs(a - b) for a, b in zip(fb, target))
check("joint_cmd_tracks", reached, f"max err {err:.2f} deg (target J1+15, J4-10)")

# NB: the SDK returns this c_char field as raw bytes, not int
low = wait_until(lambda: robot.subscribe(dcss)["outputs"][0]["low_speed_flag"] in (1, b"\x01"),
                 timeout=5.0)
check("low_speed_flag", low, "settled flag after motion")

echo = robot.subscribe(dcss)["inputs"][0]["joint_cmd_pos"]
check("cmd_echo", max(abs(a - b) for a, b in zip(echo, target)) < 0.01,
      "commanded pose echoed in inputs[0].joint_cmd_pos")

# 5. PLN planned move back to the start pose (SDK plans locally at 50 Hz,
#    uploads the trajectory, twin plays it back)
if not args.skip_pln:
    cfg = os.path.join(SDK_ROOT, "CommonConfig", "ccs_m6_40.MvKDCfg")
    okp = robot.pln_init(cfg)
    cur = joints_a(robot.subscribe(dcss))
    okr = robot.setPln_joint(arm="A", start_joints=cur, target_joints=list(start),
                             velRatio=0.3, accRatio=0.3)
    done = wait_until(
        lambda: max(abs(a - b) for a, b in zip(joints_a(robot.subscribe(dcss)), start)) < 1.0,
        timeout=30.0)
    fb = joints_a(robot.subscribe(dcss))
    err = max(abs(a - b) for a, b in zip(fb, start))
    check("pln_joint_move", bool(okp) and bool(okr) and done,
          f"pln_init={okp} setPln={okr} back-to-start max err {err:.2f} deg")

# 6. RAG gripper through the CAN passthrough (vendor gripper API, unmodified)
if not args.skip_gripper:
    from gripper.rag_gripper_api import RAGGripper
    g = RAGGripper(robot, arm="A", dev_id=1)
    model = g.read_model()
    check("gripper_model", model is not None and model.startswith("JODELL"), f"model={model!r}")
    g.setup(torque=40, speed=100)
    g.close(wait=True, timeout=5.0)
    p_closed = g.read_position()
    g.open(wait=True, timeout=5.0)
    p_open = g.read_position()
    check("gripper_close_open",
          p_closed is not None and p_closed < 200 and p_open is not None and p_open > 9800,
          f"closed={p_closed} open={p_open} counts")

# 7. teardown like the demos
robot.clear_set()
robot.set_state(arm="A", state=0)
robot.set_state(arm="B", state=0)
robot.send_cmd()
robot.release_robot()

n_fail = sum(1 for v in results.values() if not v)
print(f"[twin-test] VERDICT: {'PASS' if n_fail == 0 else f'FAIL ({n_fail})'}", flush=True)
print(json.dumps(results, indent=2))
sys.exit(0 if n_fail == 0 else 2)
