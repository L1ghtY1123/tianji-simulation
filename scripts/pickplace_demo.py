#!/usr/bin/env python3
"""Scripted pick-and-place in the MuJoCo `pickplace` scene, planned with the
REAL vendor kinematics (fx_kine.movLA — the exact planner behind marvin_web's
jog / tracker / cartesian planning). Left arm picks its cube off the table,
lifts it, carries it sideways and sets it back down.

    .venv-mj/bin/python scripts/pickplace_demo.py            # headless + screenshots
    .venv-mj/bin/python scripts/pickplace_demo.py --gui      # watch it live

Needs ~/tianji_base next door (SDK_PYTHON/libKine.so + CommonConfig/*.MvKDCfg).
"""

import argparse
import os
import sys
import time

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO_ROOT)
# ==================== SDK_CUROBO 修改开始：演示程序默认定位同级 tianji_base ====================
from marvin.project_paths import resolve_tianji_base_root

TIANJI_BASE = str(resolve_tianji_base_root())
# ==================== SDK_CUROBO 修改结束 ====================
sys.path.insert(0, os.path.join(TIANJI_BASE, "SDK_PYTHON"))

import numpy as np  # noqa: E402

parser = argparse.ArgumentParser()
parser.add_argument("--gui", action="store_true")
parser.add_argument("--cfg", default=os.path.join(TIANJI_BASE, "CommonConfig", "ccs_m6_40.MvKDCfg"))
parser.add_argument("--out", default=None, help="screenshot dir (headless)")
args = parser.parse_args()

import mujoco  # noqa: E402

from marvin import scenes  # noqa: E402
# ========================================
# MODIFICATION START: drive arm motors through the production torque PD
# ========================================
from marvin.twin.controller import trajectory_velocity_deg_s  # noqa: E402
from marvin.twin.mujoco_bridge import (  # noqa: E402
    ARM_JOINTS,
    ARM_KD,
    ARM_KP,
    GRIPPER_CLOSED_RAD,
    build_marvin_model,
)
from marvin.twin.pd_control import joint_pd_torque  # noqa: E402
# ========================================
# MODIFICATION END: drive arm motors through the production torque PD
# ========================================

# 操作/manip preset (tianji_base presets.json): arms forward, gripper ~60° down.
# The grasp orientation (vertical top-down pinch) is built analytically below
# and movLA interpolates to it — same as dragging the console's tracker.
Q_START = [-83.0, -78.4, 83.1, -129.5, -85.3, 12.6, -14.8]

# URDF fixed chain Link_Base -> Joint_Stand -> Joint0_L: T_world_baseA
# (identical to marvin_web's constants: origin (0, +0.037, 1.121), Rx(-90 deg))
T_WORLD_BASE_A = np.array([[1, 0, 0, 0.000],
                           [0, 0, 1, 0.037],
                           [0, -1, 0, 1.121],
                           [0, 0, 0, 1.0]])
EE_LEN_MM = 185.0            # flange -> fingertip along tool +Z (ee_offset.json)
FREQ_HZ = 50                 # movLA waypoint rate marvin_web uses


def log(msg):
    print(f"[pickplace] {msg}", flush=True)


# ---------------------------------------------------------------- kinematics
from fx_kine import Marvin_Kine  # noqa: E402

kine = Marvin_Kine()
kine.log_switch(0)
cfg = kine.load_config(0, args.cfg)             # arm A = 0
kine.initial_kine(cfg["TYPE"][0], cfg["DH"][0], cfg["PNVA"][0], cfg["BD"][0])
J_UPPER = np.array([row[0] for row in cfg["PNVA"][0]])
J_LOWER = np.array([row[1] for row in cfg["PNVA"][0]])


def flange_world(q_deg):
    """4x4 world pose (meters) of the arm-A flange (TCP_Link) at q."""
    T = np.array(kine.fk(list(q_deg)))
    T[:3, 3] /= 1000.0
    return T_WORLD_BASE_A @ T


def flange_target_for_fingertip(p_world, R_base):
    """Base-frame flange xyzabc (mm/deg) putting the FINGERTIP at world point
    p_world with flange orientation R_base (base frame, from a reference fk)."""
    T = np.eye(4)
    T[:3, :3] = R_base
    T[:3, 3] = (np.linalg.inv(T_WORLD_BASE_A) @ np.append(p_world, 1.0))[:3] * 1000.0
    T[:3, 3] -= EE_LEN_MM * R_base[:, 2]        # back off from fingertip to flange
    return kine.mat4x4_to_xyzabc([list(r) for r in T])


# ------------------------------------------------------------------- the sim
model, acts = build_marvin_model(scene="pickplace")
data = mujoco.MjData(model)
adr = {model.joint(i).name: int(model.joint(i).qposadr[0])
       for i in range(model.njnt) if model.joint(i).name}
# ========================================
# MODIFICATION START: cache torque-PD state for the 1 kHz arm loop
# ========================================
vadr = {
    model.joint(i).name: int(model.joint(i).dofadr[0])
    for i in range(model.njnt)
    if model.joint(i).name
}
arm_act = [acts[n] for n in ARM_JOINTS[0]]
arm_q = [adr[n] for n in ARM_JOINTS[0]]
arm_v = [vadr[n] for n in ARM_JOINTS[0]]
arm_torque_limits = model.actuator_forcerange[arm_act, 1].copy()
CONTROL_DT = float(model.opt.timestep)
STEPS_PER_WP = int(round(1.0 / FREQ_HZ / CONTROL_DT))
_arm_q_des_rad = np.zeros(7)
_arm_qd_des_rad_s = np.zeros(7)
# ========================================
# MODIFICATION END: cache torque-PD state for the 1 kHz arm loop
# ========================================
grip_act = acts["gripL_finger_joint"]

viewer = None
if args.gui:
    import mujoco.viewer
    viewer = mujoco.viewer.launch_passive(model, data)

OUT = args.out or os.path.join(REPO_ROOT, "outputs", time.strftime("pickplace_%Y%m%d_%H%M%S"))
_shot_n = [0]


def snapshot(tag):
    if args.gui:
        return
    os.makedirs(OUT, exist_ok=True)
    r = mujoco.Renderer(model, height=720, width=1080)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [0.45, 0.1, 1.0]
    cam.distance, cam.azimuth, cam.elevation = 1.5, 160, -14
    mujoco.mj_forward(model, data)
    r.update_scene(data, camera=cam)
    import PIL.Image
    PIL.Image.fromarray(r.render()).save(os.path.join(OUT, f"{_shot_n[0]}_{tag}.png"))
    _shot_n[0] += 1


# ========================================
# MODIFICATION START: apply standard torque PD on every MuJoCo step
# ========================================
def set_arm_reference(q_deg, qd_deg_s=None):
    global _arm_q_des_rad, _arm_qd_des_rad_s
    _arm_q_des_rad = np.radians(np.asarray(q_deg, dtype=float))
    if qd_deg_s is None:
        _arm_qd_des_rad_s = np.zeros(7)
    else:
        _arm_qd_des_rad_s = np.radians(np.asarray(qd_deg_s, dtype=float))


def seconds_to_steps(seconds):
    return max(1, int(round(float(seconds) / CONTROL_DT)))


def sim_steps(n):
    for _ in range(n):
        data.ctrl[arm_act] = joint_pd_torque(
            q_des_rad=_arm_q_des_rad,
            qd_des_rad_s=_arm_qd_des_rad_s,
            q_rad=data.qpos[arm_q],
            qd_rad_s=data.qvel[arm_v],
            kp=ARM_KP,
            kd=ARM_KD,
            torque_limit=arm_torque_limits,
        )
        mujoco.mj_step(model, data)
        if viewer is not None:
            if not viewer.is_running():
                sys.exit(0)
            viewer.sync()
            time.sleep(CONTROL_DT)
# ========================================
# MODIFICATION END: apply standard torque PD on every MuJoCo step
# ========================================


def cur_q():
    return [np.degrees(data.qpos[adr[n]]) for n in ARM_JOINTS[0]]


def goto_joints(q_deg, seconds=2.0):
    """Linear joint-space ramp of the servo targets (settling motion)."""
    q0, q1 = np.array(cur_q()), np.array(q_deg)
    # ========================================
    # MODIFICATION START: update references while the torque loop remains high-rate
    # ========================================
    n = seconds_to_steps(seconds)
    qd_deg_s = (q1 - q0) / max(float(seconds), CONTROL_DT)
    for k in range(n):
        set_arm_reference(q0 + (q1 - q0) * (k + 1) / n, qd_deg_s)
        sim_steps(1)
    set_arm_reference(q1)
    sim_steps(seconds_to_steps(0.5))
    # ========================================
    # MODIFICATION END: update references while the torque loop remains high-rate
    # ========================================


def plan_to_fingertip(p_world, R_base, vel_mm_s=80.0, acc=400.0, label=""):
    """movLA line from the current flange pose to the target, executed at 50 Hz."""
    q_now = cur_q()
    T_now = np.array(kine.fk(list(q_now)))
    start = kine.mat4x4_to_xyzabc([list(r) for r in T_now])
    end = flange_target_for_fingertip(p_world, R_base)
    res = kine.movLA(list(start), list(end), list(q_now), vel_mm_s, acc, FREQ_HZ)
    if not res or res[0] is None or len(res[0]) == 0:
        raise RuntimeError(f"movLA failed for {label} (joint limits?)")
    points, pset = res
    # the planner sometimes accepts wrapped solutions (e.g. J5=-269°) that the
    # SDK's own PNVA limits forbid and a real/sim joint can't reach — reject
    wps = np.array([wp[:7] for wp in points])
    if (wps > J_UPPER).any() or (wps < J_LOWER).any():
        kine.destroy_point_set(pset)
        j = int(np.argmax((wps > J_UPPER).any(0) | (wps < J_LOWER).any(0)))
        raise RuntimeError(f"movLA {label}: waypoint exceeds J{j+1} limit "
                           f"[{J_LOWER[j]:.0f},{J_UPPER[j]:.0f}]")
    # ========================================
    # MODIFICATION START: execute original 50 Hz MOVLA points through torque PD
    # ========================================
    for point_index, wp in enumerate(points):
        set_arm_reference(
            wp[:7],
            trajectory_velocity_deg_s(wps, point_index, sample_dt_s=1.0 / FREQ_HZ),
        )
        sim_steps(STEPS_PER_WP)
    kine.destroy_point_set(pset)
    set_arm_reference(wps[-1])
    sim_steps(seconds_to_steps(0.6))
    # ========================================
    # MODIFICATION END: execute original 50 Hz MOVLA points through torque PD
    # ========================================
    F = np.array(kine.fk(list(cur_q())))
    tip = (T_WORLD_BASE_A @ np.append((F[:3, 3] + EE_LEN_MM * F[:3, 2]) / 1000.0, 1.0))[:3]
    log(f"movLA {label}: {len(points)} wps; tip target {np.round(p_world,3)} achieved {np.round(tip,3)}")


def cube_pos(name="cube_left"):
    j = model.body(name).jntadr[0]
    qa = int(model.jnt_qposadr[j])
    return np.array(data.qpos[qa:qa + 3])


def grip(target_rad, wait=1.2):
    data.ctrl[grip_act] = target_rad
    sim_steps(seconds_to_steps(wait))
    return float(data.qpos[adr["gripL_finger_joint"]])


# ---------------------------------------------------------------- the script
checks = {}
for i, q in enumerate(Q_START):
    data.qpos[adr[ARM_JOINTS[0][i]]] = np.radians(q)
# ========================================
# MODIFICATION START: initialize the arm torque-PD reference
# ========================================
set_arm_reference(Q_START)
# ========================================
# MODIFICATION END: initialize the arm torque-PD reference
# ========================================
grip(0.0, wait=0.1)
sim_steps(seconds_to_steps(1.2))
snapshot("start")

# vertical top-down pinch, in the arm-A base frame: tool +Z straight down in
# world; the yaw about the vertical is free, so sweep it until the planner
# accepts a limit-safe wrist solution (leg 1 translates at the current
# orientation, leg 2 rotates in place — the same thing one does with the
# console's tracker)
def vertical_R(yaw_deg):
    c, s = np.cos(np.radians(yaw_deg)), np.sin(np.radians(yaw_deg))
    R_world_tool = np.array([[c, s, 0], [s, -c, 0], [0, 0, -1]], dtype=float)
    return T_WORLD_BASE_A[:3, :3].T @ R_world_tool
p_cube = cube_pos()
log(f"cube at {np.round(p_cube, 3)}")

YAWS = (-90, 90, -60, 60, -45, 45, -30, 30, 0, 135, 180)   # ±90 first: gap axis along X, proven grip geometry
_last_yaw = [None]


def plan_vertical(p_world, vel_mm_s=60.0, acc=400.0, label=""):
    """Vertical-pinch move to p_world; the yaw about vertical is free, so try
    the last working yaw first, then sweep (rotating a held object is fine)."""
    order = ([_last_yaw[0]] if _last_yaw[0] is not None else []) + \
            [y for y in YAWS if y != _last_yaw[0]]
    for yaw in order:
        try:
            plan_to_fingertip(p_world, vertical_R(yaw), vel_mm_s=vel_mm_s, acc=acc,
                              label=f"{label}(yaw {yaw})")
            _last_yaw[0] = yaw
            return
        except RuntimeError as e:
            log(str(e))
    raise SystemExit(f"no limit-safe vertical solution for {label}")


hover = p_cube + [0, 0, 0.12]
# leg 1: rotate in place to a vertical pinch at the current (comfortable)
# height — a pitched orientation cannot translate deep, vertical can
F0 = np.array(kine.fk(list(cur_q())))
tip_now = (T_WORLD_BASE_A @ np.append((F0[:3, 3] + EE_LEN_MM * F0[:3, 2]) / 1000.0, 1.0))[:3]
plan_vertical(tip_now, vel_mm_s=40.0, label="orient")
# leg 2: translate (already vertical) to the hover point above the cube
plan_vertical(hover, label="hover")
snapshot("hover")

grasp = p_cube + [0, 0, -0.003]                       # fingertip a hair below cube mid: pads wrap without brushing the table
plan_vertical(grasp, vel_mm_s=50.0, label="descend")
snapshot("descend")

drv = grip(GRIPPER_CLOSED_RAD)
checks["grasp_stalled"] = 0.25 < drv < 0.72
log(f"closed: driver={drv:.3f} rad -> {'stalled on cube' if checks['grasp_stalled'] else 'MISSED'}")
snapshot("grasp")

z_before = cube_pos()[2]
plan_vertical(hover, vel_mm_s=60.0, label="lift")
z_lift = cube_pos()[2]
checks["lifted"] = z_lift - z_before > 0.06
log(f"lift: cube z {z_before:.3f} -> {z_lift:.3f} ({'held' if checks['lifted'] else 'DROPPED'})")
snapshot("lift")

# the cube settles into a stable in-jaw pose during the lift; measure its
# offset from the fingertip and compensate the place target (what any real
# system does with in-hand perception)
F1 = np.array(kine.fk(list(cur_q())))
tip1 = (T_WORLD_BASE_A @ np.append((F1[:3, 3] + EE_LEN_MM * F1[:3, 2]) / 1000.0, 1.0))[:3]
in_jaw = cube_pos() - tip1
log(f"in-jaw offset (cube - fingertip): {np.round(in_jaw, 3)}")

# stay in the left arm's comfortable vertical-pinch patch (J6 is only ±60°)
place = np.array([0.44, 0.31, scenes.TABLE_TOP_Z + scenes.CUBE_SIZE / 2 + 0.005])
tgt = place - [in_jaw[0], in_jaw[1], 0.0]     # compensate in-jaw xy offset
plan_vertical(tgt + [0, 0, 0.12], vel_mm_s=25.0, acc=100.0, label="carry")
plan_vertical(tgt, vel_mm_s=30.0, acc=100.0, label="lower")
grip(0.0)
plan_vertical(place + [0, 0, 0.12], label="retreat")
sim_steps(seconds_to_steps(1.0))
p_final = cube_pos()
checks["placed"] = (np.linalg.norm(p_final[:2] - place[:2]) < 0.05
                    and abs(p_final[2] - (scenes.TABLE_TOP_Z + scenes.CUBE_SIZE / 2)) < 0.01)
log(f"place: cube ended at {np.round(p_final, 3)} (target {np.round(place, 3)})")
snapshot("placed")

log("RESULT: " + ", ".join(f"{k}={'PASS' if v else 'FAIL'}" for k, v in checks.items()))
if not args.gui:
    log(f"screenshots in {OUT}")
if viewer is not None:
    log("demo done — close the viewer window to exit")
    while viewer.is_running():
        time.sleep(0.2)
sys.exit(0 if all(checks.values()) else 2)
