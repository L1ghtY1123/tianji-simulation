"""Bridges the VirtualMarvinController to the Isaac Sim Marvin articulation.

Joint mapping (verified identity against the vendor stack: marvin_web.py uses
sign=+1, offset=0 for all 14 joints):
    SDK arm A joints 0..6  <->  USD Joint1_L..Joint7_L   (degrees <-> radians)
    SDK arm B joints 0..6  <->  USD Joint1_R..Joint7_R
Gripper: virtual JODELL RAG open fraction (0 closed..1 open) drives the sim's
Robotiq finger_joint (0 rad open .. CLOSE rad closed) — different hardware than
the real RAG, mapped by normalized stroke.
"""

import logging
import time

import numpy as np

from ..gripper import CLOSE as GRIPPER_CLOSE_RAD
from .mailbox import PhysicsMailbox

log = logging.getLogger("marvin.twin")

ARM_JOINTS = [[f"Joint{i}_L" for i in range(1, 8)], [f"Joint{i}_R" for i in range(1, 8)]]

# Backward-compatible name: the mailbox is backend-neutral and lives in mailbox.py.
IsaacPhysicsAdapter = PhysicsMailbox


def run_twin_sim(sim, robot, adapter, render=False, physics_hz=120.0,
                 duration=0.0, stop_event=None, camera_source=None):
    """Real-time-paced sim loop consuming the adapter mailbox. Blocks."""
    dt = 1.0 / physics_hz
    arm_dof_idx = [[robot.dof_index(n) for n in ARM_JOINTS[i]] for i in (0, 1)]
    grip_dofs = [robot.dof_index(robot.left_gripper.master),
                 robot.dof_index(robot.right_gripper.master)]
    render_every = max(1, int(physics_hz / 60.0))
    last_grip = [None, None]

    # Velocities are finite-differenced from positions (like a real encoder):
    # PhysX reports phantom constant velocities on the wrist joints that carry
    # the gripper fixed-joint constraint (position static, |v| ~ 31 deg/s).
    prev = {"pos": None, "t": None}

    def read_state():
        pos = robot.articulation.get_joint_positions()
        pos_deg = np.array([[np.degrees(pos[j]) for j in arm_dof_idx[i]] for i in (0, 1)])
        now = time.monotonic()
        if prev["pos"] is None:
            vel_deg = np.zeros_like(pos_deg)
        else:
            vel_deg = (pos_deg - prev["pos"]) / max(now - prev["t"], 1e-4)
        prev["pos"], prev["t"] = pos_deg, now
        return pos_deg, vel_deg

    adapter.publish_state(*read_state())
    log.info("sim loop running at %.0f Hz (real-time paced)", physics_hz)
    t0 = time.monotonic()
    next_t = t0
    steps = 0
    behind_warned = False
    while (stop_event is None or not stop_event.is_set()) and sim.is_running():
        if duration and time.monotonic() - t0 > duration:
            break
        # ========================================
        # MODIFICATION START: consume complete trajectory references
        # ========================================
        targets, _target_velocities, grips = adapter.consume()
        # ========================================
        # MODIFICATION END: consume complete trajectory references
        # ========================================
        cmd = {}
        for i in (0, 1):
            if targets[i] is not None:
                cmd.update({ARM_JOINTS[i][j]: np.radians(targets[i][j]) for j in range(7)})
            if grips[i] != last_grip[i]:
                master = (robot.left_gripper if i == 0 else robot.right_gripper).master
                cmd[master] = GRIPPER_CLOSE_RAD * (1.0 - grips[i])
                last_grip[i] = grips[i]
        if cmd:
            robot.set_joint_targets(cmd)
        rendered = (render or camera_source is not None) and steps % render_every == 0
        sim.step(render=rendered)
        if rendered and camera_source is not None:
            camera_source.maybe_capture()
        adapter.publish_state(*read_state())
        steps += 1
        next_t += dt
        delay = next_t - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        elif delay < -0.5 and not behind_warned:
            log.warning("sim is %.2f s behind real time — twin timing degraded", -delay)
            behind_warned = True
            next_t = time.monotonic()
    log.info("sim loop finished (%d steps, %.1f s)", steps, time.monotonic() - t0)
