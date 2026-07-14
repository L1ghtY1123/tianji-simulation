"""Thread-safe mailbox between the 1 kHz controller thread and a physics loop.

This is the physics-adapter contract VirtualMarvinController expects; any
backend (Isaac Sim, MuJoCo, a fake) drives its own sim loop against it:

    controller thread            sim loop (any backend)
    get_joint_state()   <--      publish_state(pos_deg, vel_deg)
    set_joint_target()  -->      consume() -> (targets, grips)
    set_gripper_fraction() -->
"""

import threading

import numpy as np


class PhysicsMailbox:
    def __init__(self):
        self._lock = threading.Lock()
        self._pos_deg = np.zeros((2, 7))
        self._vel_deg = np.zeros((2, 7))
        self._target_deg = [None, None]       # pending joint targets per arm
        self._grip_fraction = [1.0, 1.0]

    # --- called from the controller thread ---
    def get_joint_state(self):
        with self._lock:
            return self._pos_deg.copy(), self._vel_deg.copy()

    def set_joint_target(self, arm_idx, pos_deg7):
        with self._lock:
            self._target_deg[arm_idx] = np.asarray(pos_deg7, dtype=np.float64).copy()

    def set_gripper_fraction(self, arm_idx, fraction):
        with self._lock:
            self._grip_fraction[arm_idx] = float(fraction)

    # --- called from the sim loop ---
    def publish_state(self, pos_deg, vel_deg):
        with self._lock:
            self._pos_deg[:] = pos_deg
            self._vel_deg[:] = vel_deg

    def consume(self):
        with self._lock:
            targets = [t.copy() if t is not None else None for t in self._target_deg]
            grips = list(self._grip_fraction)
            return targets, grips
