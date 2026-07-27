"""Thread-safe mailbox between the 1 kHz controller thread and a physics loop.

This is the physics-adapter contract VirtualMarvinController expects; any
backend (Isaac Sim, MuJoCo, a fake) drives its own sim loop against it:

    controller thread            sim loop (any backend)
    get_joint_state()   <--      publish_state(pos_deg, vel_deg)
    # ========================================
    # MODIFICATION START: transport trajectory position and velocity references
    # ========================================
    set_joint_target()  -->      consume() -> (positions, velocities, grips)
    # ========================================
    # MODIFICATION END: transport trajectory position and velocity references
    # ========================================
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
        # ========================================
        # MODIFICATION START: store desired joint velocity with each target
        # ========================================
        self._target_vel_deg_s = [None, None]
        # ========================================
        # MODIFICATION END: store desired joint velocity with each target
        # ========================================
        self._grip_fraction = [1.0, 1.0]

    # --- called from the controller thread ---
    def get_joint_state(self):
        with self._lock:
            return self._pos_deg.copy(), self._vel_deg.copy()

    # ========================================
    # MODIFICATION START: accept standard PD trajectory references
    # ========================================
    def set_joint_target(self, arm_idx, pos_deg7, vel_deg_s7=None):
        with self._lock:
            position = np.asarray(pos_deg7, dtype=np.float64)
            if position.shape != (7,) or not np.isfinite(position).all():
                raise ValueError("joint target position must contain 7 finite values")
            if vel_deg_s7 is None:
                velocity = np.zeros(7, dtype=np.float64)
            else:
                velocity = np.asarray(vel_deg_s7, dtype=np.float64)
                if velocity.shape != (7,) or not np.isfinite(velocity).all():
                    raise ValueError(
                        "joint target velocity must contain 7 finite values"
                    )
            self._target_deg[arm_idx] = position.copy()
            self._target_vel_deg_s[arm_idx] = velocity.copy()
    # ========================================
    # MODIFICATION END: accept standard PD trajectory references
    # ========================================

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
            # ========================================
            # MODIFICATION START: copy desired velocity to the physics backend
            # ========================================
            target_velocities = [
                velocity.copy() if velocity is not None else None
                for velocity in self._target_vel_deg_s
            ]
            # ========================================
            # MODIFICATION END: copy desired velocity to the physics backend
            # ========================================
            grips = list(self._grip_fraction)
            # ========================================
            # MODIFICATION START: expose the complete trajectory reference
            # ========================================
            return targets, target_velocities, grips
            # ========================================
            # MODIFICATION END: expose the complete trajectory reference
            # ========================================
