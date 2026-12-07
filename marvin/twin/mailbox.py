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
        self._lock = threading.RLock()
        self._pos_deg = np.zeros((2, 7))
        self._vel_deg = np.zeros((2, 7))
        self._drive_gains = [None, None]  # None selects the native position servo or brake hold
        self._target_deg = [None, None]       # pending joint targets per arm
        # ========================================
        # MODIFICATION START: store desired joint velocity with each target
        # ========================================
        self._target_vel_deg_s = [None, None]
        # ========================================
        # MODIFICATION END: store desired joint velocity with each target
        # ========================================
        self._grip_fraction = [1.0, 1.0]
        self._grip_torque_pct = [40, 40]
        self._measured_grip_fraction = None

    # --- called from the controller thread ---
    def get_joint_state(self):
        with self._lock:
            return self._pos_deg.copy(), self._vel_deg.copy()

    def get_gripper_state(self):
        with self._lock:
            return None if self._measured_grip_fraction is None else list(self._measured_grip_fraction)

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

    def set_drive_gains(self, arm_idx, gains):
        with self._lock:
            self._drive_gains[arm_idx] = gains

    def set_gripper_fraction(self, arm_idx, fraction):
        with self._lock:
            self._grip_fraction[arm_idx] = float(fraction)

    def set_gripper_command(self, arm_idx, fraction, torque_pct):
        with self._lock:
            self._grip_fraction[arm_idx] = float(fraction)
            self._grip_torque_pct[arm_idx] = max(0, min(100, int(torque_pct)))

    # --- called from the sim loop ---
    def publish_state(self, pos_deg, vel_deg):
        with self._lock:
            self._pos_deg[:] = pos_deg
            self._vel_deg[:] = vel_deg

    def publish_gripper_state(self, open_fractions):
        values = np.asarray(open_fractions, dtype=float)
        if values.shape != (2,) or not np.isfinite(values).all() or np.any((values < 0) | (values > 1)):
            raise ValueError('gripper feedback requires two measured open fractions within [0,1]')
        with self._lock:
            self._measured_grip_fraction = values.tolist()

    def consume_drive_command(self):
        """Read a coherent servo command, including the per-arm control gains."""
        with self._lock:
            return (*self.consume(include_gripper_torque=True), tuple(self._drive_gains))

    def consume(self, *, include_gripper_torque=False):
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
            if include_gripper_torque:
                return targets, target_velocities, grips, list(self._grip_torque_pct)
            return targets, target_velocities, grips
            # ========================================
            # MODIFICATION END: expose the complete trajectory reference
            # ========================================
