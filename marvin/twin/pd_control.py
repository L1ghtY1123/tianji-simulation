# ========================================
# MODIFICATION START: standard per-joint torque PD controller
# ========================================
"""Pure joint-space PD torque control shared by MuJoCo runtime and tests."""

import numpy as np


_JOINT_COUNT = 7


def _joint_vector(name, value):
    vector = np.asarray(value, dtype=float)
    if vector.shape != (_JOINT_COUNT,):
        raise ValueError(f"{name} must have shape ({_JOINT_COUNT},), got {vector.shape}")
    if not np.all(np.isfinite(vector)):
        raise ValueError(f"{name} must contain only finite values")
    return vector


def joint_pd_torque(
    q_des_rad,
    qd_des_rad_s,
    q_rad,
    qd_rad_s,
    kp,
    kd,
    torque_limit,
):
    """Return clipped ``Kp(q_des-q) + Kd(qd_des-qd)`` torque in N m."""
    q_des = _joint_vector("q_des_rad", q_des_rad)
    qd_des = _joint_vector("qd_des_rad_s", qd_des_rad_s)
    q_actual = _joint_vector("q_rad", q_rad)
    qd_actual = _joint_vector("qd_rad_s", qd_rad_s)
    position_gain = _joint_vector("kp", kp)
    velocity_gain = _joint_vector("kd", kd)
    limits = _joint_vector("torque_limit", torque_limit)

    if np.any(position_gain < 0.0):
        raise ValueError("kp must be non-negative")
    if np.any(velocity_gain < 0.0):
        raise ValueError("kd must be non-negative")
    if np.any(limits <= 0.0):
        raise ValueError("torque_limit must be positive")

    torque = (
        position_gain * (q_des - q_actual)
        + velocity_gain * (qd_des - qd_actual)
    )
    return np.clip(torque, -limits, limits)
# ========================================
# MODIFICATION END: standard per-joint torque PD controller
# ========================================
