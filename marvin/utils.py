"""Small pose-math helpers (numpy only, safe to import before SimulationApp)."""

import math

import numpy as np


def quat_wxyz_to_rot(q):
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def relative_pose(pose_a, pose_b):
    """Pose of b expressed in a's frame. Poses are (pos, quat_wxyz) tuples."""
    ra = quat_wxyz_to_rot(np.asarray(pose_a[1], dtype=float))
    dp = np.asarray(pose_b[0], dtype=float) - np.asarray(pose_a[0], dtype=float)
    rb = quat_wxyz_to_rot(np.asarray(pose_b[1], dtype=float))
    return ra.T @ dp, ra.T @ rb


def rel_drift(rel0, rel1):
    """(translation drift [m], rotation drift [deg]) between two relative poses."""
    dt = float(np.linalg.norm(rel1[0] - rel0[0]))
    dr = rel0[1].T @ rel1[1]
    cos_a = min(1.0, max(-1.0, (np.trace(dr) - 1.0) / 2.0))
    return dt, math.degrees(math.acos(cos_a))
