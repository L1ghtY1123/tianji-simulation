#!/usr/bin/env python3
# ========================================
# MODIFICATION START: deterministic MuJoCo PD replay and gain search
# ========================================
"""Replay a 50 Hz joint reference and search measured per-joint PD gains."""

import os
import sys

import numpy as np

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO_ROOT)

import mujoco  # noqa: E402

from marvin.twin.controller import TRAJ_DT, trajectory_velocity_deg_s  # noqa: E402
from marvin.twin.mujoco_bridge import ARM_JOINTS, build_marvin_model  # noqa: E402
from marvin.twin.pd_control import joint_pd_torque  # noqa: E402


ACCEPTANCE_LIMITS = {
    "peak_error_deg": 0.5,
    "rms_error_deg": 0.2,
    "final_error_deg": 0.1,
    "max_saturation_run_s": 0.02,
}


def quintic_reference():
    """Return the deterministic two-second, 50 Hz tuning trajectory."""
    start = np.zeros(7)
    stop = np.asarray([10.0, -12.0, 8.0, -10.0, 6.0, -5.0, 4.0])
    s = np.linspace(0.0, 1.0, 101)
    blend = 10.0 * s**3 - 15.0 * s**4 + 6.0 * s**5
    return start + blend[:, None] * (stop - start)


def _arm_addresses(model, act_ids):
    qpos_by_name = {
        model.joint(i).name: int(model.joint(i).qposadr[0])
        for i in range(model.njnt)
    }
    dof_by_name = {
        model.joint(i).name: int(model.joint(i).dofadr[0])
        for i in range(model.njnt)
    }
    qpos = [[qpos_by_name[name] for name in arm] for arm in ARM_JOINTS]
    dof = [[dof_by_name[name] for name in arm] for arm in ARM_JOINTS]
    actuators = [[act_ids[name] for name in arm] for arm in ARM_JOINTS]
    return qpos, dof, actuators


def replay(model, act_ids, points_deg, kp, kd):
    """Replay original 50 Hz points under a faster torque-PD loop."""
    points = np.asarray(points_deg, dtype=float)
    if points.ndim != 2 or points.shape[0] < 1 or points.shape[1:] != (7,):
        raise ValueError("points_deg must have shape N x 7")
    if not np.all(np.isfinite(points)):
        raise ValueError("points_deg must contain only finite values")

    control_dt = float(model.opt.timestep)
    control_steps_per_point = int(round(TRAJ_DT / control_dt))
    if not np.isclose(control_steps_per_point * control_dt, TRAJ_DT, atol=1e-12):
        raise ValueError("MuJoCo timestep must divide the 50 Hz trajectory period")

    data = mujoco.MjData(model)
    arm_qpos, arm_dof, arm_actuators = _arm_addresses(model, act_ids)
    first_point_rad = np.radians(points[0])
    for arm_index in (0, 1):
        data.qpos[arm_qpos[arm_index]] = first_point_rad
        data.qvel[arm_dof[arm_index]] = 0.0
    mujoco.mj_forward(model, data)

    torque_limits = np.asarray(
        model.actuator_forcerange[arm_actuators[0], 1],
        dtype=float,
    )
    errors = []
    saturation_run = np.zeros(7, dtype=int)
    max_saturation_run = np.zeros(7, dtype=int)
    stable = True

    for point_index, point_deg in enumerate(points):
        q_des = np.radians(point_deg)
        qd_des = np.radians(
            trajectory_velocity_deg_s(points, point_index, sample_dt_s=TRAJ_DT)
        )
        for _ in range(control_steps_per_point):
            for arm_index in (0, 1):
                torque = joint_pd_torque(
                    q_des_rad=q_des,
                    qd_des_rad_s=qd_des,
                    q_rad=data.qpos[arm_qpos[arm_index]],
                    qd_rad_s=data.qvel[arm_dof[arm_index]],
                    kp=kp,
                    kd=kd,
                    torque_limit=torque_limits,
                )
                data.ctrl[arm_actuators[arm_index]] = torque

                if arm_index == 0:
                    saturated = np.abs(torque) >= torque_limits - 1e-9
                    saturation_run = np.where(saturated, saturation_run + 1, 0)
                    max_saturation_run = np.maximum(
                        max_saturation_run,
                        saturation_run,
                    )

            mujoco.mj_step(model, data)
            state = np.concatenate((data.qpos, data.qvel))
            if not np.all(np.isfinite(state)) or np.max(np.abs(state)) > 1e6:
                stable = False
                break
            errors.append(np.degrees(data.qpos[arm_qpos[0]]) - point_deg)
        if not stable:
            break

    if not stable or not errors:
        return {
            "peak_error_deg": float("inf"),
            "rms_error_deg": float("inf"),
            "final_error_deg": float("inf"),
            "max_saturation_run_s": float(np.max(max_saturation_run) * control_dt),
            "stable": False,
        }

    error_array = np.asarray(errors)
    return {
        "peak_error_deg": float(np.max(np.abs(error_array))),
        "rms_error_deg": float(np.sqrt(np.mean(np.square(error_array)))),
        "final_error_deg": float(np.max(np.abs(error_array[-1]))),
        "max_saturation_run_s": float(np.max(max_saturation_run) * control_dt),
        "stable": True,
    }


def _reference_inertia_and_damping(model, act_ids):
    data = mujoco.MjData(model)
    _, arm_dof, _ = _arm_addresses(model, act_ids)
    mujoco.mj_forward(model, data)
    mass_matrix = np.zeros((model.nv, model.nv))
    mujoco.mj_fullM(model, data, mass_matrix)
    dof = arm_dof[0]
    return np.diag(mass_matrix)[dof], np.asarray(model.dof_damping[dof])


def _rank(metrics):
    if not metrics["stable"]:
        return (1, 4, float("inf"), float("inf"), float("inf"))
    ratios = [
        metrics[name] / limit
        for name, limit in ACCEPTANCE_LIMITS.items()
    ]
    violations = sum(ratio > 1.0 for ratio in ratios)
    return (
        0,
        violations,
        max(ratios),
        metrics["max_saturation_run_s"],
        metrics["peak_error_deg"],
        metrics["rms_error_deg"],
    )


def tune():
    model, act_ids = build_marvin_model(scene="none", control_hz=1000.0)
    inertia, passive_damping = _reference_inertia_and_damping(model, act_ids)
    points = quintic_reference()
    best = None

    def consider(label, kp, kd):
        nonlocal best
        metrics = replay(model, act_ids, points, kp=kp, kd=kd)
        candidate = (_rank(metrics), label, kp, kd, metrics)
        if best is None or candidate[0] < best[0]:
            best = candidate
        print(
            f"{label} "
            f"peak={metrics['peak_error_deg']:.6f} "
            f"rms={metrics['rms_error_deg']:.6f} "
            f"final={metrics['final_error_deg']:.6f} "
            f"sat={metrics['max_saturation_run_s']:.6f} "
            f"stable={metrics['stable']}",
            flush=True,
        )

    for natural_frequency in (10.0, 15.0, 20.0, 30.0, 40.0, 60.0):
        for damping_ratio in (0.7, 0.9, 1.0, 1.2):
            kp = inertia * natural_frequency**2
            kd = np.maximum(
                0.0,
                2.0 * damping_ratio * inertia * natural_frequency
                - passive_damping,
            )
            consider(
                f"wn={natural_frequency:4.0f} zeta={damping_ratio:.1f}",
                kp,
                kd,
            )

    for proportional_gain in (
        4000.0,
        5000.0,
        6000.0,
        8000.0,
        10000.0,
        12000.0,
    ):
        for derivative_gain in (200.0, 300.0, 400.0, 500.0, 600.0):
            consider(
                f"uniform kp={proportional_gain:4.0f} kd={derivative_gain:3.0f}",
                np.full(7, proportional_gain),
                np.full(7, derivative_gain),
            )

    _, label, kp, kd, metrics = best
    print("\nBEST", flush=True)
    print(f"candidate={label}", flush=True)
    print(f"ARM_KP = np.asarray({kp.tolist()!r})", flush=True)
    print(f"ARM_KD = np.asarray({kd.tolist()!r})", flush=True)
    print(f"metrics={metrics!r}", flush=True)
    return kp, kd, metrics


if __name__ == "__main__":
    tune()
# ========================================
# MODIFICATION END: deterministic MuJoCo PD replay and gain search
# ========================================
