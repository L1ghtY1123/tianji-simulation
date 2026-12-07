"""Resolve the simulator-owned robot and camera resources."""

from __future__ import annotations

import os
from pathlib import Path


SIMULATION_ROOT = Path(__file__).resolve().parents[1]


def resolve_robot_urdf(*, environ=None, simulation_root=SIMULATION_ROOT):
    environment = os.environ if environ is None else environ
    configured = environment.get("TIANJI_SIM_ROBOT_URDF")
    return (Path(configured).expanduser() if configured else
            Path(simulation_root) / "assets/marvin_urdf/marvin_with_grippers.urdf").resolve()


def resolve_calibration(*, environ=None, simulation_root=SIMULATION_ROOT):
    environment = os.environ if environ is None else environ
    configured = environment.get("TIANJI_SIM_CALIBRATION")
    return (Path(configured).expanduser() if configured else
            Path(simulation_root) / "resources/rgbd/calibration.json").resolve()
