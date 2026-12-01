"""Locate a reference Base checkout for offline model maintenance and SDK examples."""

from __future__ import annotations

import os
from pathlib import Path
from typing import Mapping


SIMULATION_ROOT = Path(__file__).resolve().parents[1]
MARVIN_MODEL_RESOURCE = (
    Path("extensions/models/marvin-model/resources")
    / "Marvin_M6_RAG100P_description/Marvin_M6_RAG100P_relpath.urdf"
)


def resolve_tianji_base_root(
    *,
    environ: Mapping[str, str] | None = None,
    simulation_root: Path = SIMULATION_ROOT,
) -> Path:
    """Return the active ``tianji_base`` checkout as an absolute path.

    ``TIANJI_BASE_ROOT`` is the only override. Without it, both repositories
    are expected to be siblings under the same directory.
    """

    environment = os.environ if environ is None else environ
    configured = environment.get("TIANJI_BASE_ROOT")
    candidate = (
        Path(configured)
        if configured
        else Path(simulation_root).resolve().parent / "tianji_base"
    )
    return candidate.expanduser().resolve()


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
