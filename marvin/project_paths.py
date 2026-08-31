"""Resolve sibling project paths without depending on a Linux username."""

# ==================== SDK_CUROBO 修改开始：统一可移植项目路径模块 ====================
from __future__ import annotations

import os
from pathlib import Path
from typing import Mapping


SIMULATION_ROOT = Path(__file__).resolve().parents[1]


def resolve_tianji_base_root(
    *,
    environ: Mapping[str, str] | None = None,
    simulation_root: Path = SIMULATION_ROOT,
) -> Path:
    """Return the active ``tianji_base`` checkout as an absolute path.

    ``TIANJI_BASE_ROOT`` is the preferred override. ``TIANJI_SDK_ROOT`` stays
    compatible with the older simulation utilities. Without either variable,
    both repositories are expected to be siblings under the same directory.
    """

    environment = os.environ if environ is None else environ
    configured = environment.get("TIANJI_BASE_ROOT") or environment.get(
        "TIANJI_SDK_ROOT"
    )
    candidate = (
        Path(configured)
        if configured
        else Path(simulation_root).resolve().parent / "tianji_base"
    )
    return candidate.expanduser().resolve()


def resolve_pickplace_scene_root(
    *,
    environ: Mapping[str, str] | None = None,
    simulation_root: Path = SIMULATION_ROOT,
) -> Path:
    """Return the Extension-owned pick-place scene package root."""

    environment = os.environ if environ is None else environ
    configured = environment.get("TIANJI_PICKPLACE_SCENE_ROOT")
    if configured:
        return Path(configured).expanduser().resolve()

    base_root = resolve_tianji_base_root(
        environ=environment,
        simulation_root=simulation_root,
    )
    return base_root / "extensions" / "models" / "pickplace-scene"
# ==================== SDK_CUROBO 修改结束 ====================
