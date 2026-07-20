#!/usr/bin/env python3
"""Compatibility launcher for the canonical tianji_base cuRobo service."""

from pathlib import Path
import sys

SIMULATION_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SIMULATION_ROOT))

from marvin.project_paths import resolve_tianji_base_root


# ========================================
# MODIFICATION START: SDK_CUROBO delegate launcher to tianji_base
# ========================================
TIANJI_BASE_ROOT = Path(resolve_tianji_base_root()).resolve()
if str(TIANJI_BASE_ROOT) not in sys.path:
    sys.path.insert(0, str(TIANJI_BASE_ROOT))

from SDK_curobo.curobo_service import main  # noqa: E402


if __name__ == "__main__":
    main()
# ========================================
# MODIFICATION END: SDK_CUROBO delegate launcher to tianji_base
# ========================================
