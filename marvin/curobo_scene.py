"""Compatibility imports for the canonical tianji_base cuRobo scene."""

from pathlib import Path
import sys

from .project_paths import resolve_tianji_base_root


# ========================================
# MODIFICATION START: SDK_CUROBO reexport canonical collision scene
# ========================================
TIANJI_BASE_ROOT = Path(resolve_tianji_base_root()).resolve()
if str(TIANJI_BASE_ROOT) not in sys.path:
    sys.path.insert(0, str(TIANJI_BASE_ROOT))

from SDK_curobo.curobo_scene import (  # noqa: E402,F401
    build_curobo_scene_model,
    collision_cache_for_scene,
)
# ========================================
# MODIFICATION END: SDK_CUROBO reexport canonical collision scene
# ========================================
