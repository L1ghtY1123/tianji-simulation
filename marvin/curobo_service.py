"""Compatibility imports for the canonical tianji_base cuRobo service."""

from pathlib import Path
import sys

from .project_paths import resolve_tianji_base_root


# ========================================
# MODIFICATION START: SDK_CUROBO reexport canonical planner service
# ========================================
TIANJI_BASE_ROOT = Path(resolve_tianji_base_root()).resolve()
if str(TIANJI_BASE_ROOT) not in sys.path:
    sys.path.insert(0, str(TIANJI_BASE_ROOT))

from SDK_curobo.curobo_service import (  # noqa: E402,F401
    DEFAULT_TIANJI_BASE_ROOT,
    MAX_REQUEST_BYTES,
    PlannerRegistry,
    _handler_type,
    _load_default_factories,
    _planning_error,
    handle_plan_request,
    main,
    serve,
)
# ========================================
# MODIFICATION END: SDK_CUROBO reexport canonical planner service
# ========================================
