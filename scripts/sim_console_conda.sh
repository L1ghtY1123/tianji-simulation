#!/usr/bin/env bash
# ==================== SDK_CUROBO 修改开始：Conda 入口统一转到隔离的仿真 Web ====================
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

if [[ -z "${CONDA_PREFIX:-}" ]]; then
  echo "No active Conda environment. Run: conda activate curobo-mujoco" >&2
  exit 1
fi

exec "$SCRIPT_DIR/sim_console_docker.sh"
# ==================== SDK_CUROBO 修改结束 ====================
