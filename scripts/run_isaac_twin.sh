#!/usr/bin/env bash
# Convenience wrapper for the project's standard host Isaac collector twin.
# Isaac remains a host process; only the web console is container-isolated.
set -Eeuo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
SIM_ROOT="$(cd -- "$SCRIPT_DIR/.." && pwd -P)"
readonly SCRIPT_DIR SIM_ROOT
readonly LOCAL_DEFAULT="/home/jason/IsaacSim/_build/linux-x86_64/release/python.sh"
readonly ISAAC_PYTHON="${ISAACSIM_PYTHON_EXE:-$LOCAL_DEFAULT}"

if [[ ! -x "$ISAAC_PYTHON" ]]; then
  printf '[isaac-twin] error: Isaac Python is not executable: %s\n' "$ISAAC_PYTHON" >&2
  printf '[isaac-twin] set ISAACSIM_PYTHON_EXE to this machine\x27s Isaac python.sh\n' >&2
  exit 1
fi

cd -- "$SIM_ROOT"

ISAAC_PID=0
# shellcheck disable=SC2329  # invoked by EXIT trap
cleanup_camera_proxy() {
  # The web console remains up for inspection, but a dead Isaac process must
  # not leave a bridge listener that looks like a live camera source.
  "$SCRIPT_DIR/sim_console_docker.sh" --stop-camera-proxy >/dev/null 2>&1 || true
}
# shellcheck disable=SC2329  # invoked by INT/TERM traps
forward_signal() {
  local signal=$1
  if ((ISAAC_PID > 0)) && kill -0 "$ISAAC_PID" 2>/dev/null; then
    kill -"$signal" "$ISAAC_PID" 2>/dev/null || true
  fi
}

trap cleanup_camera_proxy EXIT
trap 'forward_signal INT' INT
trap 'forward_signal TERM' TERM

"$ISAAC_PYTHON" scripts/run_digital_twin.py \
  --gui --backend isaac --scene pickplace "$@" &
ISAAC_PID=$!
status=0
wait "$ISAAC_PID" || status=$?
trap - INT TERM
exit "$status"
