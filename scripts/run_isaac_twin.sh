#!/usr/bin/env bash
# Convenience wrapper for the project's standard host Isaac collector twin.
# Isaac remains a host process; only the web console is container-isolated.
set -Eeuo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
SIM_ROOT="$(cd -- "$SCRIPT_DIR/.." && pwd -P)"
readonly SCRIPT_DIR SIM_ROOT
readonly LOCAL_DEFAULT="/home/jason/IsaacSim/_build/linux-x86_64/release/python.sh"
readonly ISAAC_PYTHON="${ISAACSIM_PYTHON_EXE:-$LOCAL_DEFAULT}"
readonly CONTROLLER_BIND_IP="${TIANJI_SIM_BRIDGE_IP:-0.0.0.0}"
readonly CAMERA_PORT="${TIANJI_ISAAC_CAMERA_PORT:-8765}"
readonly INSTANCE="${TIANJI_SIM_INSTANCE:-default}"

PROFILE_ACTIVE=0
if [[ -n "${TIANJI_SIM_INSTANCE:-}" || -n "${TIANJI_SIM_BRIDGE_IP:-}" ||
      -n "${TIANJI_ISAAC_CAMERA_PORT:-}" ]]; then
  PROFILE_ACTIVE=1
fi
readonly PROFILE_ACTIVE

if ((PROFILE_ACTIVE == 1)); then
  for arg in "$@"; do
    case "$arg" in
      --bind-ip|--bind-ip=*|--camera-port|--camera-port=*)
        printf '[isaac-twin] error: %s cannot override the sourced simulation profile\n' \
          "$arg" >&2
        printf '[isaac-twin] use TIANJI_SIM_BRIDGE_IP/TIANJI_ISAAC_CAMERA_PORT in the assigned profile\n' >&2
        exit 2
        ;;
    esac
  done
fi

if [[ ! -x "$ISAAC_PYTHON" ]]; then
  printf '[isaac-twin] error: Isaac Python is not executable: %s\n' "$ISAAC_PYTHON" >&2
  printf '[isaac-twin] set ISAACSIM_PYTHON_EXE to this machine\x27s Isaac python.sh\n' >&2
  exit 1
fi

cd -- "$SIM_ROOT"

[[ "$INSTANCE" =~ ^[A-Za-z0-9][A-Za-z0-9_.-]*$ ]] || {
  printf '[isaac-twin] error: TIANJI_SIM_INSTANCE must contain only letters, digits, dot, underscore, or dash\n' >&2
  exit 1
}
[[ "$CAMERA_PORT" =~ ^[0-9]+$ && "$CAMERA_PORT" -ge 1 && "$CAMERA_PORT" -le 65535 ]] || {
  printf '[isaac-twin] error: TIANJI_ISAAC_CAMERA_PORT must be an integer from 1 to 65535\n' >&2
  exit 1
}
if [[ "$CONTROLLER_BIND_IP" != 0.0.0.0 ]]; then
  command -v ip >/dev/null 2>&1 || {
    printf '[isaac-twin] error: ip command is required to validate the assigned bridge\n' >&2
    exit 1
  }
  if ! ip -4 -o address show | awk -v wanted="$CONTROLLER_BIND_IP" '
      { split($4, address, "/"); if (address[1] == wanted) found = 1 }
      END { exit(found ? 0 : 1) }'; then
    printf '[isaac-twin] error: assigned bridge address is not present: %s\n' \
      "$CONTROLLER_BIND_IP" >&2
    printf '[isaac-twin] provision TIANJI_SIM_DOCKER_NETWORK before starting Isaac\n' >&2
    exit 1
  fi
fi
printf '[isaac-twin] controller=%s:4729 camera=127.0.0.1:%s\n' \
  "$CONTROLLER_BIND_IP" "$CAMERA_PORT"

RUNTIME_ROOT="${XDG_RUNTIME_DIR:-/tmp}"
if [[ ! -d "$RUNTIME_ROOT" || ! -w "$RUNTIME_ROOT" ]]; then
  RUNTIME_ROOT=/tmp
fi
if [[ "$INSTANCE" == default ]]; then
  STATE_DIR="$RUNTIME_ROOT/tianji-sim-console-$(id -u)"
else
  STATE_DIR="$RUNTIME_ROOT/tianji-sim-console-$(id -u)-$INSTANCE"
fi
readonly STATE_DIR
readonly ISAAC_LOCK_FILE="$STATE_DIR/isaac-twin.lock"
readonly ISAAC_OWNER_FILE="$STATE_DIR/isaac-twin.owner"
readonly PROXY_OWNER_FILE="$STATE_DIR/camera-proxy.owner"

command -v flock >/dev/null 2>&1 || {
  printf '[isaac-twin] error: required command not found: flock\n' >&2
  exit 1
}
if [[ -L "$STATE_DIR" ]]; then
  printf '[isaac-twin] error: refusing symlinked runtime directory: %s\n' "$STATE_DIR" >&2
  exit 1
fi
mkdir -p -- "$STATE_DIR"
if [[ ! -O "$STATE_DIR" ]]; then
  printf '[isaac-twin] error: runtime directory is not owned by the current user: %s\n' \
    "$STATE_DIR" >&2
  exit 1
fi
chmod 700 "$STATE_DIR"
exec 8>"$ISAAC_LOCK_FILE"
if ! flock -n 8; then
  printf '[isaac-twin] error: another Isaac wrapper is active for instance %s\n' \
    "$INSTANCE" >&2
  exit 1
fi

if [[ -L "$ISAAC_OWNER_FILE" || -L "$PROXY_OWNER_FILE" ]]; then
  printf '[isaac-twin] error: refusing symlinked Isaac/proxy ownership state in %s\n' \
    "$STATE_DIR" >&2
  exit 1
fi
IFS= read -r ISAAC_OWNER_TOKEN </proc/sys/kernel/random/uuid || \
  ISAAC_OWNER_TOKEN="$(id -u):$$:$RANDOM"
readonly ISAAC_OWNER_TOKEN
printf '%s\n' "$ISAAC_OWNER_TOKEN" >"$ISAAC_OWNER_FILE"
chmod 600 "$ISAAC_OWNER_FILE"

ISAAC_PID=0
# shellcheck disable=SC2329  # invoked by EXIT trap
cleanup_camera_proxy() {
  local proxy_owner='' isaac_owner=''
  # The web console remains up for inspection, but a dead Isaac process must
  # not leave a bridge listener that looks like a live camera source.  Only
  # stop a proxy that the console associated with this exact Isaac invocation;
  # the watchdog handles direct/headless launches and ambiguous stale state.
  if [[ -r "$PROXY_OWNER_FILE" ]]; then
    IFS= read -r proxy_owner <"$PROXY_OWNER_FILE" || true
  fi
  if [[ "$proxy_owner" == "$ISAAC_OWNER_TOKEN" ]]; then
    "$SCRIPT_DIR/sim_console_docker.sh" --stop-camera-proxy >/dev/null 2>&1 || true
  fi
  if [[ -r "$ISAAC_OWNER_FILE" ]]; then
    IFS= read -r isaac_owner <"$ISAAC_OWNER_FILE" || true
    if [[ "$isaac_owner" == "$ISAAC_OWNER_TOKEN" ]]; then
      rm -f -- "$ISAAC_OWNER_FILE"
    fi
  fi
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

if ((PROFILE_ACTIVE == 1)); then
  # Profile-owned addresses come last so argparse abbreviations cannot bypass
  # the explicit override rejection above.
  "$ISAAC_PYTHON" scripts/run_digital_twin.py \
    --gui --backend isaac --scene pickplace "$@" \
    --bind-ip "$CONTROLLER_BIND_IP" --camera-port "$CAMERA_PORT" &
else
  "$ISAAC_PYTHON" scripts/run_digital_twin.py \
    --gui --backend isaac --scene pickplace \
    --bind-ip "$CONTROLLER_BIND_IP" --camera-port "$CAMERA_PORT" "$@" &
fi
ISAAC_PID=$!
status=0
wait "$ISAAC_PID" || status=$?
trap - INT TERM
exit "$status"
