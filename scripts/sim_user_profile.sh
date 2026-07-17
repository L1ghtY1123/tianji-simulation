#!/usr/bin/env bash
# Source this file to select the shared workstation's assigned simulation stack.
# It intentionally targets the system Docker daemon because host Isaac must bind
# the bridge gateway address created by that daemon.

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  printf 'source this file instead of executing it: source %s\n' "$0" >&2
  exit 2
fi

_tianji_load_sim_profile() {
  local user slot camera_port script_dir sim_root workspace_root
  user="$(id -un)"
  case "$user" in
    ubuntu)  slot=10; camera_port=18710 ;;
    jason)   slot=11; camera_port=18711 ;;
    xuan)    slot=12; camera_port=18712 ;;
    guangyu) slot=13; camera_port=18713 ;;
    haonan)  slot=14; camera_port=18714 ;;
    *)
      printf '[sim-profile] no allocation for Unix user %s; ask the administrator for a slot\n' \
        "$user" >&2
      return 1
      ;;
  esac

  script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
  sim_root="$(cd -- "$script_dir/.." && pwd -P)"
  workspace_root="$(cd -- "$sim_root/.." && pwd -P)"

  # A stale TLS setting still affects an explicit unix:// endpoint and makes
  # the Docker CLI look for client certificates.  This profile deliberately
  # selects the local system daemon, so retire all client-side TLS overrides.
  unset DOCKER_TLS DOCKER_TLS_VERIFY DOCKER_CERT_PATH
  export DOCKER_HOST=unix:///var/run/docker.sock
  export TIANJI_BASE_ROOT="$workspace_root/tianji_base"
  export TIANJI_SIM_INSTANCE="$user"
  export TIANJI_SIM_DOCKER_NETWORK="marvin-sim-$user"
  export TIANJI_SIM_SUBNET="172.31.${slot}.0/24"
  export TIANJI_SIM_BRIDGE_IP="172.31.${slot}.1"
  export TIANJI_SIM_CONSOLE_IP="172.31.${slot}.2"
  export TIANJI_MUJOCO_IP="172.31.${slot}.3"
  export TIANJI_SIM_DOCKER_CONTAINER="marvin-web-sim-$user"
  export TIANJI_MUJOCO_CONTAINER="marvin-mujoco-twin-$user"
  export TIANJI_ISAAC_CAMERA_PORT="$camera_port"
  export TIANJI_SIM_CAMERA_PORT=8765

  printf '[sim-profile] user=%s network=%s subnet=%s\n' \
    "$user" "$TIANJI_SIM_DOCKER_NETWORK" "$TIANJI_SIM_SUBNET"
  printf '[sim-profile] Isaac=%s camera=127.0.0.1:%s Web=http://%s:8000 MuJoCo=%s\n' \
    "$TIANJI_SIM_BRIDGE_IP" "$TIANJI_ISAAC_CAMERA_PORT" \
    "$TIANJI_SIM_CONSOLE_IP" "$TIANJI_MUJOCO_IP"
  printf '[sim-profile] live tianji_base=%s\n' "$TIANJI_BASE_ROOT"

  if [[ ! -d "$TIANJI_BASE_ROOT" ]]; then
    printf '[sim-profile] warning: create your own sibling tianji_base checkout: %s\n' \
      "$TIANJI_BASE_ROOT" >&2
  fi
  if [[ ! -S /var/run/docker.sock || ! -r /var/run/docker.sock || \
        ! -w /var/run/docker.sock ]]; then
    printf '[sim-profile] warning: this account cannot access the system Docker socket; ask an administrator (do not run the launchers with sudo)\n' >&2
  fi
}

_tianji_profile_status=0
_tianji_load_sim_profile || _tianji_profile_status=$?
unset -f _tianji_load_sim_profile
if ((_tianji_profile_status != 0)); then
  return "$_tianji_profile_status"
fi
unset _tianji_profile_status
