#!/usr/bin/env bash
# Source this file to select the shared workstation's assigned simulation stack.
# It intentionally targets the system Docker daemon because host Isaac must bind
# the bridge gateway address created by that daemon.

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  printf 'source this file instead of executing it: source %s\n' "$0" >&2
  exit 2
fi

_tianji_load_sim_profile() {
  local user slot subnet prefix
  user="$(id -un)"
  # A stale TLS setting still affects an explicit unix:// endpoint and makes
  # the Docker CLI look for client certificates.  This profile deliberately
  # selects the local system daemon, so retire all client-side TLS overrides.
  unset DOCKER_TLS DOCKER_TLS_VERIFY DOCKER_CERT_PATH
  export DOCKER_HOST=unix:///var/run/docker.sock
  export TIANJI_SIM_INSTANCE="${TIANJI_SIM_INSTANCE:-$user}"
  export TIANJI_SIM_DOCKER_NETWORK="${TIANJI_SIM_DOCKER_NETWORK:-marvin-sim-$TIANJI_SIM_INSTANCE}"
  # Existing workstation networks retain their allocated addresses.
  subnet="${TIANJI_SIM_SUBNET:-}"
  if [[ -z "$subnet" && -z "${TIANJI_SIM_SLOT:-}" ]]; then
    subnet="$(docker network inspect --format '{{(index .IPAM.Config 0).Subnet}}' "$TIANJI_SIM_DOCKER_NETWORK" 2>/dev/null || true)"
  fi
  slot="${TIANJI_SIM_SLOT:-$((10 + $(id -u) % 240))}"
  export TIANJI_SIM_SUBNET="${subnet:-172.31.$slot.0/24}"
  prefix="${TIANJI_SIM_SUBNET%.*}"
  export TIANJI_SIM_BRIDGE_IP="${TIANJI_SIM_BRIDGE_IP:-$prefix.1}"
  export TIANJI_SIM_CONSOLE_IP="${TIANJI_SIM_CONSOLE_IP:-$prefix.2}"
  export TIANJI_MUJOCO_IP="${TIANJI_MUJOCO_IP:-$prefix.3}"
  export TIANJI_SIM_DOCKER_CONTAINER="${TIANJI_SIM_DOCKER_CONTAINER:-marvin-web-sim-$TIANJI_SIM_INSTANCE}"
  export TIANJI_MUJOCO_CONTAINER="${TIANJI_MUJOCO_CONTAINER:-marvin-mujoco-twin-$TIANJI_SIM_INSTANCE}"
  export TIANJI_ISAAC_CAMERA_PORT="${TIANJI_ISAAC_CAMERA_PORT:-$((18700 + ${prefix##*.}))}"
  export TIANJI_SIM_CAMERA_PORT="${TIANJI_SIM_CAMERA_PORT:-8765}"


  printf '[sim-profile] user=%s network=%s subnet=%s\n' \
    "$user" "$TIANJI_SIM_DOCKER_NETWORK" "$TIANJI_SIM_SUBNET"
  printf '[sim-profile] Isaac=%s camera=127.0.0.1:%s Web=http://%s:8000 MuJoCo=%s\n' \
    "$TIANJI_SIM_BRIDGE_IP" "$TIANJI_ISAAC_CAMERA_PORT" \
    "$TIANJI_SIM_CONSOLE_IP" "$TIANJI_MUJOCO_IP"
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
