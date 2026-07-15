#!/usr/bin/env bash
# Build/run the self-contained MuJoCo twin on the same internal bridge as the
# isolated web console.  No host UDP port is published and no real-robot LAN
# route exists in the container.
set -Eeuo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
SIM_ROOT="$(cd -- "$SCRIPT_DIR/.." && pwd -P)"
readonly SCRIPT_DIR SIM_ROOT
readonly NET="${TIANJI_SIM_DOCKER_NETWORK:-marvin-sim-net}"
readonly SUBNET="${TIANJI_SIM_SUBNET:-172.30.0.0/24}"
readonly BRIDGE_IP="${TIANJI_SIM_BRIDGE_IP:-172.30.0.1}"
readonly TWIN_IP="${TIANJI_MUJOCO_IP:-172.30.0.3}"
readonly CONTAINER="${TIANJI_MUJOCO_CONTAINER:-marvin-mujoco-twin}"
VERSION="$(tr -d '[:space:]' <"$SIM_ROOT/docker/mujoco/VERSION")"
readonly VERSION
readonly DEFAULT_IMAGE="tianji-mujoco-twin:${VERSION}-cpu"
readonly IMAGE="${TIANJI_MUJOCO_IMAGE:-$DEFAULT_IMAGE}"
readonly STOP_SECONDS="${TIANJI_MUJOCO_STOP_SECONDS:-20}"

ACTION=run
GUI=0
DETACH=0
BUILD=0
SCENE=pickplace
EXTRA_ARGS=()

log() {
  printf '[mujoco-docker] %s\n' "$*"
}

warn() {
  printf '[mujoco-docker] warning: %s\n' "$*" >&2
}

die() {
  printf '[mujoco-docker] error: %s\n' "$*" >&2
  exit 1
}

usage() {
  cat <<EOF
Usage: $(basename "$0") [--gui|--headless] [--scene none|pickplace] [--detach]
       $(basename "$0") --build [other run options]
       $(basename "$0") --build-only
       $(basename "$0") --stop

Default: run the pickplace MuJoCo twin headless in the foreground.  Ctrl-C is
forwarded and the virtual controller closes UDP :4729 cleanly.

  --gui                  open the MuJoCo GLFW viewer through host X11
  --headless             no viewer (default)
  --scene NAME           none or pickplace (default: pickplace)
  --detach               run in the background
  --build                rebuild $IMAGE before running
  --build-only           build the versioned image and exit
  --stop                 gracefully stop the managed twin container
  --help                 show this help
  --                     pass remaining arguments to run_digital_twin.py

The twin is $TWIN_IP on the internal Docker network.  Pair it with:
  scripts/sim_console_docker.sh --backend mujoco

Deployment override:
  TIANJI_MUJOCO_IMAGE=registry.example/tianji/mujoco-twin:TAG $(basename "$0")
EOF
}

parse_args() {
  while (($#)); do
    case "$1" in
      --gui) GUI=1; shift ;;
      --headless) GUI=0; shift ;;
      --detach) DETACH=1; shift ;;
      --build) BUILD=1; shift ;;
      --build-only) ACTION=build-only; BUILD=1; shift ;;
      --scene)
        (($# >= 2)) || die "--scene requires none or pickplace"
        SCENE=$2
        shift 2
        ;;
      --scene=*) SCENE=${1#*=}; shift ;;
      --stop) ACTION=stop; shift ;;
      --help|-h) ACTION=help; shift ;;
      --)
        shift
        EXTRA_ARGS+=("$@")
        break
        ;;
      *) die "unknown launcher option: $1 (put twin options after --)" ;;
    esac
  done
  if [[ "$ACTION" == run ]]; then
    [[ "$SCENE" == none || "$SCENE" == pickplace ]] || \
      die "scene must be none or pickplace (got: $SCENE)"
  fi
}

container_exists() {
  docker container inspect "$CONTAINER" >/dev/null 2>&1
}

container_running() {
  [[ "$(docker container inspect --format '{{.State.Running}}' "$CONTAINER" 2>/dev/null || true)" == true ]]
}

container_managed() {
  [[ "$(docker container inspect --format '{{index .Config.Labels "tianji.mujoco-twin"}}' \
      "$CONTAINER" 2>/dev/null || true)" == true ]]
}

require_managed_container() {
  if container_exists && ! container_managed; then
    die "container name $CONTAINER belongs to an unmanaged container; refusing to modify it"
  fi
}

ensure_network() {
  local driver internal ipam
  if ! docker network inspect "$NET" >/dev/null 2>&1; then
    log "creating internal Docker network $NET ($SUBNET, bridge $BRIDGE_IP)"
    docker network create --driver bridge --internal \
      --subnet "$SUBNET" --gateway "$BRIDGE_IP" "$NET" >/dev/null
  fi
  driver="$(docker network inspect --format '{{.Driver}}' "$NET")"
  internal="$(docker network inspect --format '{{.Internal}}' "$NET")"
  ipam="$(docker network inspect --format '{{range .IPAM.Config}}{{.Subnet}} {{.Gateway}}{{end}}' "$NET")"
  [[ "$driver" == bridge ]] || die "network $NET uses driver $driver, expected bridge"
  [[ "$internal" == true ]] || die "network $NET is not internal; refusing unsafe twin"
  [[ "$ipam" == "$SUBNET $BRIDGE_IP" ]] || \
    die "network $NET has '$ipam', expected '$SUBNET $BRIDGE_IP'"
}

ensure_image() {
  if ((BUILD == 1)); then
    log "building $IMAGE from docker/mujoco/Dockerfile"
    docker build --file "$SIM_ROOT/docker/mujoco/Dockerfile" \
      --build-arg "TIANJI_MUJOCO_VERSION=$VERSION" --tag "$IMAGE" "$SIM_ROOT"
  elif docker image inspect "$IMAGE" >/dev/null 2>&1; then
    log "using cached image $IMAGE"
  elif [[ "$IMAGE" == "$DEFAULT_IMAGE" ]]; then
    log "local image is absent; building $IMAGE"
    docker build --file "$SIM_ROOT/docker/mujoco/Dockerfile" \
      --build-arg "TIANJI_MUJOCO_VERSION=$VERSION" --tag "$IMAGE" "$SIM_ROOT"
  else
    log "deployment image is absent locally; pulling $IMAGE"
    docker pull "$IMAGE"
  fi
}

stop_managed() {
  require_managed_container
  if ! container_exists; then
    log "$CONTAINER is not present"
    return 0
  fi
  if container_running; then
    log "stopping $CONTAINER (timeout ${STOP_SECONDS}s)"
    if ! docker stop --time "$STOP_SECONDS" "$CONTAINER" >/dev/null; then
      warn "docker stop failed or was interrupted"
    fi
  fi
  if container_exists; then
    if container_running; then
      die "$CONTAINER is still running; refusing to force-kill it"
    fi
    docker rm "$CONTAINER" >/dev/null
  fi
}

run_twin() {
  local -a docker_args twin_args
  local run_pid=0 status=0 device_group
  require_managed_container
  if container_exists; then
    if container_running; then
      die "$CONTAINER is already running at $TWIN_IP; use --stop first"
    fi
    docker rm "$CONTAINER" >/dev/null
  fi

  docker_args=(
    --name "$CONTAINER"
    --label tianji.mujoco-twin=true
    --network "$NET" --ip "$TWIN_IP"
    --user "$(id -u):$(id -g)"
    --cap-drop ALL
    --security-opt no-new-privileges
    --stop-timeout "$STOP_SECONDS"
    --env HOME=/tmp
  )
  twin_args=(--bind-ip 0.0.0.0 --scene "$SCENE")

  if ((GUI == 1)); then
    [[ -n "${DISPLAY:-}" ]] || die "--gui requires DISPLAY"
    [[ -d /tmp/.X11-unix ]] || die "--gui requires /tmp/.X11-unix"
    docker_args+=(--env "DISPLAY=$DISPLAY" --env MUJOCO_GL=glfw \
      --volume /tmp/.X11-unix:/tmp/.X11-unix:ro)
    if [[ -n "${XAUTHORITY:-}" && -f "$XAUTHORITY" ]]; then
      docker_args+=(--env XAUTHORITY=/tmp/tianji-xauthority \
        --volume "$XAUTHORITY:/tmp/tianji-xauthority:ro")
    fi
    if [[ -d /dev/dri ]]; then
      docker_args+=(--device /dev/dri)
      for device_group in $(find /dev/dri -maxdepth 1 -type c -printf '%G\n' | sort -u); do
        docker_args+=(--group-add "$device_group")
      done
    fi
    twin_args+=(--gui)
  fi
  twin_args+=("${EXTRA_ARGS[@]}")

  log "starting isolated MuJoCo twin at $TWIN_IP:4729/udp (scene=$SCENE, gui=$GUI)"
  if ((DETACH == 1)); then
    docker run --detach --init --rm "${docker_args[@]}" "$IMAGE" "${twin_args[@]}" >/dev/null
    log "twin running; connect the isolated console to $TWIN_IP"
    log "stop with: $SCRIPT_DIR/$(basename "$0") --stop"
    return 0
  fi

  # Run the attached Docker client as a child so a signal sent specifically to
  # this wrapper (not the whole terminal process group) is forwarded as well.
  # shellcheck disable=SC2329  # invoked by INT/TERM traps
  stop_foreground_twin() {
    local signal=$1
    warn "signal received; asking the twin to shut down cleanly"
    if ((run_pid > 0)) && kill -0 "$run_pid" 2>/dev/null; then
      kill -"$signal" "$run_pid" 2>/dev/null || true
    fi
  }
  trap 'stop_foreground_twin INT' INT
  trap 'stop_foreground_twin TERM' TERM
  docker run --init --rm "${docker_args[@]}" "$IMAGE" "${twin_args[@]}" &
  run_pid=$!
  wait "$run_pid" || status=$?
  trap - INT TERM
  return "$status"
}

main() {
  parse_args "$@"
  if [[ "$ACTION" == help ]]; then
    usage
    return 0
  fi
  command -v docker >/dev/null 2>&1 || die "required command not found: docker"
  [[ "$STOP_SECONDS" =~ ^[0-9]+$ && "$STOP_SECONDS" -ge 5 ]] || \
    die "TIANJI_MUJOCO_STOP_SECONDS must be an integer >= 5"
  if [[ "$ACTION" == stop ]]; then
    stop_managed
    return 0
  fi
  ensure_image
  if [[ "$ACTION" == build-only ]]; then
    log "versioned image ready: $IMAGE"
    return 0
  fi
  ensure_network
  run_twin
}

main "$@"
