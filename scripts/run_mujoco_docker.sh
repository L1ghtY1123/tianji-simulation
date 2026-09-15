#!/usr/bin/env bash
# Build/run the self-contained MuJoCo twin on the same internal bridge as the
# isolated web console.  No host UDP port is published and no real-robot LAN
# route exists in the container.
set -Eeuo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
SIM_ROOT="$(cd -- "$SCRIPT_DIR/.." && pwd -P)"
BASE_ROOT="${TIANJI_BASE_ROOT:-$SIM_ROOT/../tianji_base}"
PICKPLACE_SCENE_ROOT="$BASE_ROOT/extensions/models/pickplace-scene"
MARVIN_MODEL_ROOT="$BASE_ROOT/extensions/models/marvin-model/resources/Marvin_M6_RAG100P_description"
readonly SCRIPT_DIR SIM_ROOT BASE_ROOT PICKPLACE_SCENE_ROOT MARVIN_MODEL_ROOT
readonly NET="${TIANJI_SIM_DOCKER_NETWORK:-marvin-sim-net}"
readonly SUBNET="${TIANJI_SIM_SUBNET:-172.30.0.0/24}"
readonly BRIDGE_IP="${TIANJI_SIM_BRIDGE_IP:-172.30.0.1}"
readonly TWIN_IP="${TIANJI_MUJOCO_IP:-172.30.0.3}"
# ========================================
# MODIFICATION START: connect physics to the Web-owned Scene Capability
# ========================================
readonly SCENE_HOST="${TIANJI_SIM_CONSOLE_IP:-172.30.0.2}"
readonly SCENE_PORT="${TIANJI_SCENE_PORT:-8000}"
# ========================================
# MODIFICATION END: connect physics to the Web-owned Scene Capability
# ========================================
readonly CONTAINER="${TIANJI_MUJOCO_CONTAINER:-marvin-mujoco-twin}"
VERSION="$(tr -d '[:space:]' <"$SIM_ROOT/docker/mujoco/VERSION")"
readonly VERSION
readonly DEFAULT_IMAGE="tianji-mujoco-twin:${VERSION}-cpu"
readonly IMAGE="${TIANJI_MUJOCO_IMAGE:-$DEFAULT_IMAGE}"
readonly STOP_SECONDS="${TIANJI_MUJOCO_STOP_SECONDS:-20}"
OWNER_UID="$(id -u)"
readonly OWNER_UID

ACTION=run
GUI=0
DETACH=0
BUILD=0
SCENE=pickplace
GPU_MODE="${TIANJI_MUJOCO_GPU:-auto}"
LIVE_SOURCE="${TIANJI_MUJOCO_LIVE_SOURCE:-1}"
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
Usage: $(basename "$0") [--gui|--headless] [--gpu auto|nvidia|dri|none]
       [--scene none|pickplace] [--detach]
       $(basename "$0") --build [other run options]
       $(basename "$0") --build-only
       $(basename "$0") --stop

Default: run the pickplace MuJoCo twin headless in the foreground, with live
source mounted from this checkout.  Ctrl-C is forwarded and the virtual
controller closes UDP :4729 cleanly.

  --gui                  open the MuJoCo GLFW viewer through host X11/XWayland
  --headless             no viewer (default)
  --gpu MODE             auto, nvidia, dri, or none (default: $GPU_MODE)
                         auto prefers the NVIDIA container runtime, then DRI
  --scene NAME           none or pickplace (default: pickplace)
  --detach               run in the background
  --build                rebuild $IMAGE before running
  --build-only           build the versioned image and exit
  --stop                 gracefully stop the managed twin container
  --help                 show this help
  --                     pass remaining arguments to run_digital_twin.py

The twin is $TWIN_IP on the internal Docker network.  Pair it with:
  scripts/sim_console_docker.sh --backend mujoco --with-curobo

Local visible development (physics keeps running after this shell returns):
  $(basename "$0") --gui --detach

Python/assets under $SIM_ROOT are mounted live by default, so editing them does
not require an image rebuild.  Rebuild only after changing Dockerfile or Python
dependencies.  Set TIANJI_MUJOCO_LIVE_SOURCE=0 to run the source baked into the
image instead.

Deployment override:
  TIANJI_MUJOCO_IMAGE=registry.example/tianji/mujoco-twin:TAG $(basename "$0")

Base checkout override:
  TIANJI_BASE_ROOT=/path/to/tianji_base
EOF
}

parse_args() {
  while (($#)); do
    case "$1" in
      --gui) GUI=1; shift ;;
      --headless) GUI=0; shift ;;
      --gpu)
        (($# >= 2)) || die "--gpu requires auto, nvidia, dri, or none"
        GPU_MODE=$2
        shift 2
        ;;
      --gpu=*) GPU_MODE=${1#*=}; shift ;;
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

nvidia_runtime_available() {
  command -v nvidia-smi >/dev/null 2>&1 && \
    nvidia-smi -L >/dev/null 2>&1 && \
    docker info --format '{{json .Runtimes}}' 2>/dev/null | grep -q '"nvidia"'
}

configure_gpu() {
  local array_name=$1 selected=$GPU_MODE device_gid
  local -n args_ref="$array_name"

  if [[ "$selected" == auto ]]; then
    if nvidia_runtime_available; then
      selected=nvidia
    elif [[ -d /dev/dri ]]; then
      selected=dri
    else
      selected=none
    fi
  fi

  case "$selected" in
    nvidia)
      nvidia_runtime_available || \
        die "NVIDIA GPU requested, but nvidia-smi or Docker's nvidia runtime is unavailable"
      args_ref+=(
        --gpus "${TIANJI_MUJOCO_GPUS:-all}"
        --env "NVIDIA_DRIVER_CAPABILITIES=${TIANJI_NVIDIA_DRIVER_CAPABILITIES:-graphics,display,utility,compute}"
      )
      log "GPU passthrough: NVIDIA (${TIANJI_MUJOCO_GPUS:-all})"
      ;;
    dri)
      [[ -d /dev/dri ]] || die "DRI GPU requested, but /dev/dri is unavailable"
      args_ref+=(--device /dev/dri)
      while IFS= read -r device_gid; do
        [[ -n "$device_gid" ]] && args_ref+=(--group-add "$device_gid")
      done < <(find /dev/dri -maxdepth 1 -type c -printf '%G\n' | sort -u)
      log "GPU passthrough: DRI"
      ;;
    none)
      log "GPU passthrough: disabled by request"
      ;;
    *)
      die "GPU mode must be auto, nvidia, dri, or none (got: $GPU_MODE)"
      ;;
  esac
}

container_exists() {
  docker container inspect "$CONTAINER" >/dev/null 2>&1
}

container_running() {
  [[ "$(docker container inspect --format '{{.State.Running}}' "$CONTAINER" 2>/dev/null || true)" == true ]]
}

container_managed() {
  local labels
  labels="$(docker container inspect --format \
    '{{index .Config.Labels "tianji.mujoco-twin"}} {{index .Config.Labels "tianji.mujoco-twin.owner-uid"}}' \
    "$CONTAINER" 2>/dev/null || true)"
  [[ "$labels" == "true $OWNER_UID" ]]
}

require_managed_container() {
  if container_exists && ! container_managed; then
    die "container name $CONTAINER is unmanaged or belongs to another owner; refusing to modify it"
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

require_pickplace_scene_root() {
  [[ -f "$PICKPLACE_SCENE_ROOT/scene_runtime/__init__.py" ]] || \
    die "pick-place scene runtime not found at $PICKPLACE_SCENE_ROOT"
  [[ -f "$MARVIN_MODEL_ROOT/Marvin_M6_RAG100P_relpath.urdf" ]] || \
    die "Marvin camera model not found at $MARVIN_MODEL_ROOT"
}

ensure_image() {
  if ((BUILD == 1)); then
    require_pickplace_scene_root
    log "building $IMAGE from docker/mujoco/Dockerfile"
    docker build --file "$SIM_ROOT/docker/mujoco/Dockerfile" \
      --build-context "tianji_base=$BASE_ROOT" \
      --build-arg "TIANJI_MUJOCO_VERSION=$VERSION" --tag "$IMAGE" "$SIM_ROOT"
  elif docker image inspect "$IMAGE" >/dev/null 2>&1; then
    log "using cached image $IMAGE"
  elif [[ "$IMAGE" == "$DEFAULT_IMAGE" ]]; then
    require_pickplace_scene_root
    log "local image is absent; building $IMAGE"
    docker build --file "$SIM_ROOT/docker/mujoco/Dockerfile" \
      --build-context "tianji_base=$BASE_ROOT" \
      --build-arg "TIANJI_MUJOCO_VERSION=$VERSION" --tag "$IMAGE" "$SIM_ROOT"
  else
    log "deployment image is absent locally; pulling $IMAGE"
    docker pull "$IMAGE"
  fi
}

stop_managed() {
  local remove_error attempt
  require_managed_container
  if ! container_exists; then
    log "$CONTAINER is not present"
    return 0
  fi
  if container_running; then
    log "stopping $CONTAINER (timeout ${STOP_SECONDS}s)"
    if ! docker stop --timeout "$STOP_SECONDS" "$CONTAINER" >/dev/null; then
      warn "docker stop failed or was interrupted"
    fi
  fi
  if container_exists; then
    if container_running; then
      die "$CONTAINER is still running; refusing to force-kill it"
    fi
    # --rm cleanup is asynchronous: inspect can still see a container whose
    # removal is already in progress. Wait for absence, without force removal.
    if ! remove_error="$(docker rm "$CONTAINER" 2>&1)"; then
      for ((attempt=0; attempt<40; attempt++)); do
        if ! container_exists; then
          return 0
        fi
        sleep 0.25
      done
      if container_exists; then
        die "failed to remove stopped container $CONTAINER: $remove_error"
      fi
    fi
  fi
}

run_twin() {
  local -a docker_args twin_args
  local run_pid=0 status=0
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
    --label "tianji.mujoco-twin.owner-uid=$OWNER_UID"
    --network "$NET" --ip "$TWIN_IP"
    --user "$(id -u):$(id -g)"
    --cap-drop ALL
    --security-opt no-new-privileges
    --stop-timeout "$STOP_SECONDS"
    --env HOME=/tmp
    # 容器以宿主 UID 运行,镜像 /etc/passwd 无此 UID;设 USER/LOGNAME 让
    # getpass.getuser()(torch 等库 import 时会调)不落到 pwd.getpwuid 而失败。
    --env USER="$(id -un)"
    --env LOGNAME="$(id -un)"
    --env "NO_PROXY=localhost,127.0.0.1,::1,$SCENE_HOST"
    --env "no_proxy=localhost,127.0.0.1,::1,$SCENE_HOST"
  )
  # ========================================
  # MODIFICATION START: consume canonical scene from the Web Extension
  # ========================================
  twin_args=(
    --bind-ip 0.0.0.0
    --scene "$SCENE"
    --scene-host "$SCENE_HOST"
    --scene-port "$SCENE_PORT"
  )
  # ========================================
  # MODIFICATION END: consume canonical scene from the Web Extension
  # ========================================

  configure_gpu docker_args

  if [[ "$LIVE_SOURCE" == 1 ]]; then
    require_pickplace_scene_root
    docker_args+=(
      --label tianji.mujoco-twin.source=live
      --volume "$SIM_ROOT:$SIM_ROOT:ro"
      --volume "$PICKPLACE_SCENE_ROOT:/opt/tianji-base/extensions/models/pickplace-scene:ro"
      --volume "$MARVIN_MODEL_ROOT:/opt/tianji-base/extensions/models/marvin-model/resources/Marvin_M6_RAG100P_description:ro"
      --workdir "$SIM_ROOT"
      --env TIANJI_BASE_ROOT=/opt/tianji-base
      --env PYTHONPATH=/opt/tianji-base/extensions/models/pickplace-scene
    )
    log "source: live mount from $SIM_ROOT (Python edits need no rebuild)"
  else
    docker_args+=(--label tianji.mujoco-twin.source=image)
    log "source: image-baked copy"
  fi

  if ((GUI == 1)); then
    [[ -n "${DISPLAY:-}" ]] || die "--gui requires DISPLAY"
    [[ -d /tmp/.X11-unix ]] || die "--gui requires /tmp/.X11-unix"
    docker_args+=(--env "DISPLAY=$DISPLAY" --env MUJOCO_GL=glfw \
      --volume /tmp/.X11-unix:/tmp/.X11-unix:ro)
    if [[ -n "${XAUTHORITY:-}" && -f "$XAUTHORITY" ]]; then
      docker_args+=(--env XAUTHORITY=/tmp/tianji-xauthority \
        --volume "$XAUTHORITY:/tmp/tianji-xauthority:ro")
    fi
    twin_args+=(--gui)
  fi
  twin_args+=("${EXTRA_ARGS[@]}")

  log "starting isolated MuJoCo twin at $TWIN_IP:4729/udp (scene=$SCENE, gui=$GUI)"
  if ((DETACH == 1)); then
    # Keep exit state and bounded logs if the GUI/backend exits unexpectedly.
    # Explicit --stop still removes the owned container.
    docker run --detach --init --log-driver json-file \
      --log-opt max-size=10m --log-opt max-file=2 \
      "${docker_args[@]}" "$IMAGE" "${twin_args[@]}" >/dev/null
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
  [[ "$LIVE_SOURCE" == 0 || "$LIVE_SOURCE" == 1 ]] || \
    die "TIANJI_MUJOCO_LIVE_SOURCE must be 0 or 1"
  [[ "$GPU_MODE" == auto || "$GPU_MODE" == nvidia || "$GPU_MODE" == dri || \
     "$GPU_MODE" == none ]] || \
    die "GPU mode must be auto, nvidia, dri, or none (got: $GPU_MODE)"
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
