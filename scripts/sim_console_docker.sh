#!/usr/bin/env bash
# Run a SIM-ONLY console in Docker while the host console remains
# available for the real robot.
#
# Safety properties (load-bearing):
#   1. The container has its own network namespace, so the vendor SDK gets an
#      isolated UDP :4730 state socket.
#   2. The Docker network is --internal.  The container can reach the host-side
#      twin at its configured bridge gateway, but has no route to the real robot
#      LAN.
#   3. In Isaac camera mode, its server stays on a configured loopback port.  A
#      managed socat process exposes it only on this instance's internal bridge
#      address.  MuJoCo/robot-only mode starts no proxy and never waits for an
#      Isaac service.
#
# Defaults (shared-workstation profiles override the subnet and host port):
#   sim console UI:            http://172.30.0.2:8000
#   robot IP entered in UI:    172.30.0.1 (host Isaac) / 172.30.0.3 (MuJoCo)
#   Isaac recorder endpoint:   127.0.0.1:8765 -> 172.30.0.1:8765 (bridge only)
set -Eeuo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
SIM_ROOT="$(cd -- "$SCRIPT_DIR/.." && pwd -P)"
WORKSPACE_ROOT="$(cd -- "$SIM_ROOT/.." && pwd -P)"
readonly SCRIPT_DIR SIM_ROOT WORKSPACE_ROOT
readonly BASE_ROOT="${TIANJI_BASE_ROOT:-$WORKSPACE_ROOT/tianji_base}"
CONSOLE_RUNTIME=legacy
if [[ -f "$BASE_ROOT/tianji_web/__main__.py" ]]; then
  CONSOLE_RUNTIME=extension
fi
readonly CONSOLE_RUNTIME
# ========================================
# MODIFICATION START: locate the checked-out cuRobo V2 Python package
# ========================================
CUROBO_ROOT="${TIANJI_CUROBO_ROOT:-}"
if [[ -z "$CUROBO_ROOT" ]]; then
  for candidate in "$WORKSPACE_ROOT/curobo" "$WORKSPACE_ROOT/../curobo"; do
    if [[ -f "$candidate/curobo/types.py" ]]; then
      CUROBO_ROOT="$(cd -- "$candidate" && pwd -P)"
      break
    fi
  done
fi
CUROBO_ROOT="${CUROBO_ROOT:-$WORKSPACE_ROOT/curobo}"
readonly CUROBO_ROOT
readonly CUROBO_PYTHON_ROOT=/opt/tianji-curobo
CUROBO_MOUNT_ARGS=()
CUROBO_ENV_ARGS=()
# ========================================
# MODIFICATION END: locate the checked-out cuRobo V2 Python package
# ========================================

# 团队约定:TNAS 挂载存在时,LeRobot 采集数据默认直写 NAS(PC 不留数据)。
# 显式 export TIANJI_DATA_DIR 可覆盖;NAS 未挂载则数据落在 checkout 的 data/。
NAS_DATA_DEFAULT=/mnt/tnas/tianji-data
if [[ -z "${TIANJI_DATA_DIR:-}" ]] && mkdir -p "$NAS_DATA_DEFAULT/collected" 2>/dev/null \
   && [[ -w "$NAS_DATA_DEFAULT/collected" ]]; then
    TIANJI_DATA_DIR="$NAS_DATA_DEFAULT"
fi
DATA_MOUNT_ARGS=()
if [[ -n "${TIANJI_DATA_DIR:-}" ]]; then
    DATA_MOUNT_ARGS=(--volume "$(realpath -e -- "$TIANJI_DATA_DIR"):$BASE_ROOT/data:rw")
    printf '[sim-console] 数据目录 -> %s (挂载到容器内 %s/data)\n' "$TIANJI_DATA_DIR" "$BASE_ROOT"
fi

readonly NET="${TIANJI_SIM_DOCKER_NETWORK:-marvin-sim-net}"
readonly SUBNET="${TIANJI_SIM_SUBNET:-172.30.0.0/24}"
readonly BRIDGE_IP="${TIANJI_SIM_BRIDGE_IP:-172.30.0.1}"
readonly CONTAINER_IP="${TIANJI_SIM_CONSOLE_IP:-172.30.0.2}"
readonly MUJOCO_IP="${TIANJI_MUJOCO_IP:-172.30.0.3}"
readonly CONTAINER="${TIANJI_SIM_DOCKER_CONTAINER:-marvin-web-sim}"
readonly IMAGE_OVERRIDE="${TIANJI_SIM_DOCKER_IMAGE:-}"
# ========================================
# MODIFICATION START: invalidate containers that lack the cuRobo V2 source mount
# ========================================
readonly RUNTIME_SCHEMA="full-image-live-source-v3-$CONSOLE_RUNTIME"
# ========================================
# MODIFICATION END: invalidate containers that lack the cuRobo V2 source mount
# ========================================
IMAGE="$IMAGE_OVERRIDE"
ENABLE_CUROBO=0
CUROBO_GPU=""
RUN_USER="$(id -un)"
OWNER_UID="$(id -u)"
readonly RUN_USER OWNER_UID
readonly WEB_PORT=8000
readonly CAMERA_PORT="${TIANJI_SIM_CAMERA_PORT:-8765}"
readonly HOST_CAMERA_PORT="${TIANJI_ISAAC_CAMERA_PORT:-$CAMERA_PORT}"
readonly CAMERA_URL="http://$BRIDGE_IP:$CAMERA_PORT"
readonly MUJOCO_CAMERA_URL="http://$MUJOCO_IP:${TIANJI_MUJOCO_CAMERA_PORT:-8766}"
readonly HOST_CAMERA_HEALTH="http://127.0.0.1:$HOST_CAMERA_PORT/v1/health"
readonly PROXY_CAMERA_HEALTH="$CAMERA_URL/v1/health"
if [[ "$CONSOLE_RUNTIME" == extension ]]; then
  WEB_HEALTH="http://$CONTAINER_IP:$WEB_PORT/api/core/v1/health"
else
  WEB_HEALTH="http://$CONTAINER_IP:$WEB_PORT/api/health"
fi
readonly WEB_HEALTH
readonly INSTANCE="${TIANJI_SIM_INSTANCE:-default}"

ACTION=start
BACKEND="${TIANJI_SIM_BACKEND:-isaac}"
CAMERA_MODE="${TIANJI_SIM_CAMERA_MODE:-auto}"
ROBOT_IP=""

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
readonly PROXY_PID_FILE="$STATE_DIR/camera-proxy.pid"
readonly PROXY_LOG="$STATE_DIR/camera-proxy.log"
readonly ISAAC_OWNER_FILE="$STATE_DIR/isaac-twin.owner"
readonly PROXY_OWNER_FILE="$STATE_DIR/camera-proxy.owner"
readonly PROXY_LISTEN="TCP4-LISTEN:$CAMERA_PORT,bind=$BRIDGE_IP,reuseaddr,fork"
readonly PROXY_TARGET="TCP4:127.0.0.1:$HOST_CAMERA_PORT"
readonly PROXY_WATCHDOG="$SCRIPT_DIR/camera_proxy_watchdog.sh"

readonly CAMERA_WAIT_SECONDS="${TIANJI_CAMERA_WAIT_SECONDS:-30}"
# ========================================
# MODIFICATION START: cover the local cuRobo service startup budget
# ========================================
readonly WEB_WAIT_SECONDS="${TIANJI_WEB_WAIT_SECONDS:-180}"
# ========================================
# MODIFICATION END: cover the local cuRobo service startup budget
# ========================================
readonly WEB_STOP_SECONDS="${TIANJI_WEB_STOP_SECONDS:-150}"

STARTED_PROXY=0
STARTED_CONTAINER=0
STARTUP_COMPLETE=0

log() {
  printf '[sim-console] %s\n' "$*"
}

warn() {
  printf '[sim-console] warning: %s\n' "$*" >&2
}

die() {
  printf '[sim-console] error: %s\n' "$*" >&2
  exit 1
}

usage() {
  local image_description
  if [[ "$CONSOLE_RUNTIME" == extension ]]; then
    image_description=${IMAGE_OVERRIDE:-'jodell-console:0.2.0'}
  else
    image_description=${IMAGE_OVERRIDE:-'tianji-base-console:<docker/VERSION>-cpu'}
  fi
  # ========================================
  # MODIFICATION START: document the cuRobo V2 source override
  # ========================================
  cat <<EOF
Usage: $(basename "$0") [--backend isaac|mujoco] [--camera-mode isaac|mujoco|none]
       $(basename "$0") --stop
       $(basename "$0") --stop-camera-proxy

With no argument, preserve the collector default: an isolated console for a
host Isaac twin, with its bridge-only camera proxy. MuJoCo uses the three-view
RGBD endpoint on its isolated container; no Isaac endpoint is required.

  --backend isaac|mujoco    twin used by this console (default: isaac)
  --with-curobo             用 cuRobo GPU 镜像并挂载 GPU（仿真也能用 cuRobo 规划）
  --camera-mode isaac|mujoco|none  camera source; default follows backend
                            (isaac -> isaac, mujoco -> none)
  --stop                    stop/remove $CONTAINER and managed camera proxy
  --stop-camera-proxy       stop only this instance's managed camera proxy
  --help                    show this help

Examples:
  $(basename "$0")
  $(basename "$0") --backend isaac --camera-mode none
  $(basename "$0") --backend mujoco

Optional environment overrides:
  TIANJI_BASE_ROOT             tianji_base checkout (default: $BASE_ROOT)
  TIANJI_CUROBO_ROOT           cuRobo V2 checkout (default: $CUROBO_ROOT)
  TIANJI_SIM_BACKEND           isaac or mujoco
  TIANJI_SIM_CAMERA_MODE       auto, isaac, mujoco, or none
  TIANJI_SIM_ROBOT_IP          IP shown for the twin (advanced override)
  TIANJI_SIM_DOCKER_IMAGE      full console/collector image (default: $image_description)
  TIANJI_SIM_DOCKER_NETWORK    per-user Docker network name
  TIANJI_SIM_INSTANCE          per-user proxy/lock state key
  TIANJI_SIM_SUBNET            per-user subnet (default: $SUBNET)
  TIANJI_SIM_BRIDGE_IP         subnet gateway / host-twin IP
  TIANJI_SIM_CONSOLE_IP        console container IP
  TIANJI_MUJOCO_IP             MuJoCo twin container IP
  TIANJI_ISAAC_CAMERA_PORT     host Isaac camera port (default: $HOST_CAMERA_PORT)
  TIANJI_SIM_CAMERA_PORT       internal proxy camera port (default: $CAMERA_PORT)
  TIANJI_CAMERA_WAIT_SECONDS   Isaac camera readiness timeout (default: 30)
  TIANJI_WEB_WAIT_SECONDS      Web console readiness timeout (default: 180)
  TIANJI_WEB_STOP_SECONDS      graceful recorder shutdown timeout (default: 150)
EOF
  # ========================================
  # MODIFICATION END: document the cuRobo V2 source override
  # ========================================
}

resolve_image() {
  local version version_file="$BASE_ROOT/docker/VERSION"
  if [[ -n "$IMAGE" ]]; then
    return 0
  fi
  [[ -r "$version_file" ]] || \
    die "base console image version not found at $version_file"
  IFS= read -r version <"$version_file" || \
    die "could not read base console image version from $version_file"
  [[ "$version" =~ ^[A-Za-z0-9][A-Za-z0-9._-]*$ ]] || \
    die "invalid base console image version in $version_file: $version"
  if [[ "$CONSOLE_RUNTIME" == extension ]]; then
    IMAGE="jodell-console:0.2.0"
  else
    IMAGE="tianji-base-console:${version}-cpu"
  fi
  if ((ENABLE_CUROBO == 1)); then
    CUROBO_GPU=1
    # ========================================
    # MODIFICATION START: mount cuRobo V2 instead of the stale image package
    # ========================================
    [[ -f "$CUROBO_ROOT/curobo/types.py" ]] || \
      die "stable cuRobo V2 source not found (set TIANJI_CUROBO_ROOT)"
    CUROBO_MOUNT_ARGS=(
      --volume "$CUROBO_ROOT/curobo:$CUROBO_PYTHON_ROOT/curobo:ro"
    )
    CUROBO_ENV_ARGS=(
      --env "PYTHONPATH=$CUROBO_PYTHON_ROOT:$BASE_ROOT"
    )
    if [[ "$CONSOLE_RUNTIME" == extension ]]; then
      # The Core/Extension app and all planning integration come from BASE_ROOT;
      # only the stable user's cuRobo V2 Python package overrides the old image.
      log "cuRobo: using stable V2 source $CUROBO_ROOT with architecture image $IMAGE"
    else
      IMAGE="tianji-base-console:${version}-curobo"
      log "cuRobo: using GPU image $IMAGE + V2 source $CUROBO_ROOT"
    fi
    # ========================================
    # MODIFICATION END: mount cuRobo V2 instead of the stale image package
    # ========================================
  fi
}

parse_args() {
  while (($#)); do
    case "$1" in
      --backend)
        (($# >= 2)) || die "--backend requires isaac or mujoco"
        BACKEND=$2
        shift 2
        ;;
      --backend=*)
        BACKEND=${1#*=}
        shift
        ;;
      --camera-mode)
        (($# >= 2)) || die "--camera-mode requires isaac, mujoco, or none"
        CAMERA_MODE=$2
        shift 2
        ;;
      --camera-mode=*)
        CAMERA_MODE=${1#*=}
        shift
        ;;
      --with-curobo)
        ENABLE_CUROBO=1
        shift
        ;;
      --stop)
        ACTION=stop
        shift
        ;;
      --stop-camera-proxy)
        ACTION=proxy-stop
        shift
        ;;
      --help|-h)
        ACTION=help
        shift
        ;;
      *)
        usage >&2
        die "unknown argument: $1"
        ;;
    esac
  done

  # Stop/help must remain usable even if a start-only environment override is
  # stale or malformed.
  if [[ "$ACTION" == stop || "$ACTION" == proxy-stop || "$ACTION" == help ]]; then
    return 0
  fi

  [[ "$BACKEND" == isaac || "$BACKEND" == mujoco ]] || \
    die "backend must be isaac or mujoco (got: $BACKEND)"
  if [[ "$CAMERA_MODE" == auto ]]; then
    if [[ "$BACKEND" == isaac ]]; then
      CAMERA_MODE=isaac
    else
      CAMERA_MODE=mujoco
    fi
  fi
  [[ "$CAMERA_MODE" == isaac || "$CAMERA_MODE" == mujoco || "$CAMERA_MODE" == none ]] || \
    die "camera mode must be auto, isaac, mujoco, or none (got: $CAMERA_MODE)"

  if [[ "$BACKEND" == mujoco && "$CAMERA_MODE" == isaac ]]; then
    die "MuJoCo requires --camera-mode mujoco or none"
  fi
  if [[ "$CAMERA_MODE" == mujoco && ( "$BACKEND" != mujoco || "$CONSOLE_RUNTIME" == legacy ) ]]; then
    die "MuJoCo cameras require the MuJoCo backend and extension console runtime"
  fi
  if [[ -n "${TIANJI_SIM_ROBOT_IP:-}" ]]; then
    ROBOT_IP=$TIANJI_SIM_ROBOT_IP
  elif [[ "$BACKEND" == mujoco ]]; then
    ROBOT_IP=$MUJOCO_IP
  else
    ROBOT_IP=$BRIDGE_IP
  fi
}

require_command() {
  command -v "$1" >/dev/null 2>&1 || die "required command not found: $1"
}

json_true() {
  local key=$1
  python3 -c 'import json,sys; d=json.load(sys.stdin); raise SystemExit(0 if d.get(sys.argv[1]) is True else 1)' "$key"
}

curl_json() {
  curl --noproxy '*' --silent --show-error --fail \
    --connect-timeout 1 --max-time 2 "$1"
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
    '{{index .Config.Labels "tianji.sim-console"}} {{index .Config.Labels "tianji.sim-console.owner-uid"}} {{index .Config.Labels "tianji.sim-console.instance"}}' \
    "$CONTAINER" 2>/dev/null || true)"
  [[ "$labels" == "true $OWNER_UID $INSTANCE" ]]
}

require_managed_container() {
  if container_exists && ! container_managed; then
    die "container name $CONTAINER is unmanaged or belongs to another owner/instance; refusing to modify it"
  fi
}

managed_proxy_pid() {
  local pid cmdline pgid
  [[ -r "$PROXY_PID_FILE" ]] || return 1
  read -r pid <"$PROXY_PID_FILE" || return 1
  [[ "$pid" =~ ^[0-9]+$ && -r "/proc/$pid/cmdline" ]] || return 1
  cmdline="$(tr '\0' ' ' <"/proc/$pid/cmdline")"
  if [[ "$cmdline" == *"$PROXY_WATCHDOG"* ]]; then
    [[ "$cmdline" == *"$PROXY_LISTEN"* && "$cmdline" == *"$PROXY_TARGET"* && \
       "$cmdline" == *"$HOST_CAMERA_HEALTH"* ]] || return 1
  else
    # Backward-compatible cleanup for an exact socat process created by the
    # previous launcher.  A listener without this trusted PID file is refused.
    [[ "$cmdline" == *socat* && "$cmdline" == *"$PROXY_LISTEN"* && \
       "$cmdline" == *"$PROXY_TARGET"* ]] || return 1
  fi
  pgid="$(ps -o pgid= -p "$pid" 2>/dev/null | tr -d '[:space:]')"
  [[ "$pgid" == "$pid" ]] || return 1
  printf '%s\n' "$pid"
}

exact_orphan_proxy_pid() {
  local line pid cmdline owner pgid
  command -v ss >/dev/null 2>&1 || return 1
  while IFS= read -r line; do
    [[ "$line" =~ pid=([0-9]+) ]] || continue
    pid=${BASH_REMATCH[1]}
    [[ -r "/proc/$pid/cmdline" ]] || continue
    owner="$(stat -c '%u' "/proc/$pid" 2>/dev/null || true)"
    [[ "$owner" == "$(id -u)" ]] || continue
    cmdline="$(tr '\0' ' ' <"/proc/$pid/cmdline")"
    [[ "$cmdline" == "socat $PROXY_LISTEN $PROXY_TARGET " ]] || continue
    pgid="$(ps -o pgid= -p "$pid" 2>/dev/null | tr -d '[:space:]')"
    [[ "$pgid" == "$pid" ]] || continue
    printf '%s\n' "$pid"
    return 0
  done < <(bridge_listener)
  return 1
}

terminate_proxy_pid() {
  local pid=$1 i

  log "stopping camera proxy process group $pid"
  kill -TERM -- "-$pid" 2>/dev/null || true
  for ((i = 0; i < 50; i++)); do
    kill -0 "$pid" 2>/dev/null || break
    sleep 0.1
  done
  if kill -0 "$pid" 2>/dev/null; then
    warn "camera proxy did not exit after 5 seconds; killing its managed process group"
    kill -KILL -- "-$pid" 2>/dev/null || true
  fi
  rm -f -- "$PROXY_PID_FILE" "$PROXY_OWNER_FILE"
}

stop_proxy() {
  local pid
  if pid="$(managed_proxy_pid)"; then
    terminate_proxy_pid "$pid"
    return 0
  fi
  if [[ -e "$PROXY_PID_FILE" ]]; then
    warn "removing stale/untrusted proxy PID file without signalling a process"
    rm -f -- "$PROXY_PID_FILE"
  fi
  if pid="$(exact_orphan_proxy_pid)"; then
    warn "adopting and retiring exact orphan camera proxy process $pid"
    terminate_proxy_pid "$pid"
  else
    log "camera proxy is not running"
    rm -f -- "$PROXY_OWNER_FILE"
  fi
}

print_proxy_diagnostics() {
  local payload
  printf '%s\n' "--- internal camera listener :$CAMERA_PORT ---" >&2
  ss -ltnp "sport = :$CAMERA_PORT" >&2 || true
  if [[ "$HOST_CAMERA_PORT" != "$CAMERA_PORT" ]]; then
    printf '%s\n' "--- host Isaac camera listener :$HOST_CAMERA_PORT ---" >&2
    ss -ltnp "sport = :$HOST_CAMERA_PORT" >&2 || true
  fi
  printf '%s\n' "--- Isaac camera health (loopback :$HOST_CAMERA_PORT) ---" >&2
  if payload="$(curl_json "$HOST_CAMERA_HEALTH" 2>&1)"; then
    printf '%s\n' "$payload" >&2
  else
    printf '%s\n' "$payload" >&2
  fi
  printf '%s\n' '--- camera proxy log ---' >&2
  if [[ -s "$PROXY_LOG" ]]; then
    tail -n 40 "$PROXY_LOG" >&2
  else
    printf '%s\n' '(empty)' >&2
  fi
}

print_container_diagnostics() {
  local state
  printf '%s\n' '--- Docker container state ---' >&2
  state="$(docker container inspect --format \
    'status={{.State.Status}} exit={{.State.ExitCode}} error={{.State.Error}}' \
    "$CONTAINER" 2>/dev/null || true)"
  printf '%s\n' "${state:-(container absent)}" >&2
  printf '%s\n' '--- marvin_web container log ---' >&2
  docker logs --tail 120 "$CONTAINER" >&2 2>/dev/null || true
  if [[ "$CAMERA_MODE" == isaac ]]; then
    print_proxy_diagnostics
  fi
}

stop_container_gracefully() {
  if ! container_running; then
    return 0
  fi
  log "stopping $CONTAINER (up to $WEB_STOP_SECONDS seconds for recorder finalization)"
  if ! docker stop --timeout "$WEB_STOP_SECONDS" "$CONTAINER" >/dev/null; then
    warn "docker stop was interrupted or failed; checking container state before removal"
  fi
  if container_running; then
    warn "$CONTAINER is still running; leaving it intact rather than forcing recorder data loss"
    return 1
  fi
}

cleanup_failed_start() {
  local status=$?
  if ((status != 0 && STARTUP_COMPLETE == 0)); then
    warn "startup failed; cleaning up only resources created by this invocation"
    if ((STARTED_CONTAINER == 1)); then
      print_container_diagnostics
      if stop_container_gracefully; then
        docker rm "$CONTAINER" >/dev/null 2>&1 || true
      fi
    fi
    if ((STARTED_PROXY == 1)); then
      stop_proxy
    fi
  fi
  return "$status"
}

ensure_state_dir() {
  if [[ -L "$STATE_DIR" ]]; then
    die "refusing symlinked runtime directory: $STATE_DIR"
  fi
  mkdir -p -- "$STATE_DIR"
  [[ -O "$STATE_DIR" ]] || die "runtime directory is not owned by the current user: $STATE_DIR"
  chmod 700 "$STATE_DIR"
  exec 9>"$STATE_DIR/lifecycle.lock"
  flock -n 9 || die "another sim_console_docker.sh invocation is active"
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
  [[ "$internal" == true ]] || die "network $NET is not internal; refusing unsafe sim console"
  [[ "$ipam" == "$SUBNET $BRIDGE_IP" ]] || \
    die "network $NET has '$ipam', expected '$SUBNET $BRIDGE_IP'"
}

wait_for_isaac_camera() {
  local deadline payload last='no response'
  deadline=$((SECONDS + CAMERA_WAIT_SECONDS))
  log "waiting for Isaac cameras at $HOST_CAMERA_HEALTH"
  while ((SECONDS <= deadline)); do
    if payload="$(curl_json "$HOST_CAMERA_HEALTH" 2>/dev/null)"; then
      last=$payload
      if printf '%s' "$payload" | json_true ready 2>/dev/null; then
        log "Isaac camera source ready: $payload"
        return 0
      fi
    fi
    sleep 0.5
  done
  warn "Isaac camera source did not become ready: $last"
  print_proxy_diagnostics
  die "start the matching Isaac launch first; its camera server should bind to 127.0.0.1:$HOST_CAMERA_PORT"
}

bridge_listener() {
  ss -H -ltnp "sport = :$CAMERA_PORT" 2>/dev/null | \
    awk -v endpoint="$BRIDGE_IP:$CAMERA_PORT" '$4 == endpoint {print}'
}

start_proxy() {
  local pid payload listener deadline isaac_owner=''
  if pid="$(managed_proxy_pid)"; then
    log "reusing managed camera proxy process group $pid"
  else
    if [[ -e "$PROXY_PID_FILE" ]]; then
      warn "discarding stale/untrusted proxy PID file"
      rm -f -- "$PROXY_PID_FILE"
    fi
    rm -f -- "$PROXY_OWNER_FILE"
    if pid="$(exact_orphan_proxy_pid)"; then
      warn "retiring exact orphan camera proxy process $pid before restart"
      terminate_proxy_pid "$pid"
    fi
    listener="$(bridge_listener)"
    if [[ -n "$listener" ]]; then
      printf '%s\n' "$listener" >&2
      die "$BRIDGE_IP:$CAMERA_PORT is already owned by an unmanaged listener; refusing to replace it"
    fi

    : >"$PROXY_LOG"
    log "proxying Isaac cameras only on $BRIDGE_IP:$CAMERA_PORT"
    # The long-lived proxy must not inherit the lifecycle lock; otherwise it
    # would permanently lock out repeat-start and --stop invocations.
    setsid "$PROXY_WATCHDOG" "$PROXY_LISTEN" "$PROXY_TARGET" \
      "$HOST_CAMERA_HEALTH" "$PROXY_PID_FILE" 9>&- >>"$PROXY_LOG" 2>&1 &
    pid=$!
    printf '%s\n' "$pid" >"$PROXY_PID_FILE"
    if [[ -r "$ISAAC_OWNER_FILE" && ! -L "$ISAAC_OWNER_FILE" ]]; then
      IFS= read -r isaac_owner <"$ISAAC_OWNER_FILE" || true
    fi
    if [[ -n "$isaac_owner" ]]; then
      printf '%s\n' "$isaac_owner" >"$PROXY_OWNER_FILE"
      chmod 600 "$PROXY_OWNER_FILE"
    fi
    STARTED_PROXY=1
  fi

  deadline=$((SECONDS + 5))
  while ((SECONDS <= deadline)); do
    if ! kill -0 "$pid" 2>/dev/null; then
      print_proxy_diagnostics
      die "camera proxy exited during startup"
    fi
    if payload="$(curl_json "$PROXY_CAMERA_HEALTH" 2>/dev/null)" && \
       printf '%s' "$payload" | json_true ready 2>/dev/null; then
      log "bridge camera proxy ready: $payload"
      return 0
    fi
    sleep 0.2
  done
  print_proxy_diagnostics
  die "camera proxy did not become reachable at $PROXY_CAMERA_HEALTH"
}

ensure_image() {
  if docker image inspect "$IMAGE" >/dev/null 2>&1; then
    log "using cached image $IMAGE"
  elif [[ -n "$IMAGE_OVERRIDE" ]]; then
    log "overridden image $IMAGE is not cached; pulling it before joining the internal network"
    docker pull "$IMAGE"
  elif [[ "$CONSOLE_RUNTIME" == extension ]]; then
    local image_helper="$BASE_ROOT/scripts/lib/ensure_registry_image.sh"
    [[ -r "$image_helper" ]] || \
      die "architecture image is not cached and registry helper is missing: $image_helper"
    # shellcheck source=/dev/null
    source "$image_helper"
    tianji_ensure_image "$IMAGE" || \
      die "could not obtain architecture console image $IMAGE"
  else
    local image_helper="$BASE_ROOT/scripts/console_image_bundle.sh"
    [[ -x "$image_helper" ]] || \
      die "base console image is not cached and build helper is missing: $image_helper"
    log "building full dependency image $IMAGE from $BASE_ROOT"
    "$image_helper" build full "$IMAGE"
  fi
}

check_base_checkout() {
  local required
  [[ -d "$BASE_ROOT" ]] || die "tianji_base not found at $BASE_ROOT (set TIANJI_BASE_ROOT to override)"
  if [[ "$CONSOLE_RUNTIME" == extension ]]; then
    for required in \
      "$BASE_ROOT/tianji_web/__main__.py" \
      "$BASE_ROOT/extensions/adapters/marvin/vendor_sdk/libMarvinSDK.so" \
      "$BASE_ROOT/extensions/adapters/marvin/vendor_sdk/libKine.so"; do
      [[ -e "$required" ]] || die "required architecture dependency missing: $required"
    done
  else
    for required in \
      "$BASE_ROOT/marvin_web.py" \
      "$BASE_ROOT/SDK_PYTHON/libMarvinSDK.so" \
      "$BASE_ROOT/SDK_PYTHON/libKine.so"; do
      [[ -e "$required" ]] || die "required tianji_base dependency missing: $required"
    done
    if [[ "$CAMERA_MODE" == isaac ]]; then
      [[ -e "$BASE_ROOT/marvin_sim_cameras.py" ]] || \
        die "required Isaac camera client missing: $BASE_ROOT/marvin_sim_cameras.py"
    fi
  fi
}

check_container_dependencies() {
  local python_check
  python_check=$'import flask, fcl, numpy, trimesh, yourdfpy\n'
  python_check+=$'from PIL import Image\n'
  python_check+=$'from lerobot.datasets.lerobot_dataset import LeRobotDataset\n'
  if [[ "$CONSOLE_RUNTIME" == extension ]]; then
    python_check+=$'import tianji_web\n'
  else
    python_check+=$'from SDK_PYTHON.fx_robot import Concise_Marvin_Robot\n'
    python_check+=$'from SDK_PYTHON.fx_kine import Marvin_Kine\n'
    if [[ "$CAMERA_MODE" == isaac ]]; then
      python_check+=$'from marvin_sim_cameras import SimCameraClient\n'
    fi
  fi
  # ========================================
  # MODIFICATION START: reject cuRobo images that cannot load the V2 constrained API
  # ========================================
  if ((ENABLE_CUROBO == 1)); then
    python_check+=$'from curobo.types import ToolPoseCriteria\n'
  fi
  # ========================================
  # MODIFICATION END: reject cuRobo images that cannot load the V2 constrained API
  # ========================================
  python_check+=$'print("dependency import check: ok")\n'
  log "checking image Python dependencies and mounted vendor SDK in an offline container"
  # ========================================
  # MODIFICATION START: validate against the mounted cuRobo V2 package
  # ========================================
  if ! docker run --rm --network none \
      --entrypoint /usr/local/bin/python \
      --user "$(id -u):$(id -g)" \
      --env HOME=/tmp \
      --env USER="$RUN_USER" \
      --env LOGNAME="$RUN_USER" \
      --env XDG_CACHE_HOME=/tmp/.cache \
      --env PYTHONDONTWRITEBYTECODE=1 \
      "${CUROBO_MOUNT_ARGS[@]}" \
      "${CUROBO_ENV_ARGS[@]}" \
      --volume "$BASE_ROOT:$BASE_ROOT:ro" \
      --workdir "$BASE_ROOT" \
      "$IMAGE" \
      -c "$python_check"; then
    die "the $IMAGE runtime is missing required console/collector or vendor dependencies;" \
      "see the import error above"
  fi
  # ========================================
  # MODIFICATION END: validate against the mounted cuRobo V2 package
  # ========================================
}

validate_running_container() {
  local ip cmd env image entrypoint network_count network_mode
  local configured_backend configured_camera configured_runtime
  ip="$(docker container inspect --format \
    "{{with index .NetworkSettings.Networks \"$NET\"}}{{.IPAddress}}{{end}}" \
    "$CONTAINER" 2>/dev/null || true)"
  cmd="$(docker container inspect --format '{{json .Config.Cmd}}' "$CONTAINER")"
  env="$(docker container inspect --format '{{json .Config.Env}}' "$CONTAINER")"
  image="$(docker container inspect --format '{{.Config.Image}}' "$CONTAINER")"
  entrypoint="$(docker container inspect --format '{{json .Config.Entrypoint}}' "$CONTAINER")"
  network_count="$(docker container inspect --format '{{len .NetworkSettings.Networks}}' "$CONTAINER")"
  network_mode="$(docker container inspect --format '{{.HostConfig.NetworkMode}}' "$CONTAINER")"
  configured_backend="$(docker container inspect --format \
    '{{index .Config.Labels "tianji.sim-console.backend"}}' "$CONTAINER" 2>/dev/null || true)"
  configured_camera="$(docker container inspect --format \
    '{{index .Config.Labels "tianji.sim-console.camera-mode"}}' "$CONTAINER" 2>/dev/null || true)"
  configured_runtime="$(docker container inspect --format \
    '{{index .Config.Labels "tianji.sim-console.runtime"}}' "$CONTAINER" 2>/dev/null || true)"
  [[ "$ip" == "$CONTAINER_IP" ]] || \
    die "running $CONTAINER has IP '${ip:-none}', expected $CONTAINER_IP; use --stop before replacing it"
  [[ "$network_count" == 1 && "$network_mode" == "$NET" ]] || \
    die "running $CONTAINER is not exclusively attached to $NET; refusing a console with an external route"
  [[ "$image" == "$IMAGE" && "$entrypoint" == '["/usr/local/bin/python"]' ]] || \
    die "running $CONTAINER uses image/entrypoint '$image'/'$entrypoint';" \
      "expected '$IMAGE'/Python; use --stop before replacing it"
  [[ "$configured_runtime" == "$RUNTIME_SCHEMA" ]] || \
    die "running $CONTAINER uses runtime '${configured_runtime:-unknown}', expected $RUNTIME_SCHEMA;" \
      "use --stop before replacing it"
  [[ "$configured_backend" == "$BACKEND" && "$configured_camera" == "$CAMERA_MODE" ]] || \
    die "running $CONTAINER is backend=$configured_backend/camera=$configured_camera, requested backend=$BACKEND/camera=$CAMERA_MODE; use --stop before switching"
  if [[ "$CONSOLE_RUNTIME" == extension ]]; then
    [[ "$cmd" == *'-m'* && "$cmd" == *'tianji_web'* && \
       "$cmd" == *'--profile'* && "$cmd" == *'marvin'* ]] || \
      die "running $CONTAINER does not use the Core/Extension marvin profile; use --stop before replacing it"
  else
    [[ "$cmd" == *'--no-cameras'* && "$cmd" == *'--disable-physical-cameras'* ]] || \
      die "running $CONTAINER does not fully disable physical cameras; use --stop before replacing it"
  fi
  [[ "$cmd" == *'--runtime-mode'* && "$cmd" == *'simulation'* && \
     "$cmd" == *'--default-robot-ip'* && "$cmd" == *"$ROBOT_IP"* ]] || \
    die "running $CONTAINER lacks the requested simulation identity/default IP; use --stop before replacing it"
  if [[ "$CAMERA_MODE" == isaac ]]; then
    if [[ "$CONSOLE_RUNTIME" == extension ]]; then
      [[ "$env" == *"JODELL_XINMING_SIM_CAMERA_URL=$CAMERA_URL"* ]] || \
        die "running $CONTAINER lacks the required Isaac camera URL; use --stop before replacing it"
    else
      [[ "$cmd" == *"$CAMERA_URL"* ]] || \
        die "running $CONTAINER lacks the required Isaac camera URL; use --stop before replacing it"
    fi
  elif [[ "$CONSOLE_RUNTIME" == legacy && "$cmd" == *'--record-camera-url'* ]]; then
    die "running $CONTAINER unexpectedly has a recording camera URL; use --stop before replacing it"
  fi
}

start_container() {
  local -a web_command environment_args
  require_managed_container
  if container_exists; then
    if container_running; then
      log "$CONTAINER is already running; leaving it untouched"
      validate_running_container
      return 0
    fi
    warn "removing stopped $CONTAINER container"
    docker logs --tail 40 "$CONTAINER" >&2 2>/dev/null || true
    docker rm "$CONTAINER" >/dev/null
  fi

  environment_args=()
  if [[ "$CONSOLE_RUNTIME" == extension ]]; then
    web_command=(
      -m tianji_web
      --profile marvin
      --host 0.0.0.0
      --port "$WEB_PORT"
      --runtime-mode simulation
      --instance-name "Marvin ${BACKEND^} Sim Console"
      --default-robot-ip "$ROBOT_IP"
    )
    environment_args=(
      --env JODELL_RUNTIME_MODE=simulation
      --env "JODELL_INSTANCE_NAME=Marvin ${BACKEND^} Sim Console"
      --env "JODELL_DEFAULT_ROBOT_IP=$ROBOT_IP"
      --env JODELL_CUROBO_URL=http://127.0.0.1:8010
      --env JODELL_CUROBO_CACHE=/tmp/jodell-curobo-cache
    )
    if [[ "$CAMERA_MODE" == isaac ]]; then
      environment_args+=(--env "JODELL_XINMING_SIM_CAMERA_URL=$CAMERA_URL")
    fi
    if [[ "$CAMERA_MODE" == mujoco ]]; then
      environment_args+=(--env "JODELL_MUJOCO_CAMERA_URL=$MUJOCO_CAMERA_URL")
      web_command+=(
        --capability-provider jodell.camera.stream/v1=jodell.camera.mujoco
        --capability-provider jodell.camera.calibration/v1=jodell.camera.mujoco
        --capability-provider jodell.camera.exposure/v1=jodell.camera.mujoco
      )
    fi
    if [[ -n "${TIANJI_DATA_DIR:-}" ]]; then
      environment_args+=(--env "JODELL_LEROBOT_DATASET_ROOT=$BASE_ROOT/data")
    fi
    if ((ENABLE_CUROBO == 1)); then
      # Explicit cuRobo startup must finish before Web is reported ready, as in
      # the stable console. The Extension still owns the isolated GPU process.
      environment_args+=(--env JODELL_CUROBO_AUTOSTART=1)
    fi
  else
    web_command=(
      marvin_web.py --host 0.0.0.0 --port "$WEB_PORT"
      --no-cameras --disable-physical-cameras
      --runtime-mode simulation
      --instance-name "Marvin ${BACKEND^} Sim Console"
      --default-robot-ip "$ROBOT_IP"
    )
    if [[ "$CAMERA_MODE" == isaac ]]; then
      web_command+=(--record-camera-url "$CAMERA_URL")
    fi
  fi

  log "starting $CONTAINER at $CONTAINER_IP on the internal-only network ($BACKEND, cameras=$CAMERA_MODE)"
  # ========================================
  # MODIFICATION START: run Web and planner with the mounted cuRobo V2 package
  # ========================================
  docker run --detach ${CUROBO_GPU:+--gpus all} \
    --name "$CONTAINER" \
    --label tianji.sim-console=true \
    --label "tianji.sim-console.owner-uid=$OWNER_UID" \
    --label "tianji.sim-console.instance=$INSTANCE" \
    --label "tianji.sim-console.backend=$BACKEND" \
    --label "tianji.sim-console.camera-mode=$CAMERA_MODE" \
    --label "tianji.sim-console.runtime=$RUNTIME_SCHEMA" \
    --label "jodell.runtime.mode=simulation" \
    --label "jodell.instance=$INSTANCE" \
    --network "$NET" --ip "$CONTAINER_IP" \
    --user "$(id -u):$(id -g)" \
    --cap-drop ALL \
    --stop-timeout "$WEB_STOP_SECONDS" \
    --env HOME=/tmp \
    --env USER="$RUN_USER" \
    --env LOGNAME="$RUN_USER" \
    --env XDG_CACHE_HOME=/tmp/.cache \
    --env PYTHONUNBUFFERED=1 \
    --env PYTHONDONTWRITEBYTECODE=1 \
    --env "NO_PROXY=localhost,127.0.0.1,::1,$BRIDGE_IP,$CONTAINER_IP,$MUJOCO_IP" \
    --env "no_proxy=localhost,127.0.0.1,::1,$BRIDGE_IP,$CONTAINER_IP,$MUJOCO_IP" \
    --env CUROBO_SERVICE_BIND_HOST=0.0.0.0 \
    "${environment_args[@]}" \
    "${CUROBO_MOUNT_ARGS[@]}" \
    "${CUROBO_ENV_ARGS[@]}" \
    "${DATA_MOUNT_ARGS[@]}" \
    --volume "$BASE_ROOT:$BASE_ROOT" \
    --workdir "$BASE_ROOT" \
    --entrypoint /usr/local/bin/python \
    "$IMAGE" \
    "${web_command[@]}" >/dev/null
  STARTED_CONTAINER=1
  # ========================================
  # MODIFICATION END: run Web and planner with the mounted cuRobo V2 package
  # ========================================
}

wait_for_web() {
  local deadline payload last='no response'
  deadline=$((SECONDS + WEB_WAIT_SECONDS))
  log "waiting for Web console at $WEB_HEALTH"
  while ((SECONDS <= deadline)); do
    if ! container_running; then
      warn "$CONTAINER exited before becoming healthy"
      print_container_diagnostics
      return 1
    fi
    if payload="$(curl_json "$WEB_HEALTH" 2>/dev/null)"; then
      last=$payload
      if printf '%s' "$payload" | json_true ok 2>/dev/null; then
        log "Web console ready: $payload"
        return 0
      fi
    fi
    sleep 0.5
  done
  warn "Web console health timeout: $last"
  print_container_diagnostics
  return 1
}

show_success() {
  cat <<EOF

sim console:       http://$CONTAINER_IP:$WEB_PORT
connect robot to:  $ROBOT_IP  ($BACKEND twin)
backend:           $BACKEND
camera mode:       $CAMERA_MODE
EOF
  if [[ "$CAMERA_MODE" == isaac ]]; then
    cat <<EOF
LeRobot cameras:   $CAMERA_URL  (proxied only on the internal bridge)
EOF
  elif [[ "$CAMERA_MODE" == mujoco ]]; then
    cat <<EOF
RGBD cameras:      $MUJOCO_CAMERA_URL  (three synchronized calibrated views)
EOF
  else
    cat <<EOF
LeRobot cameras:   disabled (robot-only console; no Isaac health dependency)
EOF
  fi
  cat <<EOF
stop cleanly with: $SCRIPT_DIR/$(basename "$0") --stop

The Docker network is internal; this container has no route to 192.168.1.190.
EOF
}

stop_all() {
  if container_exists; then
    require_managed_container
    if stop_container_gracefully; then
      log "removing $CONTAINER"
      docker rm "$CONTAINER" >/dev/null
    else
      warn "not removing a still-running container"
      return 1
    fi
  else
    log "$CONTAINER is not present"
  fi
  stop_proxy
  log "internal network $NET was left in place"
}

main() {
  parse_args "$@"
  case "$ACTION" in
    start) ;;
    stop) ;;
    help)
      usage
      return 0
      ;;
  esac

  require_command flock
  [[ "$INSTANCE" =~ ^[A-Za-z0-9][A-Za-z0-9_.-]*$ ]] || \
    die "TIANJI_SIM_INSTANCE must contain only letters, digits, dot, underscore, or dash"
  ensure_state_dir
  if [[ "$ACTION" == proxy-stop ]]; then
    require_command ss
    stop_proxy
    return 0
  fi
  require_command docker
  [[ "$WEB_STOP_SECONDS" =~ ^[0-9]+$ && "$WEB_STOP_SECONDS" -ge 10 ]] || \
    die "TIANJI_WEB_STOP_SECONDS must be an integer >= 10"
  if [[ "$ACTION" == stop ]]; then
    local interrupted=0
    trap 'interrupted=1; warn "signal received; completing managed cleanup"' INT TERM
    stop_all
    trap - INT TERM
    ((interrupted == 0)) || return 130
    return 0
  fi

  require_command python3
  require_command curl
  require_command ss
  if [[ "$CAMERA_MODE" == isaac ]]; then
    require_command socat
    require_command setsid
    [[ -x "$PROXY_WATCHDOG" ]] || \
      die "camera proxy watchdog is not executable: $PROXY_WATCHDOG"
  fi
  [[ "$CAMERA_WAIT_SECONDS" =~ ^[0-9]+$ ]] || die "TIANJI_CAMERA_WAIT_SECONDS must be an integer"
  [[ "$WEB_WAIT_SECONDS" =~ ^[0-9]+$ ]] || die "TIANJI_WEB_WAIT_SECONDS must be an integer"
  [[ "$CAMERA_PORT" =~ ^[0-9]+$ && "$CAMERA_PORT" -ge 1 && "$CAMERA_PORT" -le 65535 ]] || \
    die "TIANJI_SIM_CAMERA_PORT must be an integer from 1 to 65535"
  [[ "$HOST_CAMERA_PORT" =~ ^[0-9]+$ && "$HOST_CAMERA_PORT" -ge 1 && \
     "$HOST_CAMERA_PORT" -le 65535 ]] || \
    die "TIANJI_ISAAC_CAMERA_PORT must be an integer from 1 to 65535"

  trap cleanup_failed_start EXIT
  trap 'exit 130' INT
  trap 'exit 143' TERM
  check_base_checkout
  resolve_image
  ensure_network

  # Validate before changing camera resources, so requesting a different mode
  # cannot accidentally break an already-running console.
  if container_exists && container_running; then
    require_managed_container
    validate_running_container
  fi
  if [[ "$CAMERA_MODE" == isaac ]]; then
    wait_for_isaac_camera
    start_proxy
  else
    stop_proxy
  fi

  if container_exists && container_running; then
    start_container
  else
    ensure_image
    check_container_dependencies
    start_container
  fi

  wait_for_web
  STARTUP_COMPLETE=1
  show_success
}

main "$@"
