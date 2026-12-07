#!/usr/bin/env bash
# Start the simulator on the network used by its Base client.
set -euo pipefail
PROJECT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ -f "$PROJECT_DIR/deploy/instance.env" ]]; then
  source "$PROJECT_DIR/deploy/instance.env"
fi
export TIANJI_SIM_INSTANCE="${TIANJI_SIM_INSTANCE:-$(id -un)}"
if [[ ! "$TIANJI_SIM_INSTANCE" =~ ^[a-z0-9][a-z0-9_-]*$ ]]; then
  echo 'TIANJI_SIM_INSTANCE must be a lowercase Compose instance name.' >&2
  exit 2
fi
usage() { echo '用法: bash start.sh [--mujoco | --isaac]'; }
if (( $# > 1 )); then usage >&2; exit 2; fi
case "${1:---mujoco}" in
  -h|--help) usage; exit 0 ;;
  --mujoco|--isaac) backend="${1:---mujoco}" ;;
  *) usage >&2; exit 2 ;;
esac

compose=(-f "$PROJECT_DIR/deploy/simulation.compose.yaml")
wait_seconds=180
if [[ "$backend" == --isaac ]]; then
  export TIANJI_ISAAC_ENV="${TIANJI_ISAAC_ENV:-/mnt/ssd/RoboLab/.venv}"
  export TIANJI_ROBOLAB_ASSETS="${TIANJI_ROBOLAB_ASSETS:-/mnt/ssd/RoboLab/assets}"
  export TIANJI_M6_RELEASE="${TIANJI_M6_RELEASE:-/mnt/tnas/environment/TIANJI_PICKPLACE_ATLASBLUE_M6_UPSTREAM_SELF_OFF_RC1}"
  for file in "$TIANJI_ISAAC_ENV/lib/python3.12/site-packages/isaacsim/VERSION" \
              "$TIANJI_ROBOLAB_ASSETS/robots/tianji_m6_rc1.usda" \
              "$TIANJI_ROBOLAB_ASSETS/scenes/_tianji_pickplace_m6.usda" \
              "$TIANJI_ROBOLAB_ASSETS/scenes/tianji_m6/"{bin-shell-contact,black-block-collision}.usdc \
              "$TIANJI_M6_RELEASE/scenes/G44.usda" \
              "$TIANJI_M6_RELEASE/source/urdf/Marvin_M6_RAG100P_relpath.urdf" \
              "$TIANJI_M6_RELEASE/resources/"{CAMERAS,CAMERA_PRIMS}.json; do
    [[ -r "$file" ]] || { echo "Isaac 运行环境或资产缺失: $file" >&2; exit 1; }
  done
  export TIANJI_ISAAC_IMAGE="${TIANJI_ISAAC_IMAGE:-tianji-isaac-headless:6.0.1}"
  if ! docker image inspect "$TIANJI_ISAAC_IMAGE" >/dev/null 2>&1; then
    docker build -t "$TIANJI_ISAAC_IMAGE" "$PROJECT_DIR/docker/isaac"
  fi
  compose+=(-f "$PROJECT_DIR/deploy/isaac.compose.yaml")
  wait_seconds=360
else
  export DISPLAY="${DISPLAY:-:0}"
  umask 077
  mkdir -p "$HOME/.cache/tianji-simulation"
  GUI_AUTHORITY="$HOME/.cache/tianji-simulation/$TIANJI_SIM_INSTANCE.Xauthority"
  tmp_auth="$(mktemp "$GUI_AUTHORITY.XXXXXX")"
  trap 'rm -f -- "$tmp_auth"' EXIT
  sources=("${XAUTHORITY:-$HOME/.Xauthority}")
  if [[ "$DISPLAY" == :* ]]; then
    display_number="${DISPLAY#:}"
    sources+=("/var/opt/thinlinc/sessions/$(id -un)/${display_number%%.*}/Xauthority")
  fi
  for authority in "${sources[@]}"; do
    [[ -r "$authority" ]] || continue
    # Use only this display's cookie and permit the container's own hostname.
    xauth -f "$authority" nlist "$DISPLAY" | sed 's/^..../ffff/' | xauth -f "$tmp_auth" nmerge -
    [[ ! -s "$tmp_auth" ]] || break
  done
  if [[ ! -s "$tmp_auth" ]]; then
    echo "找不到桌面 $DISPLAY 的 X11 授权，请在已登录的 ThinLinc 会话启动 MuJoCo。" >&2
    exit 1
  fi
  # An existing viewer bind-mounts this file by inode.
  if [[ -f "$GUI_AUTHORITY" ]]; then
    if ! cmp -s "$tmp_auth" "$GUI_AUTHORITY"; then cat "$tmp_auth" > "$GUI_AUTHORITY"; fi
    rm -f -- "$tmp_auth"
  else
    mv -- "$tmp_auth" "$GUI_AUTHORITY"
  fi
  trap - EXIT
fi
bash "$PROJECT_DIR/scripts/ensure_sim_network.sh"
exec docker compose "${compose[@]}" up -d --no-build --wait --wait-timeout "$wait_seconds" simulation
