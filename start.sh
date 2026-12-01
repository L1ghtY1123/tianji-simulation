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
export DISPLAY="${DISPLAY:-:0}"
DESKTOP_AUTHORITY="${XAUTHORITY:-$HOME/.Xauthority}"
if [[ ! -r "$DESKTOP_AUTHORITY" && "$DISPLAY" == :* ]]; then
  display_number="${DISPLAY#:}"
  DESKTOP_AUTHORITY="/var/opt/thinlinc/sessions/$(id -un)/${display_number%%.*}/Xauthority"
fi
if [[ ! -r "$DESKTOP_AUTHORITY" ]]; then
  echo '无法读取远程桌面授权；请在已登录的 Ubuntu 桌面终端执行 bash start.sh。' >&2
  exit 1
fi
# X11's local cookie contains the host name; a container has its own host name.
# Copy only this display's cookie with a wildcard address, keeping it private.
umask 077
mkdir -p "$HOME/.cache/tianji-simulation"
GUI_AUTHORITY="$HOME/.cache/tianji-simulation/$TIANJI_SIM_INSTANCE.Xauthority"
: > "$GUI_AUTHORITY"
chmod 600 "$GUI_AUTHORITY"
xauth -f "$DESKTOP_AUTHORITY" nlist "$DISPLAY" | sed 's/^..../ffff/' | xauth -f "$GUI_AUTHORITY" nmerge -
if [[ ! -s "$GUI_AUTHORITY" ]]; then
  echo "未找到桌面 $DISPLAY 的 X11 授权。" >&2
  exit 1
fi
bash "$PROJECT_DIR/scripts/ensure_sim_network.sh"
exec docker compose -f "$PROJECT_DIR/deploy/simulation.compose.yaml" up -d --no-build --wait --wait-timeout 180 simulation
