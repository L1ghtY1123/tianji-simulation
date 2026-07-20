#!/usr/bin/env bash
# SIM-ONLY marvin_web console in Docker, for driving the twin while the host
# console (:8000) drives the REAL robot.
#
# Two properties, both load-bearing:
#  1. Own network namespace -> own UDP :4730. The vendor SDK hard-binds :4730
#     for the controller state stream, so one netns = one connection; without
#     this a second console would interleave both 1 kHz streams and corrupt each.
#  2. The docker network is --internal: this console can ONLY reach this host.
#     The real robot (192.168.1.190) is physically unreachable from it, so a
#     mistyped IP cannot move real hardware.
#
#   sim console UI:            http://172.30.0.2:8000   (from this machine)
#   IP to type in its top bar: 172.30.0.1               (the twin, always)
set -euo pipefail

# ==================== SDK_CUROBO 修改开始：容器挂载当前 Conda 环境和最新 Web ====================
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
SIMULATION_ROOT="$(cd -- "$SCRIPT_DIR/.." && pwd)"
PROJECTS_ROOT="$(dirname -- "$SIMULATION_ROOT")"
TIANJI_BASE="${TIANJI_BASE_ROOT:-$PROJECTS_ROOT/tianji_base}"
if [[ -z "${CONDA_PREFIX:-}" ]]; then
  echo "No active Conda environment. Run: conda activate curobo-mujoco" >&2
  exit 1
fi
CONDA_PREFIX="$(cd -- "$CONDA_PREFIX" && pwd)"
if [[ ! -x "$CONDA_PREFIX/bin/python" ]]; then
  echo "Conda Python not found: $CONDA_PREFIX/bin/python" >&2
  exit 1
fi
if [[ ! -f "$TIANJI_BASE/marvin_web.py" ]]; then
  echo "marvin_web.py not found: $TIANJI_BASE/marvin_web.py" >&2
  exit 1
fi
TIANJI_BASE="$(cd -- "$TIANJI_BASE" && pwd)"
if ! "$CONDA_PREFIX/bin/python" -c \
  "import fcl, flask, meshcat, numpy, trimesh, yourdfpy"; then
  echo "Web/collision dependencies are missing from the active Conda environment." >&2
  echo "Install flask, meshcat, numpy, trimesh, yourdfpy and python-fcl there." >&2
  exit 1
fi
# ==================== SDK_CUROBO 修改结束 ====================
NET=marvin-sim-net

docker network inspect $NET >/dev/null 2>&1 || \
  docker network create --internal --subnet 172.30.0.0/24 $NET >/dev/null

docker rm -f marvin-web-sim >/dev/null 2>&1 || true
# ==================== SDK_CUROBO 修改开始：隔离 Web 固定连接宿主机仿真与规划服务 ====================
docker run -d --name marvin-web-sim \
  --network $NET --ip 172.30.0.2 \
  -u "$(id -u):$(id -g)" -e HOME=/tmp \
  -v "$TIANJI_BASE:$TIANJI_BASE" \
  -v "$CONDA_PREFIX:$CONDA_PREFIX:ro" \
  -w "$TIANJI_BASE" \
  -e CONDA_PREFIX="$CONDA_PREFIX" \
  -e MARVIN_DEFAULT_ROBOT_IP="172.30.0.1" \
  -e CUROBO_PLANNER_URL="http://172.30.0.1:8010" \
  -e NO_PROXY="localhost,127.0.0.1,::1,172.30.0.1,172.30.0.2" \
  -e no_proxy="localhost,127.0.0.1,::1,172.30.0.1,172.30.0.2" \
  python:3.12-slim \
  "$CONDA_PREFIX/bin/python" marvin_web.py \
  --host 0.0.0.0 --port 8000 --no-cameras >/dev/null

for _ in $(seq 1 40); do
  if curl -fsS --max-time 1 http://172.30.0.2:8000/api/health \
    >/dev/null 2>&1; then
    echo "sim console: http://172.30.0.2:8000 — robot IP: 172.30.0.1"
    exit 0
  fi
  if [[ "$(docker inspect -f '{{.State.Running}}' marvin-web-sim 2>/dev/null)" != "true" ]]; then
    break
  fi
  sleep 0.25
done

echo "Simulation Web failed to become ready; recent container log:" >&2
docker logs --tail 80 marvin-web-sim >&2 || true
exit 1
# ==================== SDK_CUROBO 修改结束 ====================
