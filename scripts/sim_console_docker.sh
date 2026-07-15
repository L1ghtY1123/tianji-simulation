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

SDK=/srv/robotics/shared/tianji/TJ_FX_ROBOT_CONTRL_SDK-master
NET=marvin-sim-net

docker network inspect $NET >/dev/null 2>&1 || \
  docker network create --internal --subnet 172.30.0.0/24 $NET >/dev/null

docker rm -f marvin-web-sim >/dev/null 2>&1 || true
docker run -d --name marvin-web-sim \
  --network $NET --ip 172.30.0.2 \
  -u "$(id -u):$(id -g)" -e HOME=/tmp \
  -v /srv/robotics/shared/tianji:/srv/robotics/shared/tianji \
  -w "$SDK" \
  -e PYTHONPATH="$SDK/.venv-urdf/lib/python3.12/site-packages" \
  python:3.12-slim \
  python marvin_web.py --host 0.0.0.0 --port 8000 >/dev/null

echo "sim console: http://172.30.0.2:8000 — in its top bar connect to 172.30.0.1 (the sim's fixed IP)"
