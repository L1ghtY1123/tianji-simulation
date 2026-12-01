#!/usr/bin/env bash
set -euo pipefail
network="${TIANJI_SIM_DOCKER_NETWORK:-tianji-sim-${TIANJI_SIM_INSTANCE:-$(id -un)}}"
subnet="${TIANJI_SIM_SUBNET:-${TIANJI_SIM_PREFIX:-172.29.79}.0/24}"
if ! docker network inspect "$network" >/dev/null 2>&1; then
  docker network create --internal --subnet "$subnet" "$network" >/dev/null ||
    docker network inspect "$network" >/dev/null
fi
actual="$(docker network inspect --format '{{.Internal}} {{range .IPAM.Config}}{{.Subnet}}{{end}}' "$network")"
[[ "$actual" == "true $subnet" ]] || { echo "Expected an internal network on $subnet, got $network ($actual)" >&2; exit 1; }
