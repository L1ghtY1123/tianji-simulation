#!/usr/bin/env bash
# Stop this Simulation without removing its scene volume.
set -euo pipefail
PROJECT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ -f "$PROJECT_DIR/deploy/instance.env" ]]; then
  source "$PROJECT_DIR/deploy/instance.env"
fi
export TIANJI_SIM_INSTANCE="${TIANJI_SIM_INSTANCE:-$(id -un)}"
exec docker compose -f "$PROJECT_DIR/deploy/simulation.compose.yaml" stop simulation
