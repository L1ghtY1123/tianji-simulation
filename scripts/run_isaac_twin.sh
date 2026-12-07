#!/usr/bin/env bash
# The Isaac instance shares the Base-facing service and its private network.
set -euo pipefail
exec bash "$(dirname -- "${BASH_SOURCE[0]}")/../start.sh" --isaac "$@"
