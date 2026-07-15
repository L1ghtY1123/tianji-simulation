#!/usr/bin/env bash
# Own a bridge-only socat listener and retire it when the loopback Isaac camera
# backend disappears.  This prevents an orphan LISTEN socket from making a
# dead camera source look superficially reachable.
set -Eeuo pipefail

if [[ $# -ne 4 ]]; then
  printf 'usage: %s LISTEN TARGET HEALTH_URL PID_FILE\n' "$(basename "$0")" >&2
  exit 2
fi

readonly LISTEN=$1
readonly TARGET=$2
readonly HEALTH_URL=$3
readonly PID_FILE=$4
readonly FAILURE_LIMIT=3
SOCAT_PID=0

backend_ready() {
  local payload
  payload="$(curl --noproxy '*' --silent --show-error --fail \
    --connect-timeout 1 --max-time 2 "$HEALTH_URL" 2>/dev/null)" || return 1
  printf '%s' "$payload" | python3 -c \
    'import json,sys; raise SystemExit(0 if json.load(sys.stdin).get("ready") is True else 1)' \
    2>/dev/null
}

cleanup() {
  local status=$? current=''
  trap - EXIT INT TERM HUP
  if ((SOCAT_PID > 0)) && kill -0 "$SOCAT_PID" 2>/dev/null; then
    kill -TERM "$SOCAT_PID" 2>/dev/null || true
    wait "$SOCAT_PID" 2>/dev/null || true
  fi
  if [[ -r "$PID_FILE" ]]; then
    read -r current <"$PID_FILE" || true
    if [[ "$current" == "$$" ]]; then
      rm -f -- "$PID_FILE"
    fi
  fi
  exit "$status"
}

trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM HUP

socat "$LISTEN" "$TARGET" &
SOCAT_PID=$!

failures=0
while kill -0 "$SOCAT_PID" 2>/dev/null; do
  if backend_ready; then
    failures=0
  else
    ((failures += 1))
    printf '[camera-proxy] loopback backend unavailable (%d/%d): %s\n' \
      "$failures" "$FAILURE_LIMIT" "$HEALTH_URL" >&2
    if ((failures >= FAILURE_LIMIT)); then
      printf '[camera-proxy] retiring bridge listener because Isaac cameras are not ready\n' >&2
      exit 1
    fi
  fi
  sleep 2
done

wait "$SOCAT_PID"
