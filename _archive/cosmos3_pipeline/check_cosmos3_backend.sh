#!/usr/bin/env bash
set -Eeuo pipefail

HOST="127.0.0.1"
PORT="18010"
TIMEOUT="2"

usage() {
  cat <<'EOF'
Usage: check_cosmos3_backend.sh [--host HOST] [--port PORT] [--timeout SECONDS]

Exit 0 only when the Cosmos/OpenPI health endpoint returns exactly "OK".
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --host) HOST="${2:?missing value for --host}"; shift 2 ;;
    --port) PORT="${2:?missing value for --port}"; shift 2 ;;
    --timeout) TIMEOUT="${2:?missing value for --timeout}"; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) printf 'error: unknown argument: %s\n' "$1" >&2; usage >&2; exit 64 ;;
  esac
done

if ! [[ "$PORT" =~ ^[0-9]+$ ]] || (( PORT < 1 || PORT > 65535 )); then
  printf 'error: invalid port: %s\n' "$PORT" >&2
  exit 64
fi

body="$(curl --silent --show-error --fail --max-time "$TIMEOUT" "http://${HOST}:${PORT}/healthz" 2>/dev/null || true)"
body="${body//$'\r'/}"
body="${body//$'\n'/}"
if [[ "$body" == "OK" ]]; then
  printf 'ready: Cosmos3 backend at %s:%s\n' "$HOST" "$PORT"
  exit 0
fi

printf 'not ready: Cosmos3 backend at %s:%s\n' "$HOST" "$PORT" >&2
exit 1
