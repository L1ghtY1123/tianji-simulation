#!/usr/bin/env bash
set -Eeuo pipefail

umask 0002

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
CHECK_SCRIPT="${SCRIPT_DIR}/check_cosmos3_backend.sh"
RUNNER_ROOT="${COSMOS3_RUNNER_ROOT:-/home/xuan/Projects/__runner/cosmos3}"
START_SCRIPT="${RUNNER_ROOT}/14_run_cosmos_policy_server_midtrain.sh"
DEFAULT_CHECKPOINT="/workspace/.cache/huggingface/hub/models--nvidia--Cosmos3-Nano/snapshots/fea6e03ac3d7884b4105ed8ee79fc480fca70965"

ACTION="ensure"
HOST="127.0.0.1"
PORT="18010"
START_TIMEOUT="900"
CHECKPOINT="${COSMOS3_CHECKPOINT:-$DEFAULT_CHECKPOINT}"

usage() {
  cat <<'EOF'
Usage: ensure_cosmos3_backend.sh [ensure|status|stop] [options]

Options:
  --host HOST           Health-check host (default: 127.0.0.1)
  --port PORT           MIDTRAIN backend port (default: 18010)
  --timeout SECONDS     Startup timeout (default: 900)
  --checkpoint PATH     Checkpoint path passed to the MIDTRAIN server
  -h, --help            Show this help

The script starts only a local backend. It never kills an unknown process that
merely occupies the requested port. "stop" only targets a PID recorded by this
script and verifies its command line before sending SIGTERM.
EOF
}

if [[ $# -gt 0 && "$1" != --* ]]; then
  ACTION="$1"
  shift
fi

while [[ $# -gt 0 ]]; do
  case "$1" in
    --host) HOST="${2:?missing value for --host}"; shift 2 ;;
    --port) PORT="${2:?missing value for --port}"; shift 2 ;;
    --timeout) START_TIMEOUT="${2:?missing value for --timeout}"; shift 2 ;;
    --checkpoint) CHECKPOINT="${2:?missing value for --checkpoint}"; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) printf 'error: unknown argument: %s\n' "$1" >&2; usage >&2; exit 64 ;;
  esac
done

case "$ACTION" in ensure|status|stop) ;; *) printf 'error: invalid action: %s\n' "$ACTION" >&2; exit 64 ;; esac
if ! [[ "$PORT" =~ ^[0-9]+$ ]] || (( PORT < 1 || PORT > 65535 )); then
  printf 'error: invalid port: %s\n' "$PORT" >&2
  exit 64
fi
if ! [[ "$START_TIMEOUT" =~ ^[0-9]+$ ]] || (( START_TIMEOUT < 1 )); then
  printf 'error: invalid timeout: %s\n' "$START_TIMEOUT" >&2
  exit 64
fi

STATE_DIR="${SCRIPT_DIR}/.runtime/cosmos3_backend_${PORT}"
LOG_FILE="${STATE_DIR}/backend.log"
PID_FILE="${STATE_DIR}/backend.pid"
SPEC_FILE="${STATE_DIR}/backend.spec"
LOCK_FILE="${STATE_DIR}/backend.lock"

mkdir -p "$STATE_DIR"
chmod 2775 "$STATE_DIR"

is_ready() {
  "$CHECK_SCRIPT" --host "$HOST" --port "$PORT" --timeout 2 >/dev/null 2>&1
}

pid_is_ours() {
  local pid="$1"
  [[ "$pid" =~ ^[0-9]+$ ]] || return 1
  kill -0 "$pid" 2>/dev/null || return 1
  [[ -r "/proc/${pid}/cmdline" ]] || return 1
  tr '\0' ' ' < "/proc/${pid}/cmdline" | grep -Fq '14_run_cosmos_policy_server_midtrain.sh'
}

if [[ "$ACTION" == "status" ]]; then
  if is_ready; then
    "$CHECK_SCRIPT" --host "$HOST" --port "$PORT"
    exit 0
  fi
  "$CHECK_SCRIPT" --host "$HOST" --port "$PORT" || true
  exit 1
fi

# Fast path before acquiring the startup lock.  This also prevents a healthy,
# long-lived backend from delaying independent callers.
if [[ "$ACTION" == "ensure" ]] && is_ready; then
  "$CHECK_SCRIPT" --host "$HOST" --port "$PORT"
  exit 0
fi

exec 9>"$LOCK_FILE"
flock -x 9

if [[ "$ACTION" == "stop" ]]; then
  if [[ ! -s "$PID_FILE" ]]; then
    printf 'backend is not managed by this script (no PID file)\n'
    exit 0
  fi
  pid="$(<"$PID_FILE")"
  if ! pid_is_ours "$pid"; then
    printf 'error: refusing to stop unverified or stale PID %s\n' "$pid" >&2
    exit 69
  fi
  kill -TERM "$pid"
  for _ in $(seq 1 30); do
    kill -0 "$pid" 2>/dev/null || break
    sleep 1
  done
  if kill -0 "$pid" 2>/dev/null; then
    printf 'error: backend PID %s did not stop after SIGTERM\n' "$pid" >&2
    exit 70
  fi
  rm -f "$PID_FILE"
  printf 'stopped managed Cosmos3 backend PID %s\n' "$pid"
  exit 0
fi

if is_ready; then
  "$CHECK_SCRIPT" --host "$HOST" --port "$PORT"
  exit 0
fi

if [[ "$HOST" != "127.0.0.1" && "$HOST" != "localhost" && "$HOST" != "0.0.0.0" ]]; then
  printf 'error: backend at remote host %s is not ready; automatic start is local-only\n' "$HOST" >&2
  exit 69
fi
if [[ ! -x "$START_SCRIPT" ]]; then
  printf 'error: backend launcher is missing or not executable: %s\n' "$START_SCRIPT" >&2
  exit 69
fi
if ss -H -ltn "sport = :${PORT}" | grep -q .; then
  printf 'error: port %s is occupied but /healthz is not healthy; refusing to replace it\n' "$PORT" >&2
  exit 69
fi

if [[ -s "$PID_FILE" ]]; then
  old_pid="$(<"$PID_FILE")"
  if ! pid_is_ours "$old_pid"; then
    rm -f "$PID_FILE"
  fi
fi

printf 'host=%s\nport=%s\ncheckpoint=%s\nlauncher=%s\n' \
  "$HOST" "$PORT" "$CHECKPOINT" "$START_SCRIPT" > "${SPEC_FILE}.tmp"
mv -f "${SPEC_FILE}.tmp" "$SPEC_FILE"
chmod 0664 "$SPEC_FILE"

printf '[%s] starting Cosmos3 MIDTRAIN backend on %s:%s\n' "$(date --iso-8601=seconds)" "$HOST" "$PORT" | tee -a "$LOG_FILE"
setsid env \
  DOCKER_TTY_FLAGS= \
  POLICY_HOST=0.0.0.0 \
  POLICY_PORT="$PORT" \
  MIDTRAIN_CHECKPOINT_PATH="$CHECKPOINT" \
  COSMOS_MIDTRAIN_TRACE_RESPONSE=1 \
  "$START_SCRIPT" >>"$LOG_FILE" 2>&1 < /dev/null 9>&- &
pid=$!
printf '%s\n' "$pid" > "${PID_FILE}.tmp"
mv -f "${PID_FILE}.tmp" "$PID_FILE"
chmod 0664 "$PID_FILE" "$LOG_FILE"

deadline=$((SECONDS + START_TIMEOUT))
while (( SECONDS < deadline )); do
  if is_ready; then
    printf 'ready: Cosmos3 MIDTRAIN backend PID %s at %s:%s\n' "$pid" "$HOST" "$PORT"
    exit 0
  fi
  if ! kill -0 "$pid" 2>/dev/null; then
    printf 'error: backend launcher exited before becoming ready; log: %s\n' "$LOG_FILE" >&2
    tail -80 "$LOG_FILE" >&2 || true
    exit 70
  fi
  sleep 2
done

printf 'error: backend did not become ready within %s seconds; log: %s\n' "$START_TIMEOUT" "$LOG_FILE" >&2
tail -80 "$LOG_FILE" >&2 || true
exit 70
