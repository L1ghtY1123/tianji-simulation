#!/usr/bin/env bash
set -Eeuo pipefail

umask 0002

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
RUNNER_ROOT="${COSMOS3_RUNNER_ROOT:-/home/xuan/Projects/__runner/cosmos3}"
RUNNER_SCRIPT="${RUNNER_ROOT}/23_run_tianji_replay_franka_eef_trace_legacy_dls.sh"
PREPARE_SCRIPT="${SCRIPT_DIR}/prepare_tianji_runner_usd.py"
VALIDATE_SCRIPT="${SCRIPT_DIR}/validate_trace_completion.py"
ENSURE_BACKEND_SCRIPT="${SCRIPT_DIR}/ensure_cosmos3_backend.sh"
ROBOLAB_REPO="${ROBOLAB_REPO:-/home/xuan/Projects/RoboLab}"
ROBOLAB_OUTPUT_ROOT="${ROBOLAB_REPO}/output"

USD_ARG="${SCRIPT_DIR}/Marvin_M6_Robotiq.usd"
TRACE_ARG="${SCRIPT_DIR}/traces/franka_eef_trace_batch10_latest.npz"
NUM_ENVS=10
VIDEO_MODE="sensor"
OUTPUT_NAME="$(date '+%Y%m%d_%H%M%S')_binary_trace_${USER:-user}"
USD_MODE="auto"
ENSURE_BACKEND=1
BACKEND_HOST="127.0.0.1"
BACKEND_PORT=18010
BACKEND_TIMEOUT=900
WAIT_LOCK=0
DRY_RUN=0

usage() {
  cat <<'EOF'
Usage: run_cosmos3_binary_trace.sh [options]

Run the Franka EEF -> Tianji legacy-DLS trace replay with a binary gripper:
  trace.action[-1] > 0.5  =>  1 (close), otherwise 0 (open)

Options:
  --usd PATH              Source USD (default: Marvin_M6_Robotiq.usd beside this script)
  --trace PATH            Base trace NPZ (default: traces/franka_eef_trace_batch10_latest.npz)
  --num-envs N            Parallel environments, 1..10 (default: 10)
  --output-name NAME      Unique RoboLab/shared output name
  --video-mode MODE       sensor|viewport|all|none (default: sensor)
  --direct-usd            Mount the selected USD unchanged (advanced; original nested USD will fail)
  --ensure-backend        Ensure Cosmos3 MIDTRAIN backend first (default)
  --no-backend            Skip backend startup; replay itself does not query the server
  --backend-host HOST     Backend health-check host (default: 127.0.0.1)
  --backend-port PORT     Backend port (default: 18010)
  --backend-timeout SEC   Backend startup timeout (default: 900)
  --wait-lock SEC         Wait this long for the shared Isaac/GPU lock (default: 0)
  --dry-run               Validate and print configuration without starting anything
  -h, --help              Show this help

Videos are copied to:
  robolab_videos/<output-name>/
Run logs and prepared USD are kept in:
  runs/<output-name>/
EOF
}

resolve_input() {
  local value="$1"
  if [[ "$value" != /* ]]; then
    value="${SCRIPT_DIR}/${value}"
  fi
  realpath -e -- "$value"
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --usd) USD_ARG="${2:?missing value for --usd}"; shift 2 ;;
    --trace) TRACE_ARG="${2:?missing value for --trace}"; shift 2 ;;
    --num-envs) NUM_ENVS="${2:?missing value for --num-envs}"; shift 2 ;;
    --output-name) OUTPUT_NAME="${2:?missing value for --output-name}"; shift 2 ;;
    --video-mode) VIDEO_MODE="${2:?missing value for --video-mode}"; shift 2 ;;
    --direct-usd) USD_MODE="direct"; shift ;;
    --ensure-backend) ENSURE_BACKEND=1; shift ;;
    --no-backend) ENSURE_BACKEND=0; shift ;;
    --backend-host) BACKEND_HOST="${2:?missing value for --backend-host}"; shift 2 ;;
    --backend-port) BACKEND_PORT="${2:?missing value for --backend-port}"; shift 2 ;;
    --backend-timeout) BACKEND_TIMEOUT="${2:?missing value for --backend-timeout}"; shift 2 ;;
    --wait-lock) WAIT_LOCK="${2:?missing value for --wait-lock}"; shift 2 ;;
    --dry-run) DRY_RUN=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) printf 'error: unknown argument: %s\n' "$1" >&2; usage >&2; exit 64 ;;
  esac
done

if ! [[ "$NUM_ENVS" =~ ^[0-9]+$ ]] || (( NUM_ENVS < 1 || NUM_ENVS > 10 )); then
  printf 'error: --num-envs must be in 1..10\n' >&2
  exit 64
fi
case "$VIDEO_MODE" in sensor|viewport|all|none) ;; *) printf 'error: invalid --video-mode: %s\n' "$VIDEO_MODE" >&2; exit 64 ;; esac
if ! [[ "$OUTPUT_NAME" =~ ^[A-Za-z0-9][A-Za-z0-9._-]{0,95}$ ]] || [[ "$OUTPUT_NAME" == *..* ]]; then
  printf 'error: unsafe --output-name: %s\n' "$OUTPUT_NAME" >&2
  exit 64
fi
if ! [[ "$WAIT_LOCK" =~ ^[0-9]+$ ]] || ! [[ "$BACKEND_PORT" =~ ^[0-9]+$ ]] || ! [[ "$BACKEND_TIMEOUT" =~ ^[0-9]+$ ]]; then
  printf 'error: wait/port/timeout values must be non-negative integers\n' >&2
  exit 64
fi

USD_PATH="$(resolve_input "$USD_ARG")" || { printf 'error: USD not found: %s\n' "$USD_ARG" >&2; exit 66; }
TRACE_PATH="$(resolve_input "$TRACE_ARG")" || { printf 'error: trace not found: %s\n' "$TRACE_ARG" >&2; exit 66; }
[[ -f "$USD_PATH" && -s "$USD_PATH" ]] || { printf 'error: invalid USD: %s\n' "$USD_PATH" >&2; exit 66; }
[[ -f "$TRACE_PATH" && -s "$TRACE_PATH" ]] || { printf 'error: invalid trace: %s\n' "$TRACE_PATH" >&2; exit 66; }
[[ -x "$RUNNER_SCRIPT" ]] || { printf 'error: runner missing: %s\n' "$RUNNER_SCRIPT" >&2; exit 69; }
[[ -x "$ENSURE_BACKEND_SCRIPT" ]] || { printf 'error: backend helper missing: %s\n' "$ENSURE_BACKEND_SCRIPT" >&2; exit 69; }
[[ -f "$PREPARE_SCRIPT" ]] || { printf 'error: USD preparation helper missing: %s\n' "$PREPARE_SCRIPT" >&2; exit 69; }
[[ -f "$VALIDATE_SCRIPT" ]] || { printf 'error: completion validator missing: %s\n' "$VALIDATE_SCRIPT" >&2; exit 69; }
if [[ "$VIDEO_MODE" != "none" ]]; then
  command -v ffmpeg >/dev/null 2>&1 || { printf 'error: ffmpeg is required for video output\n' >&2; exit 69; }
  command -v ffprobe >/dev/null 2>&1 || { printf 'error: ffprobe is required for video output\n' >&2; exit 69; }
fi

trace_stem="${TRACE_PATH%.npz}"
for ((env_id = 1; env_id < NUM_ENVS; env_id++)); do
  sibling="${trace_stem}_env${env_id}.npz"
  [[ -f "$sibling" && -s "$sibling" ]] || { printf 'error: missing env trace: %s\n' "$sibling" >&2; exit 66; }
done

RUNS_ROOT="${SCRIPT_DIR}/runs"
VIDEOS_ROOT="${SCRIPT_DIR}/robolab_videos"
RUNTIME_ROOT="${SCRIPT_DIR}/.runtime"
RUN_DIR="${RUNS_ROOT}/${OUTPUT_NAME}"
VIDEO_DIR="${VIDEOS_ROOT}/${OUTPUT_NAME}"
ROBOLAB_OUTPUT="${ROBOLAB_OUTPUT_ROOT}/${OUTPUT_NAME}"

if [[ -e "$RUN_DIR" || -e "$VIDEO_DIR" || -e "$ROBOLAB_OUTPUT" ]]; then
  printf 'error: output already exists for name: %s\n' "$OUTPUT_NAME" >&2
  exit 73
fi

printf 'Binary trace configuration\n'
printf '  source USD:       %s\n' "$USD_PATH"
printf '  USD mode:         %s\n' "$USD_MODE"
printf '  base trace:       %s\n' "$TRACE_PATH"
printf '  num envs:         %s\n' "$NUM_ENVS"
printf '  video mode:       %s\n' "$VIDEO_MODE"
printf '  output name:      %s\n' "$OUTPUT_NAME"
printf '  ensure backend:   %s (%s:%s)\n' "$ENSURE_BACKEND" "$BACKEND_HOST" "$BACKEND_PORT"
printf '  shared videos:    %s\n' "$VIDEO_DIR"

if (( DRY_RUN )); then
  printf 'dry-run: validation passed; no backend, USD preparation or experiment was started\n'
  exit 0
fi

mkdir -p "$RUN_DIR/diagnostics" "$VIDEO_DIR" "$RUNTIME_ROOT"
chmod 2775 "$RUNS_ROOT" "$VIDEOS_ROOT" "$RUNTIME_ROOT" "$RUN_DIR" "$RUN_DIR/diagnostics" "$VIDEO_DIR"

LOCK_FILE="${RUNTIME_ROOT}/binary_trace_experiment.lock"
exec 9>"$LOCK_FILE"
if (( WAIT_LOCK == 0 )); then
  flock -n 9 || { printf 'error: another shared Tianji experiment holds %s\n' "$LOCK_FILE" >&2; exit 75; }
else
  flock -w "$WAIT_LOCK" 9 || { printf 'error: timed out waiting for %s\n' "$LOCK_FILE" >&2; exit 75; }
fi

RUNNER_USD="$USD_PATH"
usd_prepare_status=0
if [[ "$USD_MODE" == "auto" ]]; then
  RUNNER_USD="${RUN_DIR}/runner_compatible.usd"
  set +e
  python3 "$PREPARE_SCRIPT" \
    --source "$USD_PATH" \
    --output "$RUNNER_USD" \
    --report "${RUN_DIR}/runner_compatible.report.json" \
    > "${RUN_DIR}/usd_prepare.log" 2>&1
  usd_prepare_status=$?
  set -e
  chmod 0664 "${RUN_DIR}/usd_prepare.log"
  if (( usd_prepare_status != 0 )); then
    printf 'error: selected USD is not compatible with the automatic Tianji preparation pipeline\n' >&2
    printf 'details (%s):\n' "${RUN_DIR}/usd_prepare.log" >&2
    tail -40 "${RUN_DIR}/usd_prepare.log" >&2 || true
    cat > "${RUN_DIR}/status.txt" <<EOF
finished_at=$(date --iso-8601=seconds)
phase=usd_prepare
usd_prepare_exit_code=${usd_prepare_status}
final_exit_code=69
EOF
    chmod 0664 "${RUN_DIR}/status.txt"
    exit 69
  fi
  chmod 0664 "$RUNNER_USD" "${RUN_DIR}/runner_compatible.report.json" "${RUN_DIR}/usd_prepare.log"
fi

if (( ENSURE_BACKEND )); then
  "$ENSURE_BACKEND_SCRIPT" ensure \
    --host "$BACKEND_HOST" \
    --port "$BACKEND_PORT" \
    --timeout "$BACKEND_TIMEOUT"
else
  printf 'note: backend startup skipped; this replay client uses local NPZ data only\n'
fi

USD_SHA="$(sha256sum "$USD_PATH" | awk '{print $1}')"
RUNNER_USD_SHA="$(sha256sum "$RUNNER_USD" | awk '{print $1}')"
TRACE_SHA="$(sha256sum "$TRACE_PATH" | awk '{print $1}')"
CLIENT_PATH="${RUNNER_ROOT}/tianji_robolab_extension/tianji_robolab/policies/cosmos3/client_tianji_trace_replay_legacy_dls.py"
CLIENT_SHA="$(sha256sum "$CLIENT_PATH" | awk '{print $1}')"

cat > "${RUN_DIR}/manifest.txt" <<EOF
started_at=$(date --iso-8601=seconds)
user=${USER:-unknown}
source_usd=${USD_PATH}
source_usd_sha256=${USD_SHA}
runner_usd=${RUNNER_USD}
runner_usd_sha256=${RUNNER_USD_SHA}
trace=${TRACE_PATH}
trace_sha256=${TRACE_SHA}
binary_client=${CLIENT_PATH}
binary_client_sha256=${CLIENT_SHA}
num_envs=${NUM_ENVS}
video_mode=${VIDEO_MODE}
robolab_output=${ROBOLAB_OUTPUT}
EOF
chmod 0664 "${RUN_DIR}/manifest.txt"

LOG_FILE="${RUN_DIR}/run.log"
set +e
env \
  DOCKER_TTY_FLAGS= \
  TIANJI_USD="$RUNNER_USD" \
  FRANKA_TRACE_DIR="$(dirname -- "$TRACE_PATH")" \
  FRANKA_TRACE_FILE="$(basename -- "$TRACE_PATH")" \
  TIANJI_NUM_ENVS="$NUM_ENVS" \
  TIANJI_HEADLESS=1 \
  TIANJI_REPLAY_POLICY=franka_eef_trace_tianji_ik \
  TIANJI_REPLAY_DIAG_DIR="${RUN_DIR}/diagnostics" \
  TIANJI_REPLAY_DIAG_FILE=replay.npz \
  TIANJI_EEF_OFFSET_POS="0 -0.095 0" \
  TIANJI_EEF_OFFSET_ROT="0.499998163 0.5 -0.5 0.500001837" \
  TIANJI_REPLAY_ALIGN_START=0 \
  TIANJI_REPLAY_ROTATE_POSITIONS=0 \
  TIANJI_REPLAY_IK_ROOT_POS="0 0 -0.697" \
  TIANJI_REPLAY_START_HOLD_STEPS=60 \
  TIANJI_LEFT_GRIPPER_ACTUATOR_EXPR='^finger_joint$' \
  TIANJI_RIGHT_GRIPPER_ACTUATOR_EXPR='^finger_joint_0$' \
  TIANJI_LEGACY_GRIPPER_VELOCITY=1.0 \
  TIANJI_LEFT_CONTACT_GRIPPER_PRIM="CosmosFrankaRobotiq_L/Robotiq_2F_85/left_inner_finger" \
  TIANJI_EXTRA_ARGS="--output-folder-name ${OUTPUT_NAME} --video-mode ${VIDEO_MODE}" \
  "$RUNNER_SCRIPT" 2>&1 | tee "$LOG_FILE"
pipeline_status=("${PIPESTATUS[@]}")
runner_status="${pipeline_status[0]}"
tee_status="${pipeline_status[1]}"
set -e
chmod 0664 "$LOG_FILE"

COMPLETION_REPORT="${RUN_DIR}/completion_validation.json"
COMPLETION_LOG="${RUN_DIR}/completion_validation.log"
set +e
python3 "$VALIDATE_SCRIPT" \
  --robolab-output "$ROBOLAB_OUTPUT" \
  --diagnostics-dir "${RUN_DIR}/diagnostics" \
  --run-log "$LOG_FILE" \
  --num-envs "$NUM_ENVS" \
  --expected-steps 218 \
  --report "$COMPLETION_REPORT" \
  > "$COMPLETION_LOG" 2>&1
completion_status=$?
set -e
chmod 0664 "$COMPLETION_REPORT" "$COMPLETION_LOG" 2>/dev/null || true
cat "$COMPLETION_LOG" || true
fatal_log_detected=0
if grep -Eq 'Traceback \(most recent call last\):|torch\._C\._LinAlgError:|Fatal Python error:|Segmentation fault|Aborted \(core dumped\)|terminated with error' "$LOG_FILE"; then
  fatal_log_detected=1
fi

copy_status=0
video_count=0
if [[ -d "$ROBOLAB_OUTPUT" ]]; then
  while IFS= read -r -d '' source_video; do
    relative="${source_video#${ROBOLAB_OUTPUT}/}"
    target_video="${VIDEO_DIR}/${relative}"
    mkdir -p "$(dirname -- "$target_video")"
    cp -p -- "$source_video" "$target_video" || copy_status=1
    chmod 0664 "$target_video" 2>/dev/null || true
    video_count=$((video_count + 1))
  done < <(find "$ROBOLAB_OUTPUT" -type f -name '*.mp4' -print0)

  META_DIR="${RUN_DIR}/robolab_metadata"
  mkdir -p "$META_DIR"
  while IFS= read -r -d '' metadata; do
    relative="${metadata#${ROBOLAB_OUTPUT}/}"
    target="${META_DIR}/${relative}"
    mkdir -p "$(dirname -- "$target")"
    cp -p -- "$metadata" "$target" || copy_status=1
    chmod 0664 "$target" 2>/dev/null || true
  done < <(find "$ROBOLAB_OUTPUT" -type f \( -name '*.json' -o -name '*.jsonl' -o -name '*.hdf5' \) -print0)
fi

# Keep the original RoboLab 1x4 sensor video and add the familiar 2x2 layout.
if command -v ffmpeg >/dev/null 2>&1 && command -v ffprobe >/dev/null 2>&1; then
  while IFS= read -r -d '' raw_video; do
    dims="$(ffprobe -v error -select_streams v:0 -show_entries stream=width,height -of csv=s=x:p=0 "$raw_video" 2>/dev/null || true)"
    if [[ "$dims" == "2560x360" ]]; then
      converted="${raw_video%.mp4}_2x2.mp4"
      ffmpeg -nostdin -hide_banner -loglevel error -y -i "$raw_video" \
        -filter_complex '[0:v]crop=640:360:0:0[p0];[0:v]crop=640:360:640:0[p1];[0:v]crop=640:360:1280:0[p2];[0:v]crop=640:360:1920:0[p3];[p0][p3]hstack=inputs=2[top];[p1][p2]hstack=inputs=2[bottom];[top][bottom]vstack=inputs=2[out]' \
        -map '[out]' -c:v libx264 -preset medium -crf 18 -pix_fmt yuv420p -movflags +faststart \
        "$converted" || copy_status=1
      chmod 0664 "$converted" 2>/dev/null || true
    fi
  done < <(find "$VIDEO_DIR" -type f -name '*.mp4' ! -name '*_2x2.mp4' -print0)
fi

video_check_status=0
VIDEO_CHECK_LOG="${RUN_DIR}/video_validation.log"
: > "$VIDEO_CHECK_LOG"
if [[ "$VIDEO_MODE" != "none" ]]; then
  while IFS= read -r -d '' video; do
    printf 'decode: %s\n' "$video" >> "$VIDEO_CHECK_LOG"
    if ! ffmpeg -nostdin -hide_banner -loglevel error -i "$video" \
      -map 0:v:0 -f null - >> "$VIDEO_CHECK_LOG" 2>&1; then
      printf 'decode failed: %s\n' "$video" >> "$VIDEO_CHECK_LOG"
      video_check_status=1
    fi
  done < <(find "$VIDEO_DIR" -type f -name '*.mp4' -print0)
fi
chmod 0664 "$VIDEO_CHECK_LOG"

final_status="$runner_status"
if (( runner_status != 0 )); then
  final_status="$runner_status"
elif (( tee_status != 0 )); then
  final_status=74
elif (( completion_status != 0 )); then
  final_status=70
elif (( copy_status != 0 )); then
  final_status=74
elif (( video_check_status != 0 )); then
  final_status=74
elif [[ "$VIDEO_MODE" != "none" ]] && (( video_count == 0 )); then
  final_status=74
fi

cat > "${RUN_DIR}/status.txt" <<EOF
finished_at=$(date --iso-8601=seconds)
runner_exit_code=${runner_status}
tee_exit_code=${tee_status}
usd_prepare_exit_code=${usd_prepare_status}
fatal_log_detected=${fatal_log_detected}
completion_exit_code=${completion_status}
copy_exit_code=${copy_status}
video_validation_exit_code=${video_check_status}
final_exit_code=${final_status}
raw_video_count=${video_count}
shared_video_dir=${VIDEO_DIR}
completion_report=${COMPLETION_REPORT}
EOF
chmod 0664 "${RUN_DIR}/status.txt"

printf 'runner exit code: %s\n' "$runner_status"
printf 'completion validation exit code: %s\n' "$completion_status"
printf 'videos copied: %s\n' "$video_count"
printf 'shared video directory: %s\n' "$VIDEO_DIR"

exit "$final_status"
