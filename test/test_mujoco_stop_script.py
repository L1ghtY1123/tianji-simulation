"""Stop lifecycle regression without a Docker daemon or robot connection."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]
BASH = shutil.which("bash")
if os.name == "nt":
    BASH = next((str(path) for path in (
        Path("C:/MyProgram/Git/bin/bash.exe"),
        Path("C:/Program Files/Git/bin/bash.exe"),
    ) if path.exists()), None)


def shell_path(path):
    text = Path(path).resolve().as_posix()
    return f"/{text[0].lower()}{text[2:]}" if os.name == "nt" else text


@unittest.skipUnless(BASH, "requires bash")
class MujocoStopTests(unittest.TestCase):
    def run_stop(self, scenario, arguments="--stop"):
        with tempfile.TemporaryDirectory() as directory:
            fixture = Path(directory)
            bin_dir = fixture / "bin"
            bin_dir.mkdir()
            docker = bin_dir / "docker"
            docker.write_text('''#!/usr/bin/env bash
set -eu
printf '%s\\n' "$*" >> "$ACTION_LOG"
if [[ "$1" == container ]]; then
  [[ "$SCENARIO" == launch ]] && exit 1
  if [[ "$*" == *owner-uid* ]]; then
    if [[ "$SCENARIO" == wrong-owner ]]; then echo 'true other'; else echo "true $(id -u)"; fi
  elif [[ "$*" == *State.Running* ]]; then
    if [[ -f "$TEST_STATE/stopped" ]]; then echo false; else echo true; fi
  elif [[ -f "$TEST_STATE/removed" ]]; then
    exit 1
  fi
elif [[ "$1" == image ]]; then
  exit 0
elif [[ "$1" == network ]]; then
  case "$*" in
    *Driver*) echo bridge ;;
    *Internal*) echo true ;;
    *IPAM*) echo '172.30.0.0/24 172.30.0.1' ;;
  esac
elif [[ "$1" == run ]]; then
  exit 0
elif [[ "$1" == stop ]]; then
  touch "$TEST_STATE/stopped"
elif [[ "$1" == rm ]]; then
  if [[ "$SCENARIO" == normal ]]; then touch "$TEST_STATE/removed"; exit 0; fi
  touch "$TEST_STATE/removing"
  echo 'removal of container is already in progress' >&2
  exit 1
else
  exit 2
fi
''', encoding="utf-8")
            docker.chmod(0o755)
            sleep = bin_dir / "sleep"
            sleep.write_text('''#!/usr/bin/env bash
printf 'wait\\n' >> "$ACTION_LOG"
if [[ "$SCENARIO" == delayed && -f "$TEST_STATE/removing" ]]; then
  touch "$TEST_STATE/removed"
fi
exit 0
''', encoding="utf-8")
            sleep.chmod(0o755)
            log = fixture / "actions"
            command = f'export PATH="{shell_path(bin_dir)}:$PATH"; exec bash "{shell_path(ROOT / "scripts/run_mujoco_docker.sh")}" {arguments}'
            result = subprocess.run([BASH, "-c", command], env={
                **os.environ, "SCENARIO": scenario, "ACTION_LOG": shell_path(log),
                "TEST_STATE": shell_path(fixture), "TIANJI_MUJOCO_GPU": "none",
                "TIANJI_MUJOCO_CONTAINER": "test-twin", "TIANJI_MUJOCO_STOP_SECONDS": "5", "TIANJI_MUJOCO_LIVE_SOURCE": "0",
            }, capture_output=True, text=True, encoding="utf-8", timeout=20)
            return result, log.read_text(encoding="utf-8")

    def test_detached_exit_keeps_state_and_bounded_logs_for_diagnosis(self):
        result, actions = self.run_stop("launch", "--headless --gpu none --detach")
        self.assertEqual(0, result.returncode, result.stderr)
        run = next(line for line in actions.splitlines() if line.startswith("run "))
        self.assertNotIn("--rm", run)
        self.assertIn("--log-opt max-size=10m", run)
        self.assertIn("--log-opt max-file=2", run)

    def test_waits_for_daemon_auto_remove_to_finish(self):
        result, actions = self.run_stop("delayed")
        self.assertEqual(0, result.returncode, result.stderr)
        self.assertIn("stop --timeout 5 test-twin", actions)
        self.assertIn("wait", actions)
        self.assertNotIn("rm -f", actions)

    def test_reports_cleanup_failure_if_container_never_disappears(self):
        result, actions = self.run_stop("stuck")
        self.assertNotEqual(0, result.returncode)
        self.assertIn("failed to remove stopped container", result.stderr)
        self.assertNotIn("rm -f", actions)

    def test_normal_stop_needs_no_wait(self):
        result, actions = self.run_stop("normal")
        self.assertEqual(0, result.returncode, result.stderr)
        self.assertNotIn("wait", actions)

    def test_never_stops_another_owner(self):
        result, actions = self.run_stop("wrong-owner")
        self.assertNotEqual(0, result.returncode)
        self.assertNotIn("stop --timeout", actions)
        self.assertNotIn("rm test-twin", actions)


if __name__ == "__main__":
    unittest.main()
