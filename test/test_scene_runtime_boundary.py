"""The simulator resolves only its own resources or explicit data overrides."""
from pathlib import Path
import subprocess
import sys
from marvin import project_paths

ROOT = Path(__file__).resolve().parents[1]

def test_defaults_do_not_require_sibling_checkouts(tmp_path):
    assert project_paths.resolve_robot_urdf(environ={}, simulation_root=tmp_path) == tmp_path / "assets/marvin_urdf/marvin_with_grippers.urdf"
    assert project_paths.resolve_calibration(environ={}, simulation_root=tmp_path) == tmp_path / "resources/cameras/calibration.json"

def test_explicit_data_paths_override_defaults(tmp_path):
    paths = {"TIANJI_SIM_ROBOT_URDF": str(tmp_path / "robot.urdf"), "TIANJI_SIM_CALIBRATION": str(tmp_path / "calibration.json")}
    assert project_paths.resolve_robot_urdf(environ=paths) == tmp_path / "robot.urdf"
    assert project_paths.resolve_calibration(environ=paths) == tmp_path / "calibration.json"

def test_digital_twin_exposes_scene_api_without_peer_project_options():
    result = subprocess.run([sys.executable, str(ROOT / "scripts/run_digital_twin.py"), "--help"], check=True, capture_output=True, text=True)
    assert "--scene-api-port" in result.stdout
    assert "--tianji-base" not in result.stdout

def test_simulation_does_not_manage_base_or_algorithm_processes():
    for name in ["sim_console_docker.sh", "pickplace_demo.py", "run_curobo_planner_service.py"]:
        assert not (ROOT / "scripts" / name).exists()
