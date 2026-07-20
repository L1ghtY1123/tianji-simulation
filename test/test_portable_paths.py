"""Regression checks for relocating both repositories to any parent directory."""

# ==================== SDK_CUROBO 修改开始：路径迁移回归测试 ====================
from pathlib import Path
import re


SIMULATION_ROOT = Path(__file__).resolve().parents[1]


def test_runtime_files_have_no_legacy_home_directory_dependencies():
    runtime_files = [
        SIMULATION_ROOT / "marvin" / "curobo_service.py",
        SIMULATION_ROOT / "marvin" / "twin" / "mujoco_bridge.py",
        SIMULATION_ROOT / "scripts" / "run_digital_twin.py",
        SIMULATION_ROOT / "scripts" / "sim_console_conda.sh",
        SIMULATION_ROOT / "scripts" / "sim_console_docker.sh",
        SIMULATION_ROOT / "scripts" / "sync_urdf_snapshot.py",
        SIMULATION_ROOT / "scripts" / "pickplace_demo.py",
        SIMULATION_ROOT / "test" / "test_twin_with_sdk.py",
    ]

    failures = {}
    for path in runtime_files:
        source = path.read_text(encoding="utf-8")
        legacy_paths = re.findall(
            r"/home/[^/]+/(?:projects/)?tianji_base",
            source,
        )
        if legacy_paths:
            failures[str(path.relative_to(SIMULATION_ROOT))] = legacy_paths

    assert failures == {}


def test_docker_console_uses_active_conda_and_simulation_network_defaults():
    source = (
        SIMULATION_ROOT / "scripts" / "sim_console_docker.sh"
    ).read_text(encoding="utf-8")

    assert 'BASH_SOURCE[0]' in source
    assert 'TIANJI_BASE_ROOT' in source
    assert 'CONDA_PREFIX' in source
    assert '$CONDA_PREFIX:$CONDA_PREFIX:ro' in source
    assert '$CONDA_PREFIX/bin/python' in source
    assert 'import fcl, flask, meshcat, numpy, trimesh, yourdfpy' in source
    assert "/home/" not in source
    assert '.venv' not in source
    assert 'TIANJI_WEB_SITE_PACKAGES' not in source
    assert 'MARVIN_DEFAULT_ROBOT_IP="172.30.0.1"' in source
    assert 'CUROBO_PLANNER_URL="http://172.30.0.1:8010"' in source
    assert (
        'NO_PROXY="localhost,127.0.0.1,::1,172.30.0.1,172.30.0.2"'
        in source
    )
    assert (
        'no_proxy="localhost,127.0.0.1,::1,172.30.0.1,172.30.0.2"'
        in source
    )
    assert '--no-cameras' in source


def test_conda_console_launcher_delegates_to_isolated_sim_console():
    launcher = SIMULATION_ROOT / "scripts" / "sim_console_conda.sh"

    assert launcher.is_file()
    source = launcher.read_text(encoding="utf-8")
    assert "BASH_SOURCE[0]" in source
    assert "CONDA_PREFIX" in source
    assert 'exec "$SCRIPT_DIR/sim_console_docker.sh"' in source
    assert "/home/" not in source
    assert ".venv" not in source


def test_web_simulation_ip_is_configurable_without_automatic_connect():
    tianji_base = SIMULATION_ROOT.parent / "tianji_base"
    web_source = (tianji_base / "marvin_web.py").read_text(encoding="utf-8")
    template = (
        tianji_base / "web" / "templates" / "index.html"
    ).read_text(encoding="utf-8")
    frontend = (
        tianji_base / "web" / "static" / "app.js"
    ).read_text(encoding="utf-8")

    assert 'MARVIN_DEFAULT_ROBOT_IP' in web_source
    assert 'default_robot_ip=DEFAULT_ROBOT_IP' in web_source
    assert 'value="{{ default_robot_ip }}"' in template
    connect_call = 'api("/api/connect"'
    assert frontend.count(connect_call) == 1
    assert '$(' + '"btnConnect"' + ').onclick' in frontend
# ==================== SDK_CUROBO 修改结束 ====================
