"""Regression checks for relocating both repositories to any parent directory."""

# ==================== SDK_CUROBO 修改开始：路径迁移回归测试 ====================
from pathlib import Path
import re
# ========================================
# MODIFICATION START: execute the simulation launcher help contract
# ========================================
import subprocess
# ========================================
# MODIFICATION END: execute the simulation launcher help contract
# ========================================


SIMULATION_ROOT = Path(__file__).resolve().parents[1]


# ========================================
# MODIFICATION START: cover the cuRobo startup readiness budget
# ========================================
def test_sim_console_default_web_wait_covers_curobo_startup_budget():
    completed = subprocess.run(
        [
            "bash",
            str(
                SIMULATION_ROOT
                / "scripts"
                / "sim_console_docker.sh"
            ),
            "--help",
        ],
        check=True,
        capture_output=True,
        text=True,
    )

    match = re.search(
        r"TIANJI_WEB_WAIT_SECONDS\s+Web console readiness timeout "
        r"\(default: (\d+)\)",
        completed.stdout,
    )

    assert match is not None
    assert int(match.group(1)) >= 180
# ========================================
# MODIFICATION END: cover the cuRobo startup readiness budget
# ========================================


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


# ========================================
# MODIFICATION START: require a Docker-only console runtime
# ========================================
def test_docker_console_uses_image_runtime_and_simulation_network_defaults():
    source = (
        SIMULATION_ROOT / "scripts" / "sim_console_docker.sh"
    ).read_text(encoding="utf-8")

    assert 'BASH_SOURCE[0]' in source
    assert 'TIANJI_BASE_ROOT' in source
    assert 'CONDA_PREFIX' not in source
    assert 'jodell-console:${version}' in source
    assert 'tianji-base-console:${version}-cpu' in source
    assert 'CONSOLE_RUNTIME=extension' in source
    assert '-m tianji_web' in source
    assert '--profile marvin' in source
    assert '--entrypoint /usr/local/bin/python' in source
    assert 'docker run --detach ${CUROBO_GPU:+--gpus all}' in source
    assert "/home/" not in source
    assert '.venv' not in source
    assert 'TIANJI_WEB_SITE_PACKAGES' not in source
    assert '--network "$NET" --ip "$CONTAINER_IP"' in source
    assert '--default-robot-ip "$ROBOT_IP"' in source
    assert '--cap-drop ALL' in source
    assert '--workdir "$BASE_ROOT"' in source
    assert '--no-cameras' in source
    assert '--env CUROBO_SERVICE_BIND_HOST=0.0.0.0' in source


def test_mujoco_twin_connects_to_web_owned_scene_service():
    source = (
        SIMULATION_ROOT / "scripts" / "run_mujoco_docker.sh"
    ).read_text(encoding="utf-8")

    assert 'SCENE_HOST="${TIANJI_SIM_CONSOLE_IP:-172.30.0.2}"' in source
    assert 'SCENE_PORT="${TIANJI_SCENE_PORT:-8000}"' in source
    assert '--curobo-host "$SCENE_HOST"' in source
    assert '--curobo-port "$SCENE_PORT"' in source


# ========================================
# MODIFICATION END: require a Docker-only console runtime
# ========================================
# ========================================
# MODIFICATION START: require the simulation console to load cuRobo V2 source
# ========================================
def test_curobo_console_supports_extension_image_and_legacy_v2_source():
    source = (
        SIMULATION_ROOT / "scripts" / "sim_console_docker.sh"
    ).read_text(encoding="utf-8")

    assert "TIANJI_CUROBO_ROOT" in source
    assert 'IMAGE="jodell-console:${version}"' in source
    assert "$CUROBO_ROOT/curobo:$CUROBO_PYTHON_ROOT/curobo:ro" in source
    assert "PYTHONPATH=$CUROBO_PYTHON_ROOT:$BASE_ROOT" in source
    assert "from curobo.types import ToolPoseCriteria" in source


# ========================================
# MODIFICATION END: require the simulation console to load cuRobo V2 source
# ========================================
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
    extension_entry = tianji_base / "tianji_web" / "__main__.py"
    if extension_entry.is_file():
        source = extension_entry.read_text(encoding="utf-8")
        deployment = (
            tianji_base / "tianji_web" / "core" / "deployment.py"
        ).read_text(encoding="utf-8")

        assert '"--default-robot-ip"' in source
        assert 'choices=("core", "marvin")' in source
        assert 'choices=VALID_RUNTIME_MODES' in source
        assert "JODELL_DEFAULT_ROBOT_IP" in deployment
        return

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
