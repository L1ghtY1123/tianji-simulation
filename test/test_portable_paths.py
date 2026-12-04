from pathlib import Path
import subprocess
import re
SIMULATION_ROOT = Path(__file__).resolve().parents[1]

def test_mujoco_scene_server_has_no_base_scene_dependency():
    source = (SIMULATION_ROOT / 'scripts/run_mujoco_docker.sh').read_text(encoding='utf8')
    assert '--scene-bind 0.0.0.0' in source
    assert '--scene-api-port "$SCENE_API_PORT"' in source
    assert '--scene-host' not in source
    assert 'PICKPLACE_SCENE_ROOT' not in source

def test_runtime_files_have_no_peer_checkout_paths():
    for root in [SIMULATION_ROOT / "marvin", SIMULATION_ROOT / "scripts"]:
        for path in root.rglob("*.py"):
            source = path.read_text()
            assert not re.search(r"/home/[^/]+/(?:projects/)?tianji_base", source), str(path)
            assert "resolve_tianji_base_root" not in source, str(path)
