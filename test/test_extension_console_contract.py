"""Contracts for running the Core/Extension console with stable sim commands."""

from pathlib import Path
import unittest


ROOT = Path(__file__).resolve().parents[1]


class ExtensionConsoleContractTests(unittest.TestCase):
    def test_stable_console_script_detects_and_runs_extension_architecture(self):
        source = (ROOT / "scripts" / "sim_console_docker.sh").read_text(
            encoding="utf-8"
        )
        self.assertIn('tianji_web/__main__.py', source)
        self.assertIn('CONSOLE_RUNTIME=extension', source)
        self.assertIn('-m tianji_web', source)
        self.assertIn('--profile marvin', source)
        self.assertIn('/api/core/v1/health', source)
        self.assertNotIn('/home/guangyu', source)

    def test_mujoco_uses_the_web_extension_scene_api_on_port_8000(self):
        launcher = (ROOT / "scripts" / "run_mujoco_docker.sh").read_text(
            encoding="utf-8"
        )
        synchronizer = (ROOT / "marvin" / "twin" / "scene_sync.py").read_text(
            encoding="utf-8"
        )
        self.assertIn('TIANJI_SCENE_PORT:-8000', launcher)
        self.assertIn(
            'jodell.workcell.pickplace-scene/v1/scene', synchronizer
        )
        self.assertNotIn('SDK_curobo', synchronizer)

    def test_mujoco_scene_imports_the_public_scene_runtime_boundary(self):
        source = (ROOT / "marvin" / "scenes.py").read_text(encoding="utf-8")
        self.assertNotIn('SDK_curobo', source)
        self.assertNotIn('extensions/models', source)
        self.assertIn('from scene_runtime import', source)
        self.assertIn('default_scene_configuration,', source)
        self.assertIn('validate_scene_configuration,', source)


if __name__ == "__main__":
    unittest.main()
