"""Boundary tests for the shared pick-place scene runtime."""

from __future__ import annotations

import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


SIMULATION_ROOT = Path(__file__).resolve().parents[1]
os.environ.setdefault(
    "TIANJI_BASE_ROOT",
    str(SIMULATION_ROOT.parent / "tianji_base"),
)

from marvin import project_paths, scenes  # noqa: E402


class SceneRuntimeBoundaryTests(unittest.TestCase):
    def test_pickplace_scene_root_follows_the_selected_base_checkout(self):
        resolver = getattr(project_paths, "resolve_pickplace_scene_root", None)
        self.assertTrue(callable(resolver))

        with tempfile.TemporaryDirectory() as directory:
            temporary_root = Path(directory)
            selected_base = temporary_root / "selected-base"
            disconnected_scene = temporary_root / "disconnected-scene"
            resolved = resolver(
                environ={
                    "TIANJI_BASE_ROOT": str(selected_base),
                    "TIANJI_PICKPLACE_SCENE_ROOT": str(disconnected_scene),
                },
                simulation_root=temporary_root / "tianji-simulation",
            )

        self.assertEqual(
            resolved,
            selected_base.resolve()
            / "extensions"
            / "models"
            / "pickplace-scene",
        )

    def test_tianji_base_root_uses_sibling_and_explicit_override(self):
        with tempfile.TemporaryDirectory() as directory:
            temporary_root = Path(directory)
            simulation_root = temporary_root / "tianji-simulation"
            sibling_root = temporary_root / "tianji_base"
            explicit_root = temporary_root / "selected-base"

            sibling = project_paths.resolve_tianji_base_root(
                environ={},
                simulation_root=simulation_root,
            )
            explicit = project_paths.resolve_tianji_base_root(
                environ={"TIANJI_BASE_ROOT": str(explicit_root)},
                simulation_root=simulation_root,
            )
            legacy_root = temporary_root / "legacy-base"
            legacy_ignored = project_paths.resolve_tianji_base_root(
                environ={"TIANJI_SDK_ROOT": str(legacy_root)},
                simulation_root=simulation_root,
            )
            preferred = project_paths.resolve_tianji_base_root(
                environ={
                    "TIANJI_BASE_ROOT": str(explicit_root),
                    "TIANJI_SDK_ROOT": str(legacy_root),
                },
                simulation_root=simulation_root,
            )

        self.assertEqual(sibling, sibling_root.resolve())
        self.assertEqual(explicit, explicit_root.resolve())
        self.assertEqual(legacy_ignored, sibling_root.resolve())
        self.assertEqual(preferred, explicit_root.resolve())

    def test_mujoco_scene_uses_authoritative_scene_runtime_functions(self):
        import scene_runtime

        self.assertIs(
            scenes.default_scene_configuration,
            scene_runtime.default_scene_configuration,
        )
        self.assertIs(
            scenes.validate_scene_configuration,
            scene_runtime.validate_scene_configuration,
        )

    def test_mujoco_image_and_launcher_carry_the_scene_owner(self):
        launcher = (
            SIMULATION_ROOT / "scripts" / "run_mujoco_docker.sh"
        ).read_text(encoding="utf-8")
        dockerfile = (
            SIMULATION_ROOT / "docker" / "mujoco" / "Dockerfile"
        ).read_text(encoding="utf-8")

        self.assertIn(
            '--build-context "tianji_base=$BASE_ROOT"',
            launcher,
        )
        self.assertIn(
            '"$PICKPLACE_SCENE_ROOT:'
            '/opt/tianji-base/extensions/models/pickplace-scene:ro"',
            launcher,
        )
        self.assertIn(
            "TIANJI_BASE_ROOT=/opt/tianji-base",
            launcher,
        )
        self.assertIn(
            "COPY --from=tianji_base "
            "extensions/models/pickplace-scene/scene_runtime",
            dockerfile,
        )
        self.assertIn(
            "PYTHONPATH=/opt/tianji-base/extensions/models/pickplace-scene",
            dockerfile,
        )
        self.assertNotIn("TIANJI_PICKPLACE_SCENE_ROOT", launcher)
        self.assertNotIn("TIANJI_PICKPLACE_SCENE_ROOT", dockerfile)

    def test_digital_twin_exposes_only_scene_service_endpoint(self):
        completed = subprocess.run(
            [
                sys.executable,
                str(SIMULATION_ROOT / "scripts" / "run_digital_twin.py"),
                "--help",
            ],
            check=True,
            capture_output=True,
            text=True,
            env={
                **os.environ,
                "TIANJI_BASE_ROOT": str(SIMULATION_ROOT.parent / "tianji_base"),
            },
        )

        self.assertIn("--scene-host", completed.stdout)
        self.assertIn("--scene-port", completed.stdout)
        self.assertNotIn("--no-curobo-service", completed.stdout)
        self.assertNotIn("--curobo-host", completed.stdout)
        self.assertNotIn("--tianji-base", completed.stdout)

    def test_legacy_simulation_curobo_service_is_absent(self):
        obsolete_paths = (
            "marvin/curobo_scene.py",
            "marvin/curobo_service.py",
            "scripts/run_curobo_planner_service.py",
            "test/test_curobo_service.py",
        )

        for relative_path in obsolete_paths:
            with self.subTest(path=relative_path):
                self.assertFalse((SIMULATION_ROOT / relative_path).exists())

    def test_web_curobo_sidecar_startup_contract_is_preserved(self):
        launcher = (
            SIMULATION_ROOT / "scripts" / "sim_console_docker.sh"
        ).read_text(encoding="utf-8")
        mujoco_launcher = (
            SIMULATION_ROOT / "scripts" / "run_mujoco_docker.sh"
        ).read_text(encoding="utf-8")

        self.assertIn("--with-curobo", launcher)
        self.assertIn("JODELL_CUROBO_AUTOSTART=1", launcher)
        self.assertIn(
            "$CUROBO_ROOT/curobo:$CUROBO_PYTHON_ROOT/curobo:ro",
            launcher,
        )
        self.assertIn(
            "docker run --detach ${CUROBO_GPU:+--gpus all}",
            launcher,
        )
        self.assertIn(
            "scripts/sim_console_docker.sh --backend mujoco --with-curobo",
            mujoco_launcher,
        )


if __name__ == "__main__":
    unittest.main()
