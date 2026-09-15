"""The simulator consumes the public camera-bearing Marvin model."""

from pathlib import Path
import threading
from unittest.mock import patch
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from marvin.project_paths import resolve_tianji_base_root
from marvin.twin.mailbox import PhysicsMailbox
from marvin.twin.mujoco_bridge import (
    DEFAULT_URDF, GRIP_DRIVERS, build_marvin_runtime, run_twin_sim_mujoco,
)


MODEL_RELATIVE_PATH = (
    Path("extensions/models/marvin-model/resources")
    / "Marvin_M6_RAG100P_description/Marvin_M6_RAG100P_relpath.urdf"
)


def test_default_model_is_the_selected_base_camera_model():
    assert Path(DEFAULT_URDF) == resolve_tianji_base_root() / MODEL_RELATIVE_PATH


def test_camera_visuals_and_mimic_couplings_survive_compilation():
    urdf_path = resolve_tianji_base_root() / MODEL_RELATIVE_PATH
    root = ET.parse(urdf_path).getroot()
    runtime = build_marvin_runtime(urdf_path=urdf_path)
    model = runtime.model
    camera_meshes = [
        mesh for mesh in root.findall("./link/visual/geometry/mesh")
        if "Cam" in mesh.get("filename", "")
    ]
    assert len(camera_meshes) == 9
    for mesh in camera_meshes:
        mesh_id = model.mesh(Path(mesh.get("filename")).stem).id
        geom_ids = np.flatnonzero(model.geom_dataid == mesh_id)
        assert len(geom_ids) == 1
        assert model.geom_contype[geom_ids[0]] == 0
        assert model.geom_conaffinity[geom_ids[0]] == 0
        assert model.geom_type[geom_ids[0]] == mujoco.mjtGeom.mjGEOM_MESH
    assert model.neq == len(root.findall("./joint/mimic")) == 10
    assert model.nu == 16
    assert np.all(model.geom_group[model.geom_contype != 0] == 3)
    assert np.all(model.eq_active0)
    for equality_id, joint in enumerate(root.findall("./joint[mimic]")):
        mimic = joint.find("mimic")
        assert model.joint(model.eq_obj1id[equality_id]).name == joint.get("name")
        assert model.joint(model.eq_obj2id[equality_id]).name == mimic.get("joint")
        np.testing.assert_allclose(
            model.eq_data[equality_id, :5],
            [float(mimic.get("offset", 0)), float(mimic.get("multiplier", 1)), 0, 0, 0],
        )


def test_docker_uses_the_selected_public_robot_resource():
    simulation_root = Path(__file__).resolve().parents[1]
    launcher = (simulation_root / "scripts/run_mujoco_docker.sh").read_text(encoding="utf-8")
    dockerfile = (simulation_root / "docker/mujoco/Dockerfile").read_text(encoding="utf-8")
    model_directory = MODEL_RELATIVE_PATH.parent.as_posix()
    assert f'MARVIN_MODEL_ROOT="$BASE_ROOT/{model_directory}"' in launcher
    assert f'--volume "$MARVIN_MODEL_ROOT:/opt/tianji-base/{model_directory}:ro"' in launcher
    assert f"COPY --from=tianji_base {model_directory} /opt/tianji-base/{model_directory}" in dockerfile


def test_snapshot_is_the_same_portable_camera_model():
    canonical = resolve_tianji_base_root() / MODEL_RELATIVE_PATH
    snapshot = Path(__file__).resolve().parents[1] / "assets/marvin_urdf/marvin_with_grippers.urdf"
    assert snapshot.read_bytes() == canonical.read_bytes()
    for mesh in ET.parse(snapshot).getroot().iter("mesh"):
        assert (snapshot.parent / mesh.get("filename")).is_file()


def test_gripper_commands_use_the_authored_joint_range():
    runtime = build_marvin_runtime()
    model = runtime.model
    for open_fraction in (0.0, 0.5, 1.0):
        data = mujoco.MjData(model)
        stopped = threading.Event()

        class OneStepMailbox(PhysicsMailbox):
            def consume(self):
                stopped.set()
                return super().consume()

        mailbox = OneStepMailbox()
        for arm in (0, 1):
            mailbox.set_gripper_fraction(arm, open_fraction)
        with patch("mujoco.MjData", return_value=data):
            run_twin_sim_mujoco(model, runtime.act_ids, mailbox, stop_event=stopped)
        for name in GRIP_DRIVERS:
            lower, upper = model.joint(name).range
            expected = lower + (upper - lower) * (1.0 - open_fraction)
            np.testing.assert_allclose(data.ctrl[runtime.act_ids[name]], expected, atol=1e-9)
