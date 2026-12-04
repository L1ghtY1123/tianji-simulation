"""The simulator consumes the public camera-bearing Marvin model."""

from pathlib import Path
from collections import Counter
import threading
from unittest.mock import patch
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from marvin.project_paths import resolve_robot_urdf
from marvin.twin.mailbox import PhysicsMailbox
from marvin.twin.mujoco_bridge import (
    DEFAULT_URDF, GRIP_DRIVERS, build_marvin_runtime, run_twin_sim_mujoco,
)


def test_default_model_is_owned_by_simulation():
    assert Path(DEFAULT_URDF) == resolve_robot_urdf()
    assert Path(DEFAULT_URDF).is_relative_to(Path(__file__).resolve().parents[1])


def test_camera_visuals_and_mimic_couplings_survive_compilation():
    urdf_path = resolve_robot_urdf()
    root = ET.parse(urdf_path).getroot()
    runtime = build_marvin_runtime(urdf_path=urdf_path)
    model = runtime.model
    camera_meshes = [
        mesh for mesh in root.findall("./link/visual/geometry/mesh")
        if "Cam" in mesh.get("filename", "")
    ]
    assert len(camera_meshes) == 9
    mesh_uses = Counter(Path(mesh.get('filename')).stem for mesh in camera_meshes)
    for mesh in camera_meshes:
        mesh_id = model.mesh(Path(mesh.get("filename")).stem).id
        geom_ids = np.flatnonzero((model.geom_dataid == mesh_id) & (model.geom_type == mujoco.mjtGeom.mjGEOM_MESH))
        assert len(geom_ids) == mesh_uses[Path(mesh.get('filename')).stem]
        assert np.all(model.geom_contype[geom_ids] == 0)
        assert np.all(model.geom_conaffinity[geom_ids] == 0)
    assert model.neq == len(root.findall("./joint/mimic")) == 10
    assert model.nu == 16
    robot_contacts = [i for i in range(model.ngeom) if model.geom_contype[i] != 0 and model.geom(i).name != 'scene_floor']
    assert np.all(model.geom_group[robot_contacts] == 3)
    assert np.all(model.eq_active0)
    for equality_id, joint in enumerate(root.findall("./joint[mimic]")):
        mimic = joint.find("mimic")
        assert model.joint(model.eq_obj1id[equality_id]).name == joint.get("name")
        assert model.joint(model.eq_obj2id[equality_id]).name == mimic.get("joint")
        np.testing.assert_allclose(
            model.eq_data[equality_id, :5],
            [float(mimic.get("offset", 0)), float(mimic.get("multiplier", 1)), 0, 0, 0],
        )


def test_image_build_has_no_base_context():
    root = Path(__file__).resolve().parents[1]
    dockerfile = (root / "docker/mujoco/Dockerfile").read_text()
    launcher = (root / "scripts/run_mujoco_docker.sh").read_text()
    assert "--from=tianji_base" not in dockerfile
    assert "--build-context" not in launcher
    assert "COPY resources " in dockerfile


def test_snapshot_is_the_same_portable_camera_model():
    canonical = resolve_robot_urdf()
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
            def consume(self, *, include_gripper_torque=False):
                stopped.set()
                return super().consume(include_gripper_torque=include_gripper_torque)

        mailbox = OneStepMailbox()
        for arm in (0, 1):
            mailbox.set_gripper_fraction(arm, open_fraction)
        with patch("mujoco.MjData", return_value=data):
            run_twin_sim_mujoco(model, runtime.act_ids, mailbox, stop_event=stopped)
        for name in GRIP_DRIVERS:
            lower, upper = model.joint(name).range
            expected = lower + (upper - lower) * (1.0 - open_fraction)
            np.testing.assert_allclose(data.ctrl[runtime.act_ids[name]], expected, atol=1e-9)


def test_simulation_palette_preserves_authored_model():
    canonical = resolve_robot_urdf()
    authored = canonical.read_bytes()
    model = build_marvin_runtime().model
    observed = set()
    for index in range(model.ngeom):
        if model.geom_group[index] == 3 or model.geom_type[index] != mujoco.mjtGeom.mjGEOM_MESH:
            continue
        body = model.body(model.geom_bodyid[index]).name
        mesh = model.mesh(model.geom_dataid[index]).name
        if not body.startswith(('Link', 'Base', 'grip', 'TCP')):
            continue
        black = body.startswith(('grip', 'TCP')) or 'Cam' in mesh
        expected = [0., 0., 0., 1.] if black else [0.8470588235] * 3 + [1.]
        np.testing.assert_allclose(model.geom_rgba[index], expected, atol=1e-6)
        observed.add('black' if black else 'gray')
    assert observed == {'black', 'gray'}
    assert canonical.read_bytes() == authored
