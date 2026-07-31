"""Tests for the editable MuJoCo tabletop and dynamic obstacle."""

# ========================================
# MODIFICATION START: verify editable MuJoCo obstacle scene
# ========================================
import mujoco
import numpy as np
import pytest

from marvin.twin.mujoco_bridge import (
    build_marvin_runtime,
    run_twin_sim_mujoco,
)
from marvin.twin.scene_sync import SceneMailbox
from marvin.scenes import default_scene_configuration


def test_pickplace_model_has_one_fixed_tabletop_and_one_free_object():
    runtime = build_marvin_runtime(
        scene="pickplace",
        control_hz=1000.0,
    )
    model = runtime.model

    assert model.ngeom == runtime.robot_geom_count + 3
    tabletop_id = model.geom("scene_tabletop").id
    assert model.geom("scene_tabletop").type[0] == (
        mujoco.mjtGeom.mjGEOM_BOX
    )
    assert model.geom_bodyid[tabletop_id] == 0
    assert model.joint("scene_object_free").type[0] == (
        mujoco.mjtJoint.mjJNT_FREE
    )
    assert mujoco.mj_name2id(
        model,
        mujoco.mjtObj.mjOBJ_GEOM,
        "scene_table_0",
    ) == -1
    assert mujoco.mj_name2id(
        model,
        mujoco.mjtObj.mjOBJ_BODY,
        "cube_left",
    ) == -1


def test_object_uses_gravity_and_settles_on_floating_tabletop():
    runtime = build_marvin_runtime(
        scene="pickplace",
        control_hz=1000.0,
    )
    model = runtime.model
    data = mujoco.MjData(model)
    free_joint = model.joint("scene_object_free")
    velocity_start = int(free_joint.dofadr[0])

    for _ in range(1500):
        mujoco.mj_step(model, data)

    object_z = float(data.body("scene_object").xpos[2])
    assert object_z == pytest.approx(0.625, abs=0.004)
    assert abs(data.qvel[velocity_start + 2]) < 0.02


def pose_matrix(pose_wxyz):
    x, y, z, qw, qx, qy, qz = pose_wxyz
    rotation = np.array(
        [
            [
                1.0 - 2.0 * (qy * qy + qz * qz),
                2.0 * (qx * qy - qz * qw),
                2.0 * (qx * qz + qy * qw),
            ],
            [
                2.0 * (qx * qy + qz * qw),
                1.0 - 2.0 * (qx * qx + qz * qz),
                2.0 * (qy * qz - qx * qw),
            ],
            [
                2.0 * (qx * qz - qy * qw),
                2.0 * (qy * qz + qx * qw),
                1.0 - 2.0 * (qx * qx + qy * qy),
            ],
        ],
        dtype=np.float64,
    )
    matrix = np.eye(4, dtype=np.float64)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = [x, y, z]
    return matrix


def object_pose_from_data(model, data):
    start = int(model.joint("scene_object_free").qposadr[0])
    return np.asarray(data.qpos[start : start + 7], dtype=np.float64)


def test_table_edit_carries_object_and_clears_free_joint_velocity():
    runtime = build_marvin_runtime(
        scene="pickplace",
        control_hz=1000.0,
    )
    model = runtime.model
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    free_joint = model.joint("scene_object_free")
    velocity_start = int(free_joint.dofadr[0])
    data.qvel[velocity_start : velocity_start + 6] = [
        1.0,
        2.0,
        3.0,
        0.4,
        0.5,
        0.6,
    ]
    old_configuration = default_scene_configuration()
    old_relative = (
        np.linalg.inv(
            pose_matrix(old_configuration["table"]["pose_wxyz"])
        )
        @ pose_matrix(object_pose_from_data(model, data))
    )
    configuration = default_scene_configuration()
    configuration["table"]["size_m"] = [0.7, 0.8, 0.05]
    configuration["table"]["pose_wxyz"] = [
        0.4,
        0.2,
        0.8,
        0.9238795325,
        0.0,
        0.0,
        0.3826834324,
    ]
    snapshot = {
        "config_revision": 2,
        "configuration": configuration,
        "object_pose_source": "preserve_table_relative",
    }

    model, data, applied = runtime.scene_editor.apply(
        snapshot,
        model,
        data,
        viewer=None,
    )

    new_relative = (
        np.linalg.inv(pose_matrix(configuration["table"]["pose_wxyz"]))
        @ pose_matrix(object_pose_from_data(model, data))
    )
    assert new_relative == pytest.approx(old_relative, abs=1e-6)
    assert data.qvel[
        velocity_start : velocity_start + 6
    ] == pytest.approx(np.zeros(6))
    assert model.geom("scene_tabletop").size == pytest.approx(
        np.array([0.35, 0.4, 0.025])
    )
    assert runtime.scene_editor.applied_revision == 2
    assert applied is True
    assert runtime.model is model


def test_object_edit_teleports_with_new_physics_and_preserves_robot_qpos():
    runtime = build_marvin_runtime(
        scene="pickplace",
        control_hz=1000.0,
    )
    model = runtime.model
    data = mujoco.MjData(model)
    robot_qpos_addresses = [
        int(model.joint(f"Joint{index}_L").qposadr[0])
        for index in range(1, 8)
    ]
    robot_qpos = np.radians(
        [5.0, 10.0, -15.0, 20.0, -25.0, 30.0, -35.0]
    )
    data.qpos[robot_qpos_addresses] = robot_qpos
    mujoco.mj_forward(model, data)
    configuration = default_scene_configuration()
    configuration["object"] = {
        "size_m": [0.08, 0.06, 0.04],
        "pose_wxyz": [0.45, 0.1, 0.75, 1.0, 0.0, 0.0, 0.0],
        "mass_kg": 0.12,
        "friction": [1.2, 0.01, 0.001],
    }

    model, data, applied = runtime.scene_editor.apply(
        {
            "config_revision": 2,
            "configuration": configuration,
            "object_pose_source": "configured",
        },
        model,
        data,
    )

    assert applied is True
    assert data.qpos[robot_qpos_addresses] == pytest.approx(robot_qpos)
    assert object_pose_from_data(model, data) == pytest.approx(
        configuration["object"]["pose_wxyz"]
    )
    assert model.geom("scene_object_geom").size == pytest.approx(
        np.array([0.04, 0.03, 0.02])
    )
    object_body_id = model.body("scene_object").id
    assert model.body_mass[object_body_id] == pytest.approx(0.12)
    assert model.geom("scene_object_geom").friction == pytest.approx(
        np.array([1.2, 0.01, 0.001])
    )


class HoldAdapter:
    def __init__(self):
        self.publish_count = 0

    def consume(self):
        return [None, None], [None, None], [1.0, 1.0]

    def publish_state(self, positions, velocities):
        self.publish_count += 1


def test_sim_loop_applies_scene_mailbox_and_publishes_actual_pose():
    runtime = build_marvin_runtime(
        scene="pickplace",
        control_hz=1000.0,
    )
    mailbox = SceneMailbox()
    configuration = default_scene_configuration()
    configuration["object"]["pose_wxyz"] = [
        0.45,
        0.1,
        0.75,
        1.0,
        0.0,
        0.0,
        0.0,
    ]
    mailbox.submit_configuration(
        {
            "config_revision": 2,
            "configuration": configuration,
            "object_pose_source": "configured",
        }
    )
    adapter = HoldAdapter()

    run_twin_sim_mujoco(
        runtime.model,
        runtime.act_ids,
        adapter,
        duration=0.01,
        scene_editor=runtime.scene_editor,
        scene_mailbox=mailbox,
    )

    physics = mailbox.consume_physics()
    assert runtime.scene_editor.applied_revision == 2
    assert physics["applied_revision"] == 2
    assert physics["object_pose_wxyz"][:3] == pytest.approx(
        [0.45, 0.1, 0.75],
        abs=0.002,
    )
    assert adapter.publish_count > 1


def test_invalid_scene_revision_does_not_stop_pd_physics_loop():
    runtime = build_marvin_runtime(
        scene="pickplace",
        control_hz=1000.0,
    )
    mailbox = SceneMailbox()
    mailbox.submit_configuration(
        {
            "config_revision": 2,
            "configuration": {
                "table": {},
                "object": {},
            },
            "object_pose_source": "configured",
        }
    )
    adapter = HoldAdapter()

    run_twin_sim_mujoco(
        runtime.model,
        runtime.act_ids,
        adapter,
        duration=0.005,
        scene_editor=runtime.scene_editor,
        scene_mailbox=mailbox,
    )

    assert runtime.scene_editor.applied_revision == 1
    assert mailbox.apply_error()
    assert adapter.publish_count > 1
# ========================================
# MODIFICATION END: verify editable MuJoCo obstacle scene
# ========================================
