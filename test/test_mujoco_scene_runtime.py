"""Tests for the editable MuJoCo tabletop and dynamic obstacle."""

# ========================================
# MODIFICATION START: verify editable MuJoCo obstacle scene
# ========================================
import mujoco
import mujoco.viewer
import numpy as np
import pytest

from marvin.twin.mujoco_bridge import (
    ARM_JOINTS,
    build_marvin_runtime,
    run_twin_sim_mujoco,
)
from marvin.twin.scene_sync import SceneMailbox
from marvin.scenes import default_scene_configuration


def test_pickplace_model_has_one_fixed_tabletop_and_two_free_objects():
    runtime = build_marvin_runtime(
        scene="pickplace",
        control_hz=1000.0,
    )
    model = runtime.model

    assert model.ngeom == runtime.robot_geom_count + 4
    tabletop_id = model.geom("scene_tabletop").id
    assert model.geom("scene_tabletop").type[0] == (
        mujoco.mjtGeom.mjGEOM_BOX
    )
    assert model.geom_bodyid[tabletop_id] == 0
    assert model.joint("scene_object_free").type[0] == (
        mujoco.mjtJoint.mjJNT_FREE
    )
    assert model.joint("scene_target_free").type[0] == (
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


def test_scene_object_uses_stiff_high_priority_gripper_contact():
    runtime = build_marvin_runtime(
        scene="pickplace",
        control_hz=1000.0,
    )
    model = runtime.model
    object_geom = model.geom("scene_object_geom")
    target_geom = model.geom("scene_target_geom")

    assert object_geom.priority[0] == 1
    assert target_geom.priority[0] == 1
    assert object_geom.solref == pytest.approx(
        np.array([0.003, 1.0])
    )
    assert object_geom.solimp == pytest.approx(
        np.array([0.95, 0.99, 0.001, 0.5, 2.0])
    )

    configuration = default_scene_configuration()
    model, _, applied = runtime.scene_editor.apply(
        {
            "config_revision": 2,
            "configuration": configuration,
            "object_pose_source": "configured",
        },
        model,
        mujoco.MjData(model),
    )
    object_geom = model.geom("scene_object_geom")

    assert applied is True
    assert object_geom.priority[0] == 1
    assert object_geom.solref == pytest.approx(
        np.array([0.003, 1.0])
    )
    assert object_geom.solimp == pytest.approx(
        np.array([0.95, 0.99, 0.001, 0.5, 2.0])
    )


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
    expected_relative = old_relative.copy()
    expected_relative[2, 3] += (
        configuration["table"]["size_m"][2]
        - old_configuration["table"]["size_m"][2]
    ) / 2.0
    assert new_relative == pytest.approx(expected_relative, abs=1e-6)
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


# ========================================
# MODIFICATION START: preserve robot dynamics across collision recompile
# ========================================
def test_scene_resize_preserves_robot_dynamics_during_collision_recompile():
    runtime = build_marvin_runtime(
        scene="pickplace",
        control_hz=1000.0,
    )
    model = runtime.model
    data = mujoco.MjData(model)
    arm_qpos_addresses = [
        int(model.joint(name).qposadr[0])
        for arm_names in (
            [f"Joint{index}_L" for index in range(1, 8)],
            [f"Joint{index}_R" for index in range(1, 8)],
        )
        for name in arm_names
    ]
    arm_velocity_addresses = [
        int(model.joint(name).dofadr[0])
        for arm_names in (
            [f"Joint{index}_L" for index in range(1, 8)],
            [f"Joint{index}_R" for index in range(1, 8)],
        )
        for name in arm_names
    ]
    expected_qpos = np.radians(
        [5.0, -10.0, 15.0, -20.0, 25.0, -30.0, 35.0] * 2
    )
    expected_qvel = np.radians(
        [0.1, -0.2, 0.3, -0.4, 0.5, -0.6, 0.7] * 2
    )
    expected_ctrl = np.linspace(-1.0, 1.0, model.nu)
    data.qpos[arm_qpos_addresses] = expected_qpos
    data.qvel[arm_velocity_addresses] = expected_qvel
    data.ctrl[:] = expected_ctrl
    mujoco.mj_forward(model, data)
    expected_robot_body_poses = {
        model.body(body_id).name: (
            data.xpos[body_id].copy(),
            data.xquat[body_id].copy(),
        )
        for body_id in range(1, model.nbody)
        if not (model.body(body_id).name or "").startswith("scene_")
    }

    configuration = default_scene_configuration()
    configuration["object"]["size_m"] = [0.12, 0.08, 0.10]

    updated_model, updated_data, applied = runtime.scene_editor.apply(
        {
            "config_revision": 2,
            "configuration": configuration,
            "object_pose_source": "preserve_table_relative",
        },
        model,
        data,
    )

    assert applied is True
    assert updated_model is not model
    assert updated_data is not data
    assert updated_data.qpos[arm_qpos_addresses] == pytest.approx(
        expected_qpos
    )
    assert updated_data.qvel[arm_velocity_addresses] == pytest.approx(
        expected_qvel
    )
    assert updated_data.ctrl == pytest.approx(expected_ctrl)
    for body_name, (expected_position, expected_quaternion) in (
        expected_robot_body_poses.items()
    ):
        updated_body_id = updated_model.body(body_name).id
        assert updated_data.xpos[updated_body_id] == pytest.approx(
            expected_position
        )
        assert updated_data.xquat[updated_body_id] == pytest.approx(
            expected_quaternion
        )
    assert updated_model.geom("scene_object_geom").size == pytest.approx(
        np.array([0.06, 0.04, 0.05])
    )
# ========================================
# MODIFICATION END: preserve robot dynamics across collision recompile
# ========================================


# ========================================
# MODIFICATION START: preserve imported URDF frames across scene recompiles
# ========================================
def test_scene_recompile_preserves_imported_urdf_body_tree():
    runtime = build_marvin_runtime(
        scene="pickplace",
        control_hz=1000.0,
    )
    model = runtime.model
    data = mujoco.MjData(model)
    startup_pose_deg = np.asarray(
        [
            [-42.7, -56.2, 66.8, -117.6, -147.2, -10.5, 34.4],
            [42.7, -56.2, -66.8, -117.6, 147.2, -10.5, -34.4],
        ]
    )
    for arm_index, joint_names in enumerate(ARM_JOINTS):
        for joint_index, joint_name in enumerate(joint_names):
            data.qpos[int(model.joint(joint_name).qposadr[0])] = np.radians(
                startup_pose_deg[arm_index, joint_index]
            )
    mujoco.mj_forward(model, data)
    # Camera-bearing RAG100P export includes the 7.5 mm gripper mount offset.
    source_gripper_position = np.array(
        [0.4337784207248435, -0.1944683596719975, 0.9024712647387895]
    )
    gripper_body_name = "gripR_Link1_R"
    gripper_body_id = model.body(gripper_body_name).id
    expected_gripper_position = data.xpos[gripper_body_id].copy()
    assert expected_gripper_position == pytest.approx(
        source_gripper_position,
        abs=1e-6,
    )

    configuration = default_scene_configuration()
    configuration["object"]["size_m"] = [0.12, 0.08, 0.10]
    model, data, applied = runtime.scene_editor.apply(
        {
            "config_revision": 2,
            "configuration": configuration,
            "object_pose_source": "preserve_table_relative",
        },
        model,
        data,
    )

    assert applied is True
    assert data.xpos[model.body(gripper_body_name).id] == pytest.approx(
        expected_gripper_position,
        abs=1e-9,
    )
# ========================================
# MODIFICATION END: preserve imported URDF frames across scene recompiles
# ========================================


# ========================================
# MODIFICATION START: keep resized object colliding with tabletop
# ========================================
def test_resized_object_remains_supported_by_tabletop():
    runtime = build_marvin_runtime(
        scene="pickplace",
        control_hz=1000.0,
    )
    model = runtime.model
    data = mujoco.MjData(model)
    for geom_id in range(model.ngeom):
        geom_name = model.geom(geom_id).name or ""
        if not geom_name.startswith("scene_"):
            model.geom_contype[geom_id] = 0
            model.geom_conaffinity[geom_id] = 0

    configuration = default_scene_configuration()
    configuration["object"]["size_m"] = [0.05, 0.05, 0.30]
    configuration["object"]["pose_wxyz"][2] = 0.75
    model, data, applied = runtime.scene_editor.apply(
        {
            "config_revision": 2,
            "configuration": configuration,
            "object_pose_source": "configured",
        },
        model,
        data,
    )
    for geom_id in range(model.ngeom):
        geom_name = model.geom(geom_id).name or ""
        if not geom_name.startswith("scene_"):
            model.geom_contype[geom_id] = 0
            model.geom_conaffinity[geom_id] = 0

    for _ in range(2500):
        mujoco.mj_step(model, data)

    assert applied is True
    assert data.body("scene_object").xpos[2] == pytest.approx(
        0.75,
        abs=0.005,
    )
# ========================================
# MODIFICATION END: keep resized object colliding with tabletop
# ========================================

# ========================================
# MODIFICATION START: prevent high-speed tabletop tunnelling
# ========================================
def test_tall_object_vertical_impact_does_not_cross_thin_tabletop():
    runtime = build_marvin_runtime(
        scene="pickplace",
        control_hz=1000.0,
    )
    model = runtime.model
    data = mujoco.MjData(model)
    configuration = default_scene_configuration()
    configuration["table"]["size_m"] = [0.6, 0.9, 0.03]
    configuration["table"]["pose_wxyz"] = [
        0.5,
        0.0,
        0.58,
        1.0,
        0.0,
        0.0,
        0.0,
    ]
    configuration["object"]["size_m"] = [0.05, 0.05, 0.5]
    configuration["object"]["pose_wxyz"] = [
        0.5,
        0.0,
        0.845,
        1.0,
        0.0,
        0.0,
        0.0,
    ]
    configuration["object"]["mass_kg"] = 0.08
    model, data, applied = runtime.scene_editor.apply(
        {
            "config_revision": 2,
            "configuration": configuration,
            "object_pose_source": "configured",
        },
        model,
        data,
    )
    for geom_id in range(model.ngeom):
        geom_name = model.geom(geom_id).name or ""
        if not geom_name.startswith("scene_"):
            model.geom_contype[geom_id] = 0
            model.geom_conaffinity[geom_id] = 0

    free_joint = model.joint("scene_object_free")
    velocity_start = int(free_joint.dofadr[0])
    data.qvel[velocity_start + 2] = -9.0
    lowest_object_z = float(data.body("scene_object").xpos[2])
    for _ in range(3000):
        mujoco.mj_step(model, data)
        lowest_object_z = min(
            lowest_object_z,
            float(data.body("scene_object").xpos[2]),
        )

    assert applied is True
    assert lowest_object_z > 0.815
    assert data.body("scene_object").xpos[2] == pytest.approx(
        0.845,
        abs=0.002,
    )
# ========================================
# MODIFICATION END: prevent high-speed tabletop tunnelling
# ========================================


# ========================================
# MODIFICATION START: serialize live scene edits with MuJoCo rendering
# ========================================
class RecordingViewer:
    def __init__(self):
        self.lock_entries = 0

    def is_running(self):
        return True

    def lock(self):
        viewer = self

        class ViewerLock:
            def __enter__(self):
                viewer.lock_entries += 1

            def __exit__(self, exc_type, exc_value, traceback):
                return False

        return ViewerLock()

    def sync(self):
        return None

    def close(self):
        return None


def test_sim_loop_locks_viewer_while_applying_scene_resize(monkeypatch):
    runtime = build_marvin_runtime(
        scene="pickplace",
        control_hz=1000.0,
    )
    mailbox = SceneMailbox()
    configuration = default_scene_configuration()
    configuration["object"]["size_m"] = [0.12, 0.08, 0.10]
    mailbox.submit_configuration(
        {
            "config_revision": 2,
            "configuration": configuration,
            "object_pose_source": "preserve_table_relative",
        }
    )
    viewer = RecordingViewer()
    monkeypatch.setattr(
        mujoco.viewer,
        "launch_passive",
        lambda model, data: viewer,
    )

    run_twin_sim_mujoco(
        runtime.model,
        runtime.act_ids,
        HoldAdapter(),
        gui=True,
        duration=0.005,
        scene_editor=runtime.scene_editor,
        scene_mailbox=mailbox,
    )

    assert viewer.lock_entries == 1
# ========================================
# MODIFICATION END: serialize live scene edits with MuJoCo rendering
# ========================================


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
    assert physics["target_pose_wxyz"][:3] == pytest.approx(
        configuration["target"]["pose_wxyz"][:3],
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
# MODIFICATION START: accept lower revision only for a new scene service epoch
# ========================================
def test_scene_editor_accepts_lower_revision_after_service_restart():
    runtime = build_marvin_runtime(
        scene="pickplace",
        control_hz=1000.0,
    )
    model = runtime.model
    data = mujoco.MjData(model)
    runtime.scene_editor.applied_revision = 30

    model, data, applied = runtime.scene_editor.apply(
        {
            "config_revision": 1,
            "configuration": default_scene_configuration(),
            "object_pose_source": "configured",
            "scene_service_epoch_reset": True,
        },
        model,
        data,
    )

    assert applied is True
    assert runtime.scene_editor.applied_revision == 1
    assert runtime.model is model
# ========================================
# MODIFICATION END: accept lower revision only for a new scene service epoch
# ========================================
# ========================================
# MODIFICATION END: verify editable MuJoCo obstacle scene
# ========================================
