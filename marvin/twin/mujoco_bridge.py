"""MuJoCo backend for the digital twin (alternative to Isaac Sim).

Builds an MjModel from the public Marvin camera-bearing URDF resource in the
selected tianji_base checkout. The standalone snapshot is a portable copy.
The URDF needs several importer settings and adaptations:

  * relative or package:// mesh paths -> absolute paths
  * preserve visual-only camera meshes without adding contact geometry
  * <mimic> joints (ignored by MuJoCo) -> equality joint couplings
    follower = offset + multiplier * driver (all RAG followers are linear)
  * no actuators/damping in a SolidWorks export -> position servos + joint
    damping/armature added programmatically via MjSpec

Self-collision is disabled (contype=1/conaffinity=0 on robot collision geoms:
robot-robot pairs never collide, robot vs default-flagged objects still do),
matching the PhysX articulation behavior of the Isaac backend — at the zero
pose the convexified link hulls interpenetrate and would pin the joints.

Joint mapping is the same identity as isaac_bridge: SDK arm A/B joints 0..6
(degrees) <-> Joint1..7_L/R (radians).
"""

import logging
import os
# ========================================
# MODIFICATION START: stage collision-safe MuJoCo recompilation assets
# ========================================
import tempfile
# ========================================
# MODIFICATION END: stage collision-safe MuJoCo recompilation assets
# ========================================
import time
import xml.etree.ElementTree as ET
from collections.abc import Mapping
from contextlib import nullcontext
from copy import deepcopy
from dataclasses import dataclass
from typing import Any

import numpy as np

# ==================== SDK_CUROBO 修改开始：实时 URDF 默认定位同级 tianji_base ====================
from ..project_paths import MARVIN_MODEL_RESOURCE, resolve_tianji_base_root
# ========================================
# MODIFICATION START: use explicit standard joint torque PD
# ========================================
from .pd_control import joint_pd_torque
# ========================================
# MODIFICATION END: use explicit standard joint torque PD
# ========================================
# ==================== SDK_CUROBO 修改结束 ====================

log = logging.getLogger("marvin.twin")

# Use the same public model resource as Web in the selected base checkout.
# The portable snapshot supports standalone use without a base checkout.
_REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SNAPSHOT_URDF = os.path.join(_REPO_ROOT, "assets", "marvin_urdf", "marvin_with_grippers.urdf")
# ==================== SDK_CUROBO 修改开始：移除旧 /home/jason 运行时依赖 ====================
LIVE_URDF = str(
    resolve_tianji_base_root() / MARVIN_MODEL_RESOURCE
)
# ==================== SDK_CUROBO 修改结束 ====================
DEFAULT_URDF = LIVE_URDF if os.path.exists(LIVE_URDF) else SNAPSHOT_URDF
ARM_JOINTS = [[f"Joint{i}_L" for i in range(1, 8)], [f"Joint{i}_R" for i in range(1, 8)]]
GRIP_DRIVERS = ["gripL_finger_joint", "gripR_finger_joint"]
GRIPPER_CLOSED_RAD = 0.8   # Canonical RAG100P close angle, used by the demo.

# Match the model extension's Web display palette without importing its internals.
ARM_DISPLAY_COLORS = {
    "Link1": 0x4C72B0, "Link2": 0xDD8452, "Link3": 0x55A868,
    "Link4": 0xC44E52, "Link5": 0x8172B3, "Link6": 0x937860,
    "Link7": 0xDA8BC3,
}

# ========================================
# MODIFICATION START: explicit arm PD gains and URDF torque limits
# ========================================
ARM_KP = np.full(7, 12000.0)
ARM_KD = np.full(7, 600.0)
GRIP_KP, GRIP_KV, GRIP_FORCE = 200.0, 10.0, 200.0
DEFAULT_MUJOCO_CONTROL_HZ = 1000.0
OBJECT_CONTACT_PRIORITY = 1
OBJECT_CONTACT_SOLREF = (0.003, 1.0)
OBJECT_CONTACT_SOLIMP = (0.95, 0.99, 0.001, 0.5, 2.0)
# ========================================
# MODIFICATION END: explicit arm PD gains and URDF torque limits
# ========================================


def _configure_object_contact(object_geom):
    """Prefer the object's firm contact parameters for gripper contacts."""

    object_geom.priority = OBJECT_CONTACT_PRIORITY
    object_geom.solref = list(OBJECT_CONTACT_SOLREF)
    object_geom.solimp = list(OBJECT_CONTACT_SOLIMP)


def _resolve_mesh(pkg_path, urdf_dir):
    """Resolve package://<pkg>/<rest> against the tianji_base layout: the
    Marvin package dir sits at the repo root, rag100_050 next to the URDF."""
    rel = pkg_path[len("package://"):]
    for base in (os.path.dirname(urdf_dir), urdf_dir):
        cand = os.path.join(base, rel)
        if os.path.exists(cand):
            return cand
    raise FileNotFoundError(f"mesh not found for {pkg_path!r} "
                            f"(searched under {os.path.dirname(urdf_dir)} and {urdf_dir})")


# ========================================
# MODIFICATION START: obtain per-axis torque limits from the source URDF
# ========================================
def _arm_effort_limits(urdf_root):
    arm_names = set(ARM_JOINTS[0]) | set(ARM_JOINTS[1])
    effort_by_name = {}
    for joint in urdf_root.iter("joint"):
        name = joint.get("name")
        if name not in arm_names:
            continue
        limit = joint.find("limit")
        if limit is None or limit.get("effort") is None:
            raise ValueError(f"arm joint {name!r} has no URDF effort limit")
        effort = float(limit.get("effort"))
        if not np.isfinite(effort) or effort <= 0.0:
            raise ValueError(f"arm joint {name!r} has invalid effort limit {effort!r}")
        effort_by_name[name] = effort

    missing = arm_names - effort_by_name.keys()
    if missing:
        raise ValueError(f"URDF is missing arm joints: {sorted(missing)}")
    return effort_by_name
# ========================================
# MODIFICATION END: obtain per-axis torque limits from the source URDF
# ========================================


# ========================================
# MODIFICATION START: make the low-level MuJoCo control rate explicit
# ========================================
@dataclass
class BuiltMujocoRuntime:
    """Compiled robot model plus retained editable scene specification."""

    spec: Any
    model: Any
    act_ids: dict[str, int]
    robot_geom_count: int
    scene_editor: Any | None
    mesh_directory: tempfile.TemporaryDirectory


class MujocoSceneEditor:
    """Apply complete canonical scene revisions in the MuJoCo thread."""

    def __init__(self, *, spec, scene_spec):
        self.spec = spec
        self.scene_spec = scene_spec
        self.applied_revision = 1
        self.configuration = deepcopy(scene_spec.configuration)
        self._runtime = None

    def bind_runtime(self, runtime):
        self._runtime = runtime

    @staticmethod
    def _pose_matrix(pose_wxyz):
        x, y, z, qw, qx, qy, qz = (
            float(value) for value in pose_wxyz
        )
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

    @staticmethod
    def _matrix_pose_wxyz(matrix):
        rotation = np.asarray(matrix, dtype=np.float64)[:3, :3]
        trace = float(np.trace(rotation))
        if trace > 0.0:
            scale = 2.0 * np.sqrt(trace + 1.0)
            quaternion = np.array(
                [
                    0.25 * scale,
                    (rotation[2, 1] - rotation[1, 2]) / scale,
                    (rotation[0, 2] - rotation[2, 0]) / scale,
                    (rotation[1, 0] - rotation[0, 1]) / scale,
                ]
            )
        else:
            diagonal_index = int(np.argmax(np.diag(rotation)))
            if diagonal_index == 0:
                scale = 2.0 * np.sqrt(
                    1.0
                    + rotation[0, 0]
                    - rotation[1, 1]
                    - rotation[2, 2]
                )
                quaternion = np.array(
                    [
                        (rotation[2, 1] - rotation[1, 2]) / scale,
                        0.25 * scale,
                        (rotation[0, 1] + rotation[1, 0]) / scale,
                        (rotation[0, 2] + rotation[2, 0]) / scale,
                    ]
                )
            elif diagonal_index == 1:
                scale = 2.0 * np.sqrt(
                    1.0
                    + rotation[1, 1]
                    - rotation[0, 0]
                    - rotation[2, 2]
                )
                quaternion = np.array(
                    [
                        (rotation[0, 2] - rotation[2, 0]) / scale,
                        (rotation[0, 1] + rotation[1, 0]) / scale,
                        0.25 * scale,
                        (rotation[1, 2] + rotation[2, 1]) / scale,
                    ]
                )
            else:
                scale = 2.0 * np.sqrt(
                    1.0
                    + rotation[2, 2]
                    - rotation[0, 0]
                    - rotation[1, 1]
                )
                quaternion = np.array(
                    [
                        (rotation[1, 0] - rotation[0, 1]) / scale,
                        (rotation[0, 2] + rotation[2, 0]) / scale,
                        (rotation[1, 2] + rotation[2, 1]) / scale,
                        0.25 * scale,
                    ]
                )
        quaternion /= np.linalg.norm(quaternion)
        return [
            *np.asarray(matrix, dtype=np.float64)[:3, 3].tolist(),
            *quaternion.tolist(),
        ]

    @staticmethod
    def _free_joint_addresses(model, joint_name):
        joint = model.joint(joint_name)
        return int(joint.qposadr[0]), int(joint.dofadr[0])

    def _actual_scene_pose(self, model, data, joint_name):
        position_start, _ = self._free_joint_addresses(model, joint_name)
        pose = np.asarray(
            data.qpos[position_start : position_start + 7],
            dtype=np.float64,
        ).copy()
        quaternion_norm = np.linalg.norm(pose[3:])
        if quaternion_norm <= 1e-12:
            raise ValueError(f"MuJoCo {joint_name} quaternion is degenerate")
        pose[3:] /= quaternion_norm
        return pose.tolist()

    def _actual_object_pose(self, model, data):
        return self._actual_scene_pose(model, data, "scene_object_free")

    def _actual_target_pose(self, model, data):
        return self._actual_scene_pose(model, data, "scene_target_free")

    def _write_spec(
        self,
        configuration,
        object_pose_wxyz,
        target_pose_wxyz,
    ):
        """Write one validated scene revision into the canonical MJCF spec."""

        # ========================================
        # MODIFICATION START: update only retained scene elements
        # ========================================
        table = configuration["table"]
        self.scene_spec.tabletop_geom.pos = list(table["pose_wxyz"][:3])
        self.scene_spec.tabletop_geom.quat = list(table["pose_wxyz"][3:])
        self.scene_spec.tabletop_geom.size = [
            value / 2.0 for value in table["size_m"]
        ]

        obstacle = configuration["object"]
        self.scene_spec.object_body.pos = list(object_pose_wxyz[:3])
        self.scene_spec.object_body.quat = list(object_pose_wxyz[3:])
        self.scene_spec.object_geom.size = [
            value / 2.0 for value in obstacle["size_m"]
        ]
        self.scene_spec.object_geom.mass = obstacle["mass_kg"]
        self.scene_spec.object_geom.friction = list(
            obstacle["friction"]
        )
        _configure_object_contact(self.scene_spec.object_geom)
        # ========================================
        # MODIFICATION START: preserve edited object friction on contact pair
        # ========================================
        combined_friction = [
            max(
                float(self.scene_spec.tabletop_geom.friction[index]),
                float(self.scene_spec.object_geom.friction[index]),
            )
            for index in range(3)
        ]
        self.scene_spec.table_object_pair.friction = [
            combined_friction[0],
            combined_friction[0],
            combined_friction[1],
            combined_friction[2],
            combined_friction[2],
        ]

        target = configuration["target"]
        self.scene_spec.target_body.pos = list(target_pose_wxyz[:3])
        self.scene_spec.target_body.quat = list(target_pose_wxyz[3:])
        self.scene_spec.target_geom.size = [
            value / 2.0 for value in target["size_m"]
        ]
        self.scene_spec.target_geom.mass = target["mass_kg"]
        self.scene_spec.target_geom.friction = list(target["friction"])
        _configure_object_contact(self.scene_spec.target_geom)
        target_friction = [
            max(
                float(self.scene_spec.tabletop_geom.friction[index]),
                float(self.scene_spec.target_geom.friction[index]),
            )
            for index in range(3)
        ]
        self.scene_spec.table_target_pair.friction = [
            target_friction[0],
            target_friction[0],
            target_friction[1],
            target_friction[2],
            target_friction[2],
        ]
        # ========================================
        # MODIFICATION END: preserve edited object friction on contact pair
        # ========================================
        # ========================================
        # MODIFICATION END: update only retained scene elements
        # ========================================

    def apply(self, snapshot, model, data, viewer=None):
        """Apply one newer revision and release the object under gravity."""

        import mujoco
        from .. import scenes

        if not isinstance(snapshot, Mapping):
            raise ValueError("scene snapshot must be a mapping")
        revision = snapshot.get("config_revision")
        if (
            isinstance(revision, bool)
            or not isinstance(revision, int)
            or revision < 1
        ):
            raise ValueError("scene revision must be a positive integer")
        # ========================================
        # MODIFICATION START: accept revisions from a confirmed new service epoch
        # ========================================
        scene_service_epoch_reset = (
            snapshot.get("scene_service_epoch_reset") is True
        )
        if (
            revision <= self.applied_revision
            and not scene_service_epoch_reset
        ):
            return model, data, False
        # ========================================
        # MODIFICATION END: accept revisions from a confirmed new service epoch
        # ========================================
        configuration = scenes.validate_scene_configuration(
            snapshot.get("configuration")
        )
        source = snapshot.get("object_pose_source")
        if source not in {"configured", "preserve_table_relative"}:
            raise ValueError("scene object pose source is invalid")

        current_object_pose = self._actual_object_pose(model, data)
        current_target_pose = self._actual_target_pose(model, data)
        if source == "preserve_table_relative":
            old_world_from_table = self._pose_matrix(
                self.configuration["table"]["pose_wxyz"]
            )
            new_world_from_table = self._pose_matrix(
                configuration["table"]["pose_wxyz"]
            )
            height_delta = 0.5 * (
                configuration["table"]["size_m"][2]
                - self.configuration["table"]["size_m"][2]
            )

            def preserve_table_relative(current_pose):
                table_from_body = (
                    np.linalg.inv(old_world_from_table)
                    @ self._pose_matrix(current_pose)
                )
                table_from_body[2, 3] += height_delta
                return self._matrix_pose_wxyz(
                    new_world_from_table @ table_from_body
                )

            requested_object_pose = preserve_table_relative(current_object_pose)
            requested_target_pose = preserve_table_relative(current_target_pose)
        else:
            requested_object_pose = list(
                configuration["object"]["pose_wxyz"]
            )
            requested_target_pose = list(
                configuration["target"]["pose_wxyz"]
            )

        self._write_spec(
            configuration,
            requested_object_pose,
            requested_target_pose,
        )
        # ========================================
        # MODIFICATION START: safely recompile canonical MJCF scene geometry
        # ========================================
        viewer_lock = nullcontext() if viewer is None else viewer.lock()
        with viewer_lock:
            new_model, new_data = self.spec.recompile(model, data)
            for joint_name, requested_pose in (
                ("scene_object_free", requested_object_pose),
                ("scene_target_free", requested_target_pose),
            ):
                position_start, velocity_start = self._free_joint_addresses(
                    new_model,
                    joint_name,
                )
                new_data.qpos[
                    position_start : position_start + 7
                ] = requested_pose
                new_data.qvel[
                    velocity_start : velocity_start + 6
                ] = 0.0
            mujoco.mj_forward(new_model, new_data)
        # ========================================
        # MODIFICATION END: safely recompile canonical MJCF scene geometry
        # ========================================

        self.configuration = deepcopy(configuration)
        self.applied_revision = revision
        if self._runtime is not None:
            self._runtime.model = new_model
        return new_model, new_data, True

    def actual_physics_state(self, model, data):
        """Return the latest-only payload published by the sync thread."""

        return {
            "applied_revision": self.applied_revision,
            "object_pose_wxyz": self._actual_object_pose(model, data),
            "target_pose_wxyz": self._actual_target_pose(model, data),
        }


def build_marvin_runtime(
    urdf_path=DEFAULT_URDF,
    self_collision=False,
    scene="none",
    control_hz=DEFAULT_MUJOCO_CONTROL_HZ,
):
    """URDF -> compiled MjModel with actuators + mimic couplings.

    scene: "none" (robot only) or a name from marvin.scenes (e.g. "pickplace"
    adds a table + cubes; the pedestal's convex hull is taken out of contact
    so objects resting inside its bounding volume aren't ejected).

    Returns a runtime retaining MjSpec and scene handles for safe recompiles.
    """
    import mujoco

    try:
        control_hz = float(control_hz)
    except (TypeError, ValueError) as exc:
        raise ValueError("control_hz must be a positive finite number") from exc
    if not np.isfinite(control_hz) or control_hz <= 0.0:
        raise ValueError("control_hz must be a positive finite number")

    urdf_path = os.path.abspath(urdf_path)
    urdf_dir = os.path.dirname(urdf_path)
    tree = ET.parse(urdf_path)
    root = tree.getroot()

    # ========================================
    # MODIFICATION START: preserve URDF torque limits before MuJoCo compilation
    # ========================================
    arm_effort = _arm_effort_limits(root)
    # ========================================
    # MODIFICATION END: preserve URDF torque limits before MuJoCo compilation
    # ========================================

    for mesh in root.iter("mesh"):
        fn = mesh.get("filename")
        if fn and fn.startswith("package://"):
            mesh.set("filename", _resolve_mesh(fn, urdf_dir).replace("\\", "/"))
        elif fn:
            mesh.set("filename", os.path.abspath(os.path.join(urdf_dir, fn)).replace("\\", "/"))

    mesh_directory = tempfile.TemporaryDirectory(prefix="marvin_meshes_")
    staged_meshes = {}
    for mesh in root.iter("mesh"):
        filename = mesh.get("filename", "")
        if not filename.lower().endswith(".obj"):
            continue
        if filename not in staged_meshes:
            # MuJoCo imports only the first OBJ shape. Merge grouping declarations
            # so housings and fasteners survive; vertices/faces are intact.
            # Recompile in 3.10 does not use spec.assets, so keep staged files
            # alive with the runtime instead of only supplying in-memory assets.
            with open(filename, "rb") as mesh_file:
                lines = mesh_file.read().splitlines(keepends=True)
            contents = []
            for line in lines:
                fields = line.split(maxsplit=1)
                if fields and fields[0] in (b"o", b"g", b"usemtl", b"mtllib"):
                    continue
                contents.append(line)
            directory = os.path.join(mesh_directory.name, str(len(staged_meshes)))
            os.makedirs(directory)
            staged_path = os.path.join(directory, os.path.basename(filename))
            with open(staged_path, "wb") as mesh_file:
                mesh_file.write(b"".join(contents))
            staged_meshes[filename] = staged_path.replace("\\", "/")
        mesh.set("filename", staged_meshes[filename])

    collision_meshes = {}
    for mesh in root.findall("./link/collision/geometry/mesh"):
        filename = mesh.get("filename")
        if filename not in collision_meshes:
            # URDF import names assets by filename stem, even across OBJ/STL.
            # Keep contacts on the authored collision mesh, not the visual OBJ.
            stem, extension = os.path.splitext(os.path.basename(filename))
            directory = os.path.join(mesh_directory.name, "collision", str(len(collision_meshes)))
            os.makedirs(directory)
            staged_path = os.path.join(directory, stem + "__collision" + extension)
            with open(filename, "rb") as source, open(staged_path, "wb") as target:
                target.write(source.read())
            collision_meshes[filename] = staged_path.replace("\\", "/")
        mesh.set("filename", collision_meshes[filename])

    for link in root.findall("link"):
        base = link.get("name", "").removesuffix("_L").removesuffix("_R")
        for visual in link.findall("visual"):
            color = ARM_DISPLAY_COLORS.get(base)
            mesh = visual.find("geometry/mesh")
            if mesh is not None and "WristCam" in mesh.get("filename", ""):
                color = 0xB3E5FC if "Window" in mesh.get("filename") else 0x29B6F6
            if color is None:
                continue
            material = visual.find("material")
            if material is None:
                material = ET.SubElement(visual, "material")
            rgba = material.find("color")
            if rgba is None:
                rgba = ET.SubElement(material, "color")
            channels = [(color >> shift & 255) / 255 for shift in (16, 8, 0)]
            rgba.set("rgba", " ".join(str(value) for value in [*channels, 1.0]))

    # URDF defaults discard visual-only geometry. Keep the authored camera
    # meshes and their materials, while retaining collision-only contact geoms.
    mujoco_settings = root.find("mujoco")
    if mujoco_settings is None:
        mujoco_settings = ET.SubElement(root, "mujoco")
    compiler = mujoco_settings.find("compiler")
    if compiler is None:
        compiler = ET.SubElement(mujoco_settings, "compiler")
    compiler.set("discardvisual", "false")
    compiler.set("strippath", "false")

    mimics = []   # (follower, driver, multiplier, offset)
    for joint in root.iter("joint"):
        m = joint.find("mimic")
        if m is not None:
            mimics.append((joint.get("name"), m.get("joint"),
                           float(m.get("multiplier", 1.0)), float(m.get("offset", 0.0))))

    # ========================================
    # MODIFICATION START: normalize URDF frames once before editable recompiles
    # ========================================
    urdf_xml = ET.tostring(root, encoding="unicode")
    source_model = mujoco.MjModel.from_xml_string(urdf_xml)
    with tempfile.TemporaryDirectory(
        prefix="marvin_mjcf_"
    ) as temporary_directory:
        canonical_path = os.path.join(
            temporary_directory,
            "canonical.xml",
        )
        mujoco.mj_saveLastXML(canonical_path, source_model)
        spec = mujoco.MjSpec.from_file(canonical_path)
    # ========================================
    # MODIFICATION END: normalize URDF frames once before editable recompiles
    # ========================================

    arm_names = set(ARM_JOINTS[0]) | set(ARM_JOINTS[1])
    follower_names = {follower for follower, *_ in mimics}
    for joint in spec.joints:
        if joint.name in arm_names:
            damping, armature = 20.0, 0.5
        elif joint.name in GRIP_DRIVERS or joint.name in follower_names:
            damping, armature = 0.2, 0.01
        else:
            continue
        joint.damping = np.array([[damping], [0.0], [0.0]])
        joint.armature = armature

    for name in ARM_JOINTS[0] + ARM_JOINTS[1]:
        actuator = spec.add_actuator()
        actuator.name = "act_" + name
        actuator.target = name
        actuator.trntype = mujoco.mjtTrn.mjTRN_JOINT
        actuator.gaintype = mujoco.mjtGain.mjGAIN_FIXED
        actuator.gainprm[0] = 1.0
        actuator.biastype = mujoco.mjtBias.mjBIAS_NONE
        actuator.forcerange = [-arm_effort[name], arm_effort[name]]

    for name in GRIP_DRIVERS:
        actuator = spec.add_actuator()
        actuator.name = "act_" + name
        actuator.target = name
        actuator.trntype = mujoco.mjtTrn.mjTRN_JOINT
        actuator.gaintype = mujoco.mjtGain.mjGAIN_FIXED
        actuator.gainprm[0] = GRIP_KP
        actuator.biastype = mujoco.mjtBias.mjBIAS_AFFINE
        actuator.biasprm[0] = 0.0
        actuator.biasprm[1] = -GRIP_KP
        actuator.biasprm[2] = -GRIP_KV
        actuator.forcerange = [-GRIP_FORCE, GRIP_FORCE]

    for follower, driver, multiplier, offset in mimics:
        equality = spec.add_equality()
        equality.type = mujoco.mjtEq.mjEQ_JOINT
        equality.name1 = follower
        equality.name2 = driver
        equality.data[0] = offset
        equality.data[1] = multiplier

    for geom in spec.geoms:
        if geom.contype or geom.conaffinity:
            # Default viewers hide group 3, leaving the authored visual meshes
            # visible instead of drawing convex collision hulls over them.
            geom.group = 3
            if not self_collision:
                geom.contype, geom.conaffinity = 1, 0

    robot_geom_count = sum(1 for _ in spec.geoms)
    scene_spec = None
    if scene != "none":
        from .. import scenes

        for geom in spec.worldbody.geoms:
            geom.contype, geom.conaffinity = 0, 0
        if scene == "pickplace":
            scene_spec = scenes.add_pickplace_mujoco(spec)
            _configure_object_contact(scene_spec.object_geom)
            _configure_object_contact(scene_spec.target_geom)
        else:
            raise ValueError(
                f"unknown scene {scene!r} (choose from {scenes.SCENES})"
            )

    spec.option.timestep = 1.0 / control_hz
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio = 10.0
    spec.option.noslip_iterations = 3
    spec.visual.global_.offwidth = 1280
    spec.visual.global_.offheight = 960
    model = spec.compile()
    act_ids = {model.actuator(i).name[len("act_"):]: i for i in range(model.nu)}
    src = "snapshot" if urdf_path == SNAPSHOT_URDF else "live"
    log.info("MuJoCo model from %s (%s): nq=%d nu=%d neq=%d (%d mimic couplings)",
             urdf_path, src, model.nq, model.nu, model.neq, len(mimics))
    scene_editor = (
        None
        if scene_spec is None
        else MujocoSceneEditor(
            spec=spec,
            scene_spec=scene_spec,
        )
    )
    runtime = BuiltMujocoRuntime(
        spec=spec,
        model=model,
        act_ids=act_ids,
        robot_geom_count=robot_geom_count,
        scene_editor=scene_editor,
        mesh_directory=mesh_directory,
    )
    if scene_editor is not None:
        scene_editor.bind_runtime(runtime)
    return runtime


def build_marvin_model(
    urdf_path=DEFAULT_URDF,
    self_collision=False,
    scene="none",
    control_hz=DEFAULT_MUJOCO_CONTROL_HZ,
):
    """Compatibility wrapper preserving the historic tuple return."""

    runtime = build_marvin_runtime(
        urdf_path=urdf_path,
        self_collision=self_collision,
        scene=scene,
        control_hz=control_hz,
    )
    return runtime.model, runtime.act_ids
# ========================================
# MODIFICATION END: make the low-level MuJoCo control rate explicit
# ========================================


# ========================================
# MODIFICATION START: synchronize editable scene in MuJoCo loop
# ========================================
def run_twin_sim_mujoco(
    model,
    act_ids,
    adapter,
    gui=False,
    duration=0.0,
    stop_event=None,
    scene_editor=None,
    scene_mailbox=None,
):
    # ========================================
    # MODIFICATION START: document explicit torque-PD runtime semantics
    # ========================================
    """Run the mailbox-driven MuJoCo torque-PD loop with real-time pacing.

    The mailbox holds the current 50 Hz position/velocity reference while this
    loop recomputes arm torque at the compiled MuJoCo rate. Before the first
    mailbox target, each arm holds its actual startup pose. Grippers remain
    MuJoCo position servos. Published feedback comes directly from qpos/qvel.
    """
    # ========================================
    # MODIFICATION END: document explicit torque-PD runtime semantics
    # ========================================
    import mujoco

    if (scene_editor is None) != (scene_mailbox is None):
        raise ValueError(
            "scene_editor and scene_mailbox must be provided together"
        )
    data = mujoco.MjData(model)

    def bind_model_indices(active_model):
        qadr = {
            active_model.joint(i).name: int(
                active_model.joint(i).qposadr[0]
            )
            for i in range(active_model.njnt)
        }
        vadr = {
            active_model.joint(i).name: int(
                active_model.joint(i).dofadr[0]
            )
            for i in range(active_model.njnt)
        }
        return (
            [
                [qadr[name] for name in ARM_JOINTS[index]]
                for index in (0, 1)
            ],
            [
                [vadr[name] for name in ARM_JOINTS[index]]
                for index in (0, 1)
            ],
            [
                [act_ids[name] for name in ARM_JOINTS[index]]
                for index in (0, 1)
            ],
            [act_ids[name] for name in GRIP_DRIVERS],
        )

    arm_q, arm_v, arm_act, grip_act = bind_model_indices(model)
    last_grip = [None, None]

    def read_state():
        pos_deg = np.degrees([[data.qpos[j] for j in arm_q[i]] for i in (0, 1)])
        vel_deg = np.degrees([[data.qvel[j] for j in arm_v[i]] for i in (0, 1)])
        return pos_deg, vel_deg

    # ========================================
    # MODIFICATION START: latch a stiff hold target before the first command
    # ========================================
    mujoco.mj_forward(model, data)
    startup_positions_deg, startup_velocities_deg_s = read_state()
    desired_positions_deg = [
        startup_positions_deg[arm_index].copy()
        for arm_index in (0, 1)
    ]
    desired_velocities_deg_s = [
        np.zeros(7, dtype=np.float64)
        for _ in (0, 1)
    ]
    adapter.publish_state(startup_positions_deg, startup_velocities_deg_s)
    if scene_editor is not None:
        scene_mailbox.publish_physics(
            scene_editor.actual_physics_state(model, data)
        )
    # ========================================
    # MODIFICATION END: latch a stiff hold target before the first command
    # ========================================

    viewer = None
    if gui:
        import mujoco.viewer
        viewer = mujoco.viewer.launch_passive(model, data)

    dt = model.opt.timestep
    render_every = max(1, int(round(1.0 / 60.0 / dt)))
    log.info("MuJoCo sim loop running at %.0f Hz (real-time paced)%s",
             1.0 / dt, " with viewer" if gui else "")
    t0 = time.monotonic()
    next_t = t0
    steps = 0
    behind_warned = False
    try:
        while stop_event is None or not stop_event.is_set():
            if duration and time.monotonic() - t0 > duration:
                break
            if viewer is not None and not viewer.is_running():
                break
            # ========================================
            # MODIFICATION START: apply latest scene revision in sim thread
            # ========================================
            if scene_editor is not None:
                scene_snapshot = (
                    scene_mailbox.consume_configuration()
                )
                if scene_snapshot is not None:
                    try:
                        new_model, new_data, applied = (
                            scene_editor.apply(
                                scene_snapshot,
                                model,
                                data,
                                # ========================================
                                # MODIFICATION START: lock live viewer during scene edits
                                # ========================================
                                viewer=viewer,
                                # ========================================
                                # MODIFICATION END: lock live viewer during scene edits
                                # ========================================
                            )
                        )
                        if applied:
                            # ========================================
                            # MODIFICATION START: rebind controller and viewer after collision recompile
                            # ========================================
                            model, data = new_model, new_data
                            (
                                arm_q,
                                arm_v,
                                arm_act,
                                grip_act,
                            ) = bind_model_indices(model)
                            dt = model.opt.timestep
                            render_every = max(
                                1,
                                int(round(1.0 / 60.0 / dt)),
                            )
                            if viewer is not None:
                                viewer.close()
                                viewer = (
                                    mujoco.viewer.launch_passive(
                                        model,
                                        data,
                                    )
                                )
                            # ========================================
                            # MODIFICATION END: rebind controller and viewer after collision recompile
                            # ========================================
                        scene_mailbox.report_apply_error(None)
                    except Exception as error:
                        scene_mailbox.report_apply_error(error)
                        log.exception(
                            "MuJoCo scene revision could not be applied"
                        )
            # ========================================
            # MODIFICATION END: apply latest scene revision in sim thread
            # ========================================
            # ========================================
            # MODIFICATION START: apply PD to startup hold or live q/qd references
            # ========================================
            targets, target_velocities, grips = adapter.consume()
            for i in (0, 1):
                if targets[i] is not None:
                    desired_positions_deg[i] = targets[i].copy()
                    if target_velocities[i] is None:
                        desired_velocities_deg_s[i] = np.zeros(
                            7,
                            dtype=np.float64,
                        )
                    else:
                        desired_velocities_deg_s[i] = (
                            target_velocities[i].copy()
                        )
                torque_limits = model.actuator_forcerange[arm_act[i], 1]
                data.ctrl[arm_act[i]] = joint_pd_torque(
                    q_des_rad=np.radians(desired_positions_deg[i]),
                    qd_des_rad_s=np.radians(desired_velocities_deg_s[i]),
                    q_rad=data.qpos[arm_q[i]],
                    qd_rad_s=data.qvel[arm_v[i]],
                    kp=ARM_KP,
                    kd=ARM_KD,
                    torque_limit=torque_limits,
                )
                if grips[i] != last_grip[i]:
                    lower, upper = model.joint(GRIP_DRIVERS[i]).range
                    data.ctrl[grip_act[i]] = lower + (upper - lower) * (1.0 - grips[i])
                    last_grip[i] = grips[i]
            # ========================================
            # MODIFICATION END: apply PD to startup hold or live q/qd references
            # ========================================
            mujoco.mj_step(model, data)
            adapter.publish_state(*read_state())
            if scene_editor is not None:
                scene_mailbox.publish_physics(
                    scene_editor.actual_physics_state(model, data)
                )
            if viewer is not None and steps % render_every == 0:
                viewer.sync()
            steps += 1
            next_t += dt
            delay = next_t - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            elif delay < -0.5 and not behind_warned:
                log.warning("sim is %.2f s behind real time — twin timing degraded", -delay)
                behind_warned = True
                next_t = time.monotonic()
    finally:
        if viewer is not None:
            viewer.close()
    log.info("MuJoCo sim loop finished (%d steps, %.1f s)", steps, time.monotonic() - t0)
# ========================================
# MODIFICATION END: synchronize editable scene in MuJoCo loop
# ========================================
