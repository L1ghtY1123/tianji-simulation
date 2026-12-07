"""MuJoCo backend for the digital twin (alternative to Isaac Sim).

Builds an MjModel from the camera-bearing Marvin URDF shipped with Simulation.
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
import json
from contextlib import nullcontext
import os
# ========================================
# MODIFICATION START: stage collision-safe MuJoCo recompilation assets
# ========================================
import tempfile
from pathlib import Path
# ========================================
# MODIFICATION END: stage collision-safe MuJoCo recompilation assets
# ========================================
import time
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from typing import Any

import numpy as np

# ========================================
# MODIFICATION START: use explicit standard joint torque PD
# ========================================
from .pd_control import joint_pd_torque
# ========================================
# MODIFICATION END: use explicit standard joint torque PD
# ========================================

from ..project_paths import resolve_robot_urdf


log = logging.getLogger("marvin.twin")

_REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SNAPSHOT_URDF = os.path.join(_REPO_ROOT, "assets", "marvin_urdf", "marvin_with_grippers.urdf")
DEFAULT_URDF = str(resolve_robot_urdf())
ARM_JOINTS = [[f"Joint{i}_L" for i in range(1, 8)], [f"Joint{i}_R" for i in range(1, 8)]]
GRIP_DRIVERS = ["gripL_finger_joint", "gripR_finger_joint"]
GRIPPER_CLOSED_RAD = 0.8   # Canonical RAG100P close angle, used by the demo.

# Camera images use neutral robot surfaces; Base keeps its authored display palette.
ROBOT_DISPLAY_GRAY = 0xD8D8D8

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
    """Resolve package mesh names relative to the selected URDF and its parent."""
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


from .scene_editor import MujocoSceneEditor


def build_marvin_runtime(
    urdf_path=DEFAULT_URDF,
    self_collision=False,
    scene="none",
    control_hz=DEFAULT_MUJOCO_CONTROL_HZ,
    camera_calibration=None,
):
    """URDF -> compiled MjModel with actuators + mimic couplings.

    scene must be "none": manual physical objects arrive through Luna's
    neutral configuration API after the robot-only model has started.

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
        name = link.get("name", "")
        for visual in link.findall("visual"):
            mesh = visual.find("geometry/mesh")
            camera = mesh is not None and 'Cam' in mesh.get('filename', '')
            color = 0x000000 if name.startswith(('grip', 'TCP')) or camera else ROBOT_DISPLAY_GRAY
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
    compiler.set("fusestatic", "false")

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
    imported = mujoco.MjSpec.from_string(urdf_xml)
    contact_meshes = {geom.meshname for geom in imported.geoms if geom.contype or geom.conaffinity}
    for mesh in imported.meshes:
        if mesh.name not in contact_meshes:
            # Camera windows are open display surfaces, not solid inertia volumes.
            mesh.inertia = mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL
    imported.compile()
    with tempfile.TemporaryDirectory(
        prefix="marvin_mjcf_"
    ) as temporary_directory:
        canonical_path = os.path.join(
            temporary_directory,
            "canonical.xml",
        )
        Path(canonical_path).write_text(imported.to_xml(), encoding='utf-8')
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
    if scene != "none":
        raise ValueError('MuJoCo physical scenes are configured exclusively by Luna; use --scene none')
    for geom in spec.worldbody.geoms:
        geom.contype, geom.conaffinity = 0, 0
    spec.worldbody.add_geom(name='scene_floor', type=mujoco.mjtGeom.mjGEOM_PLANE,
                            size=[0,0,1], rgba=[.25,.25,.28,1.])

    spec.option.timestep = 1.0 / control_hz
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio = 10.0
    spec.option.noslip_iterations = 3
    spec.visual.global_.offwidth = 1280
    spec.visual.global_.offheight = 960
    from .mujoco_cameras import configure_lighting
    configure_lighting(spec)
    if camera_calibration is not None:
        from .mujoco_cameras import install_cameras
        install_cameras(spec, camera_calibration)
    model = spec.compile()
    act_ids = {model.actuator(i).name[len("act_"):]: i for i in range(model.nu)}
    src = "snapshot" if urdf_path == SNAPSHOT_URDF else "live"
    log.info("MuJoCo model from %s (%s): nq=%d nu=%d neq=%d (%d mimic couplings)",
             urdf_path, src, model.nq, model.nu, model.neq, len(mimics))
    scene_editor = MujocoSceneEditor(spec=spec)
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
def apply_gripper_command(model, data, arm_index, actuator, open_fraction, torque_pct):
    joint = model.joint(GRIP_DRIVERS[arm_index])
    model.actuator_forcerange[actuator] = model.jnt_actfrcrange[joint.id] * (torque_pct / 100.)
    lower, upper = joint.range
    data.ctrl[actuator] = lower + (upper - lower) * (1.0 - open_fraction)


def launch_overview(model, data):
    """Show the complete robot and workcell; Tab can reveal the viewer panels."""
    import mujoco.viewer
    from .mujoco_cameras import configure_overview

    viewer = mujoco.viewer.launch_passive(model, data, show_left_ui=False, show_right_ui=False)
    with viewer.lock():
        configure_overview(viewer.cam)
    return viewer


def run_twin_sim_mujoco(
    model,
    act_ids,
    adapter,
    gui=False,
    duration=0.0,
    stop_event=None,
    scene_editor=None,
    scene_mailbox=None,
    camera_source=None,
    scene_edit_guard=nullcontext,
    reset_scene_commands=None,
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
    # Initialize state, not qpos0: changing the model's joint references would
    # change its kinematics. Do this before any feedback or camera publication.
    observe = json.loads((Path(_REPO_ROOT) / 'resources/observe_pose.json').read_bytes())
    for arm, names in zip(('A', 'B'), ARM_JOINTS):
        values = np.deg2rad(np.asarray(observe[arm], dtype=float))
        if values.shape != (7,) or not np.isfinite(values).all():
            raise ValueError('observe must provide seven finite joint angles per arm')
        for name, value in zip(names, values):
            joint = model.joint(name)
            if joint.limited[0] and not joint.range[0] <= value <= joint.range[1]:
                raise ValueError('observe exceeds the joint limit: ' + name)
            data.qpos[joint.qposadr[0]] = value
    startup_qpos = {model.joint(i).name: data.joint(model.joint(i).name).qpos.copy()
                    for i in range(model.njnt) if not model.joint(i).name.startswith('scene_')}
    camera_generation = 0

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

    def publish_grippers():
        measured = []
        for name in GRIP_DRIVERS:
            joint = model.joint(name)
            lower, upper = joint.range
            position = float(data.qpos[int(joint.qposadr[0])])
            measured.append(float(np.clip(1. - (position - lower) / (upper - lower), 0., 1.)))
        adapter.publish_gripper_state(measured)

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
    publish_grippers()
    if scene_editor is not None:
        scene_mailbox.publish_physics(
            scene_editor.actual_physics_state(model, data)
        )
    # ========================================
    # MODIFICATION END: latch a stiff hold target before the first command
    # ========================================

    viewer = None
    if gui:
        viewer = launch_overview(model, data)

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
                        # Recheck when applying: a command can arrive after HTTP admission.
                        resetting = scene_snapshot.get('reset_robot') is True
                        with scene_edit_guard(resetting):
                            if resetting and reset_scene_commands is None:
                                raise ValueError('Simulation controller reset unavailable')
                            new_model, new_data, applied = (
                                scene_editor.apply(
                                    scene_snapshot,
                                    model,
                                    data,
                                    viewer=viewer, startup_qpos=startup_qpos,
                                )
                            )
                            if applied:
                                camera_generation += 1
                                model, data = new_model, new_data
                                (
                                    arm_q,
                                    arm_v,
                                    arm_act,
                                    grip_act,
                                ) = bind_model_indices(model)
                                if resetting:
                                    reset_scene_commands(startup_positions_deg)
                                    desired_positions_deg = [row.copy() for row in startup_positions_deg]
                                    desired_velocities_deg_s = [np.zeros(7) for _ in range(2)]
                                    last_grip = [None, None]
                                    adapter.publish_state(*read_state())
                                    publish_grippers()
                                dt = model.opt.timestep
                                render_every = max(
                                    1,
                                    int(round(1.0 / 60.0 / dt)),
                                )
                                if viewer is not None:
                                    viewer.close()
                                    viewer = launch_overview(model, data)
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
            targets, target_velocities, grips, grip_torque, drive_gains = adapter.consume_drive_command()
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
                kp, kd = drive_gains[i] or (ARM_KP, ARM_KD)
                data.ctrl[arm_act[i]] = joint_pd_torque(
                    q_des_rad=np.radians(desired_positions_deg[i]),
                    qd_des_rad_s=np.radians(desired_velocities_deg_s[i]),
                    q_rad=data.qpos[arm_q[i]],
                    qd_rad_s=data.qvel[arm_v[i]],
                    kp=kp,
                    kd=kd,
                    torque_limit=torque_limits,
                )
                command = (grips[i], grip_torque[i])
                if command != last_grip[i]:
                    apply_gripper_command(model, data, i, grip_act[i], *command)
                    last_grip[i] = command
            # ========================================
            # MODIFICATION END: apply PD to startup hold or live q/qd references
            # ========================================
            mujoco.mj_step(model, data)
            adapter.publish_state(*read_state())
            publish_grippers()
            if camera_source is not None:
                revision = 0 if scene_editor is None else scene_editor.applied_revision
                camera_source.offer(model, data, f'{camera_generation}:{revision}', configuration_revision=revision)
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
