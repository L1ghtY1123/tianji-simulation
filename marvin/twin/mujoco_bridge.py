"""MuJoCo backend for the digital twin (alternative to Isaac Sim).

Builds an MjModel straight from the real control stack's combined URDF
(tianji_base/grippers/marvin_with_grippers.urdf) — so unlike the Isaac USD,
the sim grippers are the actual JODELL RAG100-050 linkages. The URDF needs
three fixups MuJoCo's parser doesn't do:

  * package:// mesh paths (one package name contains spaces) -> absolute paths
  * <mimic> joints (ignored by MuJoCo) -> equality joint couplings
    follower = offset + multiplier * driver  (all 14 RAG followers are linear)
  * no actuators/damping in a SolidWorks export -> position servos + joint
    damping/armature added programmatically via MjSpec

Self-collision is disabled (contype=1/conaffinity=0 on every robot geom:
robot-robot pairs never collide, robot vs default-flagged objects still do),
matching the PhysX articulation behavior of the Isaac backend — at the zero
pose the convexified link hulls interpenetrate and would pin the joints.

Joint mapping is the same identity as isaac_bridge: SDK arm A/B joints 0..6
(degrees) <-> Joint1..7_L/R (radians).
"""

import logging
import os
import time
import xml.etree.ElementTree as ET

import numpy as np

# ==================== SDK_CUROBO 修改开始：实时 URDF 默认定位同级 tianji_base ====================
from ..project_paths import resolve_tianji_base_root
# ========================================
# MODIFICATION START: use explicit standard joint torque PD
# ========================================
from .pd_control import joint_pd_torque
# ========================================
# MODIFICATION END: use explicit standard joint torque PD
# ========================================
# ==================== SDK_CUROBO 修改结束 ====================

log = logging.getLogger("marvin.twin")

# Default model = the git-tracked snapshot in this repo (refresh deliberately
# with scripts/sync_urdf_snapshot.py); fall back to the live tianji_base copy
# only if the snapshot is missing. --urdf overrides either.
_REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SNAPSHOT_URDF = os.path.join(_REPO_ROOT, "assets", "marvin_urdf", "marvin_with_grippers.urdf")
# ==================== SDK_CUROBO 修改开始：移除旧 /home/jason 运行时依赖 ====================
LIVE_URDF = str(
    resolve_tianji_base_root() / "grippers" / "marvin_with_grippers.urdf"
)
# ==================== SDK_CUROBO 修改结束 ====================
DEFAULT_URDF = SNAPSHOT_URDF if os.path.exists(SNAPSHOT_URDF) else LIVE_URDF
ARM_JOINTS = [[f"Joint{i}_L" for i in range(1, 8)], [f"Joint{i}_R" for i in range(1, 8)]]
GRIP_DRIVERS = ["gripL_finger_joint", "gripR_finger_joint"]
GRIPPER_CLOSED_RAD = 0.767   # RAG100-050 pads touching (same as viewer3d.py)

# ========================================
# MODIFICATION START: explicit arm PD gains and URDF torque limits
# ========================================
ARM_KP = np.full(7, 12000.0)
ARM_KD = np.full(7, 600.0)
GRIP_KP, GRIP_KV, GRIP_FORCE = 200.0, 10.0, 200.0
DEFAULT_MUJOCO_CONTROL_HZ = 1000.0
# ========================================
# MODIFICATION END: explicit arm PD gains and URDF torque limits
# ========================================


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
def build_marvin_model(
    urdf_path=DEFAULT_URDF,
    self_collision=False,
    scene="none",
    control_hz=DEFAULT_MUJOCO_CONTROL_HZ,
):
    """URDF -> compiled MjModel with actuators + mimic couplings.

    scene: "none" (robot only) or a name from marvin.scenes (e.g. "pickplace"
    adds a table + cubes; the pedestal's convex hull is taken out of contact
    so objects resting inside its bounding volume aren't ejected).

    Returns (model, act_ids) where act_ids = {joint_name: actuator index} for
    the 14 arm joints and 2 gripper drivers.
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
            mesh.set("filename", _resolve_mesh(fn, urdf_dir))

    mimics = []   # (follower, driver, multiplier, offset)
    for joint in root.iter("joint"):
        m = joint.find("mimic")
        if m is not None:
            mimics.append((joint.get("name"), m.get("joint"),
                           float(m.get("multiplier", 1.0)), float(m.get("offset", 0.0))))

    spec = mujoco.MjSpec.from_string(ET.tostring(root, encoding="unicode"))

    arm_names = set(ARM_JOINTS[0]) | set(ARM_JOINTS[1])
    follower_names = {f for f, *_ in mimics}
    for j in spec.joints:
        if j.name in arm_names:
            damping, armature = 20.0, 0.5
        elif j.name in GRIP_DRIVERS or j.name in follower_names:
            damping, armature = 0.2, 0.01
        else:
            continue
        j.damping = np.array([[damping], [0.0], [0.0]])   # per-DOF in mujoco>=3.10
        j.armature = armature

    # ========================================
    # MODIFICATION START: arm motors accept torque; grippers retain position servos
    # ========================================
    for name in ARM_JOINTS[0] + ARM_JOINTS[1]:
        a = spec.add_actuator()
        a.name = "act_" + name
        a.target = name
        a.trntype = mujoco.mjtTrn.mjTRN_JOINT
        a.gaintype = mujoco.mjtGain.mjGAIN_FIXED
        a.gainprm[0] = 1.0
        a.biastype = mujoco.mjtBias.mjBIAS_NONE
        a.forcerange = [-arm_effort[name], arm_effort[name]]

    for name in GRIP_DRIVERS:
        a = spec.add_actuator()
        a.name = "act_" + name
        a.target = name
        a.trntype = mujoco.mjtTrn.mjTRN_JOINT
        a.gaintype = mujoco.mjtGain.mjGAIN_FIXED
        a.gainprm[0] = GRIP_KP
        a.biastype = mujoco.mjtBias.mjBIAS_AFFINE
        a.biasprm[0], a.biasprm[1], a.biasprm[2] = 0.0, -GRIP_KP, -GRIP_KV
        a.forcerange = [-GRIP_FORCE, GRIP_FORCE]
    # ========================================
    # MODIFICATION END: arm motors accept torque; grippers retain position servos
    # ========================================

    for follower, driver, mult, off in mimics:
        e = spec.add_equality()
        e.type = mujoco.mjtEq.mjEQ_JOINT
        e.name1, e.name2 = follower, driver
        e.data[0], e.data[1] = off, mult

    if not self_collision:
        for g in spec.geoms:
            g.contype, g.conaffinity = 1, 0

    if scene != "none":
        from .. import scenes
        # pedestal/stand hull (worldbody geoms) out of contact entirely: its
        # convex hull spans the tabletop volume and would eject scene objects
        for g in spec.worldbody.geoms:
            g.contype, g.conaffinity = 0, 0
        if scene == "pickplace":
            scenes.add_pickplace_mujoco(spec)   # scene geoms keep default 1/1
        else:
            raise ValueError(f"unknown scene {scene!r} (choose from {scenes.SCENES})")

    spec.option.timestep = 1.0 / control_hz
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    # elliptic cones + impratio + noslip: without these, a grasped object
    # creeps tangentially out of the pads during transport (soft-contact drift)
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio = 10.0
    spec.option.noslip_iterations = 3
    spec.visual.global_.offwidth, spec.visual.global_.offheight = 1280, 960

    model = spec.compile()
    act_ids = {model.actuator(i).name[len("act_"):]: i for i in range(model.nu)}
    src = "snapshot" if urdf_path == SNAPSHOT_URDF else "live"
    log.info("MuJoCo model from %s (%s): nq=%d nu=%d neq=%d (%d mimic couplings)",
             urdf_path, src, model.nq, model.nu, model.neq, len(mimics))
    return model, act_ids
# ========================================
# MODIFICATION END: make the low-level MuJoCo control rate explicit
# ========================================


def run_twin_sim_mujoco(model, act_ids, adapter, gui=False, duration=0.0, stop_event=None):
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

    data = mujoco.MjData(model)
    qadr = {model.joint(i).name: int(model.joint(i).qposadr[0]) for i in range(model.njnt)}
    vadr = {model.joint(i).name: int(model.joint(i).dofadr[0]) for i in range(model.njnt)}
    arm_q = [[qadr[n] for n in ARM_JOINTS[i]] for i in (0, 1)]
    arm_v = [[vadr[n] for n in ARM_JOINTS[i]] for i in (0, 1)]
    arm_act = [[act_ids[n] for n in ARM_JOINTS[i]] for i in (0, 1)]
    grip_act = [act_ids[n] for n in GRIP_DRIVERS]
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
                    data.ctrl[grip_act[i]] = GRIPPER_CLOSED_RAD * (1.0 - grips[i])
                    last_grip[i] = grips[i]
            # ========================================
            # MODIFICATION END: apply PD to startup hold or live q/qd references
            # ========================================
            mujoco.mj_step(model, data)
            adapter.publish_state(*read_state())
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
