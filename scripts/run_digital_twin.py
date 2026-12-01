#!/usr/bin/env python3
# ==================== SDK_CUROBO 修改开始：MuJoCo/cuRobo 使用当前 Conda Python ====================
"""Digital twin: a simulated Marvin driven by the UNMODIFIED vendor control stack.

Starts a physics backend (Isaac Sim or MuJoCo) plus a virtual Marvin controller
speaking the real controller's UDP protocol (ports 4729/4730). Anything built
on TJ_FX_ROBOT_CONTRL_SDK — DEMO_PYTHON showcases, marvin_web, marvin_gui,
teleop, the RAG gripper API — can connect to this machine's IP exactly as it
would to the real robot at 192.168.1.190.

    # Isaac Sim backend (Robotiq-gripper USD; needs the Isaac python):
    $ISAACSIM_PYTHON_EXE scripts/run_digital_twin.py [--gui]

    # MuJoCo backend (activate an environment containing MuJoCo):
    conda activate curobo-mujoco
    python scripts/run_digital_twin.py --backend mujoco [--gui]

Then from any client on this machine/LAN (SDK completely unmodified):
    robot = Marvin_Robot(); robot.connect('<this machine IP>')

Note: the SDK's concise Connect() rejects 127.0.0.1 — use the host's LAN IP,
or add the real robot IP to a dummy interface to run scripts 100%% untouched:
    sudo ip link add marvin0 type dummy && sudo ip addr add 192.168.1.190/32 dev marvin0 && sudo ip link set marvin0 up
"""
# ==================== SDK_CUROBO 修改结束 ====================

import argparse
import logging
import os
import socket
import sys
import threading

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO_ROOT)

parser = argparse.ArgumentParser()
parser.add_argument("--backend", choices=["isaacsim", "isaac", "mujoco"], default="isaacsim",
                    help="physics backend (isaacsim needs $ISAACSIM_PYTHON_EXE; "
                         "mujoco needs `pip install mujoco`)")
parser.add_argument("--gui", action="store_true")
parser.add_argument("--controller-version", type=int, choices=(100343, 100343007),
                    help="controller version register (default: match the SDK command framing)")
parser.add_argument("--usd", default=None, help="[isaacsim] robot USD path")
parser.add_argument("--urdf", default=None, help="[mujoco] robot URDF path (default: bundled Marvin model)")
# ========================================
# MODIFICATION START: describe the single-object editable scene
# ========================================
parser.add_argument(
    "--scene",
    choices=["none", "pickplace"],
    default="none",
    help=(
        "task scene: none = robot only (default); pickplace = one "
        "floating table and one dynamic cuboid"
    ),
)
# ========================================
# MODIFICATION END: describe the single-object editable scene
# ========================================
parser.add_argument("--env-usd", default=None,
                    help="[isaacsim] reference an environment USD as backdrop; paths without "
                         "a scheme resolve against the Isaac assets root, e.g. "
                         "'Isaac/Environments/Grid/default_environment.usd' or "
                         "'Isaac/Environments/Simple_Room/simple_room.usd'")
parser.add_argument("--bind-ip", default="0.0.0.0", help="interface for the controller UDP socket")
parser.add_argument("--physics-hz", type=float, default=120.0, help="[isaacsim] sim step rate "
                    "(ignored by the mujoco backend)")
# ========================================
# MODIFICATION START: expose the provisional MuJoCo low-level control rate
# ========================================
parser.add_argument(
    "--mujoco-control-hz",
    type=float,
    default=1000.0,
    help="[mujoco] low-level PD/physics rate (default: 1000 Hz)",
)
# ========================================
# MODIFICATION END: expose the provisional MuJoCo low-level control rate
# ========================================
parser.add_argument("--state-hz", type=float, default=1000.0, help="state stream rate to the SDK")
parser.add_argument("--duration", type=float, default=0.0, help="seconds to run (0 = until closed)")
parser.add_argument("--quiet", action="store_true", help="do not log every SDK command")
# Isaac 相机采集端点(jason-dev)
parser.add_argument("--no-camera-server", action="store_true",
                    help="disable the three-camera collection endpoint")
parser.add_argument('--camera-calibration', help='[mujoco] camera calibration (default: bundled RGBD profile)')
parser.add_argument("--camera-bind", default="127.0.0.1",
                    help="[isaacsim] bind address for the RGB collection endpoint")
parser.add_argument("--camera-port", type=int, default=None,
                    help="[isaacsim] port for the RGB collection endpoint (default: 8765)")
parser.add_argument("--camera-fps", type=float, default=15.0,
                    help="[isaacsim] published RGB frame-set rate (default: 15)")
parser.add_argument("--camera-jpeg-quality", type=int, default=90,
                    help="[isaacsim] RGB JPEG quality, 30..100 (default: 90)")
parser.add_argument('--scene-bind', default='127.0.0.1', help='[mujoco] private scene API bind address')
parser.add_argument('--scene-api-port', type=int, default=8767)
parser.add_argument('--scene-data-dir', default='var/simulation-scene')
args = parser.parse_args()
if args.camera_port is None:
    args.camera_port = 8766 if args.backend == 'mujoco' else 8765

logging.basicConfig(level=logging.INFO, format="[%(asctime)s] %(name)s: %(message)s",
                    datefmt="%H:%M:%S")
log = logging.getLogger("marvin.twin")


def host_ip():
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except OSError:
        return "<this-machine-ip>"


def banner(backend):
    log.info("=" * 62)
    log.info("DIGITAL TWIN READY (%s) — connect the unmodified SDK to %s", backend, host_ip())
    log.info("  e.g.  robot = Marvin_Robot(); robot.connect('%s')", host_ip())
    log.info("=" * 62)


# ========================================
# MODIFICATION START: own MuJoCo scene synchronization lifecycle
# ========================================
def main_mujoco():
    # ==================== SDK_CUROBO 修改开始：缺少 MuJoCo 时给出 Conda 环境指引 ====================
    try:
        import mujoco  # noqa: F401
    except ImportError:
        sys.exit(
            "mujoco backend is missing from the active Conda environment; "
            "activate curobo-mujoco and install mujoco/numpy there"
        )
    # ==================== SDK_CUROBO 修改结束 ====================
    from marvin.twin.controller import VirtualMarvinController
    from marvin.twin.mailbox import PhysicsMailbox
    from marvin.twin.mujoco_bridge import (
        DEFAULT_URDF,
        build_marvin_runtime,
        run_twin_sim_mujoco,
    )
    from marvin.twin.scene_server import SceneServer

    if args.env_usd:
        log.warning("--env-usd is isaacsim-only, ignored for the mujoco backend")
    from marvin.twin.mujoco_cameras import MujocoCameraServer, load_calibration
    calibration = None if args.no_camera_server else load_calibration(args.camera_calibration)
    camera_source = None
    controller = None
    scene_server = None
    try:
        # ========================================
        # MODIFICATION START: pass the explicit MuJoCo low-level control rate
        # ========================================
        runtime = build_marvin_runtime(
            args.urdf or DEFAULT_URDF,
            scene=args.scene,
            control_hz=args.mujoco_control_hz,
            camera_calibration=calibration,
        )
        # ========================================
        # MODIFICATION END: pass the explicit MuJoCo low-level control rate
        # ========================================
        adapter = PhysicsMailbox()
        controller = VirtualMarvinController(adapter, bind_ip=args.bind_ip,
                                             state_hz=args.state_hz, controller_version=args.controller_version,
                                             log_commands=not args.quiet).start()
        if runtime.scene_editor is not None:
            scene_server = SceneServer(args.scene_data_dir, bind=args.scene_bind,
                                       port=args.scene_api_port, edit_guard=controller.scene_edit).start()
        if calibration is not None:
            camera_source = MujocoCameraServer(calibration, bind=args.camera_bind,
                                               port=args.camera_port, fps=args.camera_fps,
                                               scene_status=scene_server.state.snapshot).start()
        banner("mujoco")
        run_twin_sim_mujoco(
            runtime.model,
            runtime.act_ids,
            adapter,
            gui=args.gui,
            duration=args.duration,
            stop_event=threading.Event(),
            scene_editor=runtime.scene_editor,
            scene_mailbox=(
                None
                if scene_server is None
                else scene_server.state
            ),
            camera_source=camera_source,
            scene_edit_guard=controller.scene_edit,
            reset_scene_commands=controller.reset_scene_commands,
        )
    except KeyboardInterrupt:
        pass
    finally:
        if camera_source is not None:
            camera_source.close()
        if controller is not None:
            controller.stop()
        if scene_server is not None:
            scene_server.close()


# ========================================
# MODIFICATION END: own MuJoCo scene synchronization lifecycle
# ========================================
def main_isaac():
    from marvin import env as menv
    menv.launch(headless=not args.gui)

    from marvin.robot import MarvinM6
    from marvin.twin.controller import VirtualMarvinController
    from marvin.twin.isaac_bridge import IsaacPhysicsAdapter, run_twin_sim

    sim = menv.MarvinEnv(usd_path=args.usd or menv.DEFAULT_USD)
    environment_usd = None
    if args.env_usd:
        from marvin import scenes
        environment_usd = scenes.reference_environment_usd(sim, args.env_usd)
        log.info("environment referenced: %s", environment_usd)
    if args.scene == "pickplace":
        from marvin import scenes
        scenes.add_pickplace_isaac(sim)
        log.info("pickplace scene: table at x=%.2f, %d cubes", scenes.TABLE_CENTER[0],
                 len(scenes.CUBES))
    robot = MarvinM6(sim)
    sim.reset()
    robot.initialize()
    if args.scene != "none":
        from marvin import scenes
        try:
            scenes.strengthen_isaac_fingers(robot)
            log.info("finger drives strengthened for grasping (kp 1000)")
        except Exception:
            log.exception("could not strengthen finger drives — grasps may slip")
    camera_source = None
    controller = None
    try:
        if not args.no_camera_server:
            from marvin.twin.isaac_cameras import IsaacCameraSource
            camera_source = IsaacCameraSource(
                bind_ip=args.camera_bind,
                port=args.camera_port,
                fps=args.camera_fps,
                jpeg_quality=args.camera_jpeg_quality,
                usd_path=sim.usd_path,
                scene=args.scene,
                environment_usd=environment_usd,
            )
            camera_source.start()

        render_every = max(1, int(args.physics_hz / 60.0))
        for step in range(60):     # settle before exposing state/cameras
            rendered = (args.gui or camera_source is not None) and step % render_every == 0
            sim.step(render=rendered)
            if rendered and camera_source is not None:
                camera_source.maybe_capture()

        adapter = IsaacPhysicsAdapter()
        controller = VirtualMarvinController(adapter, bind_ip=args.bind_ip,
                                             state_hz=args.state_hz, controller_version=args.controller_version,
                                             log_commands=not args.quiet).start()
        banner("isaacsim")
        run_twin_sim(sim, robot, adapter, render=args.gui,
                     physics_hz=args.physics_hz, duration=args.duration,
                     stop_event=threading.Event(), camera_source=camera_source)
    except KeyboardInterrupt:
        pass
    finally:
        if controller is not None:
            controller.stop()
        if camera_source is not None:
            camera_source.stop()
        sim.close()


if args.backend == "mujoco":
    main_mujoco()
else:
    main_isaac()
