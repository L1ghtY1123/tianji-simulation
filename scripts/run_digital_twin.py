#!/usr/bin/env python3
"""Expose the selected physics backend to Base on its private simulation network."""

import argparse
import logging
import os
import sys
import threading

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO_ROOT)

parser = argparse.ArgumentParser()
parser.add_argument("--backend", choices=["isaacsim", "isaac", "mujoco"], default="mujoco")
parser.add_argument("--gui", action="store_true", help="[mujoco] show the local viewer")
parser.add_argument("--usd", default=None, help="[isaacsim] robot USD path")
parser.add_argument("--controller-version", type=int, choices=(100343, 100343007),
                    help="controller version register (default: match the SDK command framing)")
parser.add_argument("--urdf", default=None, help="[mujoco] robot URDF path (default: bundled Marvin model)")
parser.add_argument(
    "--scene",
    choices=["none", "pickplace"],
    default="none",
    help=(
        "MuJoCo demo scene. Isaac loads its saved Base scene or seeds the M6 workcell on an empty volume."
    ),
)
# ========================================
# MODIFICATION END: describe the single-object editable scene
# ========================================
parser.add_argument("--env-usd", help="[isaac] local RoboLab workcell USD")
parser.add_argument("--bind-ip", default="0.0.0.0", help="interface for the controller UDP socket")
parser.add_argument("--physics-hz", type=float, default=50.0, help="[isaacsim] PhysX steps per second (default 50, one step per 20 ms PLN interval) "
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
parser.add_argument("--no-camera-server", action="store_true")
parser.add_argument("--camera-calibration", help="[mujoco] RGBD calibration (Isaac uses its release camera rig)")
parser.add_argument("--camera-bind", default="127.0.0.1")
parser.add_argument("--camera-port", type=int, default=8766)
parser.add_argument("--camera-fps", type=float, default=10.)
parser.add_argument("--scene-bind", default="127.0.0.1")
parser.add_argument('--scene-api-port', type=int, default=8767)
parser.add_argument('--scene-data-dir', default='var/simulation-scene')
args = parser.parse_args()

logging.basicConfig(level=logging.INFO, format="[%(asctime)s] %(name)s: %(message)s",
                    datefmt="%H:%M:%S")
log = logging.getLogger("marvin.twin")


def main_mujoco():
    try:
        import mujoco  # noqa: F401
    except ImportError:
        sys.exit(
            "mujoco backend is missing from the active Conda environment; "
            "activate an environment with mujoco and numpy installed"
        )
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
        log.info("MuJoCo control, scene and camera services are on the Base network")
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
    if args.urdf or args.camera_calibration:
        parser.error("Isaac loads its matching URDF and camera rig from TIANJI_M6_RELEASE")
    camera_environment = os.environ.copy()
    from marvin.twin.isaac_render import create_app
    if not 0 < args.physics_hz <= 1000:
        parser.error('--physics-hz must be within (0, 1000]')
    sys.argv = sys.argv[:1]
    if args.gui:
        logging.getLogger(__name__).info("Isaac runs headless and provides camera views through Base.")
    app = create_app()
    try:
        from marvin.twin.isaac_bridge import run
        run(args, app, camera_environment)
    except KeyboardInterrupt:
        pass
    except Exception:
        log.exception('Isaac simulation failed')
        app.close(wait_for_replicator=False, exit_code=1)
        raise
    app.close(wait_for_replicator=False)


if __name__ == '__main__':
    if args.backend == 'mujoco':
        main_mujoco()
    else:
        main_isaac()
