#!/usr/bin/env python3
"""Digital twin: Isaac Sim Marvin driven by the UNMODIFIED vendor control stack.

Starts Isaac Sim with assets/Marvin_M6_Robotiq_jason.usd plus a virtual Marvin
controller speaking the real controller's UDP protocol (ports 4729/4730).
Anything built on TJ_FX_ROBOT_CONTRL_SDK — DEMO_PYTHON showcases, marvin_web,
marvin_gui, teleop, the RAG gripper API — can connect to this machine's IP
exactly as it would to the real robot at 192.168.1.190.

    $ISAACSIM_PYTHON_EXE scripts/run_digital_twin.py          # headless
    $ISAACSIM_PYTHON_EXE scripts/run_digital_twin.py --gui    # watch it live

Then from any client on this machine/LAN (SDK completely unmodified):
    robot = Marvin_Robot(); robot.connect('<this machine IP>')

Note: the SDK's concise Connect() rejects 127.0.0.1 — use the host's LAN IP,
or add the real robot IP to a dummy interface to run scripts 100%% untouched:
    sudo ip link add marvin0 type dummy && sudo ip addr add 192.168.1.190/32 dev marvin0 && sudo ip link set marvin0 up
"""

import argparse
import logging
import os
import socket
import sys
import threading
import time

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO_ROOT)

from marvin import env as menv  # noqa: E402

parser = argparse.ArgumentParser()
parser.add_argument("--usd", default=menv.DEFAULT_USD)
parser.add_argument("--gui", action="store_true")
parser.add_argument("--bind-ip", default="0.0.0.0", help="interface for the controller UDP socket")
parser.add_argument("--physics-hz", type=float, default=120.0)
parser.add_argument("--state-hz", type=float, default=1000.0, help="state stream rate to the SDK")
parser.add_argument("--duration", type=float, default=0.0, help="seconds to run (0 = until closed)")
parser.add_argument("--quiet", action="store_true", help="do not log every SDK command")
args = parser.parse_args()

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


menv.launch(headless=not args.gui)

from marvin.robot import MarvinM6  # noqa: E402
from marvin.twin.controller import VirtualMarvinController  # noqa: E402
from marvin.twin.isaac_bridge import IsaacPhysicsAdapter, run_twin_sim  # noqa: E402

sim = menv.MarvinEnv(usd_path=args.usd)
robot = MarvinM6(sim)
sim.reset()
robot.initialize()
for _ in range(60):     # settle before exposing state
    sim.step(render=False)

adapter = IsaacPhysicsAdapter()
controller = VirtualMarvinController(adapter, bind_ip=args.bind_ip,
                                     state_hz=args.state_hz,
                                     log_commands=not args.quiet).start()

log.info("=" * 62)
log.info("DIGITAL TWIN READY — connect the unmodified SDK to %s", host_ip())
log.info("  e.g.  robot = Marvin_Robot(); robot.connect('%s')", host_ip())
log.info("=" * 62)

stop_event = threading.Event()
try:
    run_twin_sim(sim, robot, adapter, render=args.gui,
                 physics_hz=args.physics_hz, duration=args.duration,
                 stop_event=stop_event)
except KeyboardInterrupt:
    pass
finally:
    controller.stop()
    sim.close()
