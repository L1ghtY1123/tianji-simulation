# jason_isaac — Marvin M6 + Robotiq 2F-85 Isaac Sim workspace

Dual-arm Marvin M6 with two Robotiq 2F-85 grippers, verified on Isaac Sim 6.0.1
(source build at `/home/jason/IsaacSim`).

```bash
export ISAACSIM_PYTHON_EXE=/home/jason/IsaacSim/_build/linux-x86_64/release/python.sh
```

## Layout

```
assets/                     robot USD + gripper payloads (paths are relative — keep together)
  Marvin_M6_Robotiq_jason.usd   main robot (payloads ./gripper_*.usd + payloads/Gripper_*/)
  gripper_left.usd / gripper_right.usd   wrappers for NVIDIA's Robotiq 2F-85 asset (fetched from S3!)
  payloads/Gripper_*/Robotiq_2F_85.usd   AssemblerFixedJoint + placement overlays
marvin/                     python API package
  env.py      launch() + MarvinEnv (World, ground, lights, floating cubes, screenshots)
  robot.py    MarvinM6 (articulation, joint targets/ramps, body poses)
  gripper.py  RobotiqGripper (open/close/move_to/is_grasping)
test/
  test_gripper.py           17-check verification suite (attachment, mimics, tracking, arm-follow)
scripts/
  gripper_loop_demo.py      floating grasp cubes + continuous open/close loop
outputs/                    test reports and screenshots land here
_archive/                   parked, NOT referenced by anything above — delete when confident
  cosmos3_pipeline/         binary-trace runner scripts + README (see xuan's shared entry for the live copy)
  runs/ traces/ robolab_videos/   old experiment inputs/outputs
  usd/                      unused USDs (original/RDT2/arm-only, URDF import, 2F-140, assembler leftovers)
```

## Quickstart

```bash
# verify the grippers (headless, ~4 min; report + screenshots in outputs/gripper_tests/run_<ts>/)
$ISAACSIM_PYTHON_EXE test/test_gripper.py

# watch the grippers grab floating cubes in a loop (close window / Ctrl+C to stop)
$ISAACSIM_PYTHON_EXE scripts/gripper_loop_demo.py --gui
```

## Digital twin (real control stack -> Isaac Sim)

`marvin/twin/` emulates the real Marvin controller's UDP protocol (ports
4729/4730, reverse-engineered from the open TJ_FX_ROBOT_CONTRL_SDK sources —
both the legacy 'FX' framing the shipped libMarvinSDK.so speaks and the
checksummed 100343 'FY' framing). The UNMODIFIED vendor stack (fx_robot.py,
DEMO_PYTHON showcases, marvin_web/gui/teleop, the RAG gripper CAN API)
controls the Isaac Marvin exactly as it controls the real robot:

```bash
$ISAACSIM_PYTHON_EXE scripts/run_digital_twin.py [--gui]     # twin up
# then from any SDK client, pointed at this machine instead of 192.168.1.190:
#   robot = Marvin_Robot(); robot.connect('<this-machine-ip>')
python3 test/test_twin_with_sdk.py --ip <this-machine-ip>    # validation suite
```

Implemented: connect + VERSION handshake, 1 kHz DCSS state stream, position
mode joint streaming, PLN planned trajectories (upload + 50 Hz playback),
param get/set (EMCY soft-stop), RET_REQUES echo, JODELL RAG gripper emulation
on the CAN passthrough (mapped to the sim's Robotiq by stroke fraction).
Not emulated: torque/impedance/force modes (accepted, no force physics),
PVT file upload (TCP 10240), 1 kHz data collection.

CAUTION: if the REAL robot controller has a stale client registration it
keeps streaming 1 kHz state to this machine's port 4730 and corrupts local
SDK clients (fb_joint_pos/params flip between twin and real robot). Release
the real robot (MarvinPlatform disconnect, or connect+release) or run the
client in a container (`docker run --rm -v ...:... python:3.12-slim ...`)
before local twin sessions.

## API example

```python
from marvin import env
env.launch(headless=True)          # must be the first isaacsim call

from marvin.robot import MarvinM6
sim = env.MarvinEnv()              # opens assets/Marvin_M6_Robotiq_jason.usd
robot = MarvinM6(sim)
sim.reset()
robot.initialize()

robot.left_gripper.close()         # ramped to 0.70 rad, steps the sim
print(robot.left_gripper.is_grasping())   # True if fingers stalled on an object
robot.left_gripper.open()
robot.ramp_joint("Joint4_L", -0.5) # move the left elbow
```

## Model facts

- Single PhysX articulation, 26 DOF: `Joint1..7_L/R` (14) + 6 per gripper.
  Left gripper keeps plain joint names (`finger_joint`); the right one is
  suffixed `_0` (`finger_joint_0`) — same convention as the tianji runner.
- Only `finger_joint` is driven (limits 0–47°); the five followers per gripper
  are PhysX mimic joints (gearing ±1).
- Authored finger drive is weak (stiffness 3, maxForce 26): fine for demos,
  but grasping against gravity needs runner-style gains (stiffness ~1000).
- The gripper geometry/physics comes from NVIDIA's S3 asset server
  (`Assets/Isaac/6.0/.../Robotiq/2F-85/`) — first load needs network access.
