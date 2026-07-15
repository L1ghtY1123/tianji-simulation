# tianji-simulation — Marvin M6 digital twin (Isaac Sim + MuJoCo)

Simulation workspace for the Tianji **Marvin M6** dual 7-DOF-arm robot. The
centerpiece is a **digital twin**: a virtual Marvin controller that speaks the
real controller's UDP wire protocol, so the entire *unmodified* control stack
from `~/tianji_base` — `fx_robot.py` / `libMarvinSDK.so`, the `marvin_web`
browser console, `marvin_gui`, exoskeleton teleop, the RAG gripper CAN API,
every `DEMO_PYTHON` showcase — drives the simulated robot exactly as it drives
the real one at `192.168.1.190`. Only the IP changes.

```
 marvin_web / marvin_gui / teleop / SDK scripts        (~/tianji_base, unmodified)
        │  UDP  cmd → :4729   state ← :4730   (1 kHz, 'FX' legacy + 'FY' 100343 framing)
        ▼
 VirtualMarvinController          marvin/twin/controller.py
        │  PhysicsMailbox         marvin/twin/mailbox.py   (thread-safe, backend-neutral)
        ▼
 ┌──────┴───────────────┐
 │ Isaac Sim backend    │  marvin/twin/isaac_bridge.py   (USD, Robotiq grippers)
 │ MuJoCo backend       │  marvin/twin/mujoco_bridge.py  (URDF, real RAG grippers)
 └──────────────────────┘
```

## Requirements

| backend | needs | startup |
|---|---|---|
| `isaacsim` (default) | Isaac Sim 6.0.1 source build: `export ISAACSIM_PYTHON_EXE=/home/jason/IsaacSim/_build/linux-x86_64/release/python.sh` | ~13 s warm |
| `mujoco` | `.venv-mj` (create once: `python3 -m venv .venv-mj && .venv-mj/bin/pip install mujoco numpy`) | ~2 s |

The MuJoCo model is self-contained: it builds from the git-tracked snapshot
`assets/marvin_urdf/marvin_with_grippers.urdf` (URDF + 27 meshes, vendored
from tianji_base). When tianji_base regenerates its URDF and you *want* the
sim to follow, refresh deliberately and review the diff:

```bash
python3 scripts/sync_urdf_snapshot.py     # then: git diff assets/marvin_urdf
```

`--urdf /home/jason/tianji_base/grippers/marvin_with_grippers.urdf` runs
against the live copy without touching the snapshot.

## Quickstart: drive the sim from the web console

```bash
# 1. start a twin (pick one backend; add --scene pickplace for the tabletop task)
$ISAACSIM_PYTHON_EXE scripts/run_digital_twin.py --gui                     # Isaac Sim
.venv-mj/bin/python  scripts/run_digital_twin.py --backend mujoco --gui   # MuJoCo
.venv-mj/bin/python  scripts/run_digital_twin.py --backend mujoco --scene pickplace --gui

# 2. start the web console (other terminal)
cd /srv/robotics/shared/tianji/TJ_FX_ROBOT_CONTRL_SDK-master && \
  .venv-urdf/bin/python marvin_web.py                                     # → http://127.0.0.1:8000

# 3. in the console's top bar, connect to the SIM IP: 192.168.3.4
#    (this machine's LAN IP — the twin runs HERE; NOT 192.168.1.190, that's the real robot)
#    then: 运动控制 → 位置模式 → move joints / plan / jog / grippers as usual
```

Twin flags: `--backend isaacsim|mujoco`, `--scene none|pickplace` (default
none = robot only), `--env-usd <path>` (isaac: reference an NVIDIA-provided
environment USD as backdrop, e.g. `Isaac/Environments/Grid/default_environment.usd`
or `Isaac/Environments/Simple_Room/simple_room.usd` — resolved against the
Isaac assets root), `--gui`, `--duration <s>`, `--quiet` (don't log every SDK
command), `--state-hz` (default 1000), `--bind-ip`, `--usd` (isaac), `--urdf`
(mujoco), `--physics-hz` (isaac; mujoco steps at its 500 Hz model timestep).

## Task scenes (pick and place)

`--scene pickplace` spawns the same tabletop in either backend (defined once in
`marvin/scenes.py`): a low table (top z=0.60) in front of the robot and three 5 cm
cubes — one under each gripper at the 操作/manip preset, one in the middle.
Drive it from the web console (jog / tracker / planning + the 夹爪 tab), or
watch the scripted end-to-end demo, which plans every motion with the REAL
vendor kinematics (`fx_kine.movLA`, the exact planner behind the console's
cartesian moves) and validates grasp -> lift -> carry -> place:

```bash
.venv-mj/bin/python scripts/pickplace_demo.py [--gui]   # MuJoCo, ~1 min
```

Scene notes: in scene mode the pedestal's convex hull is taken out of contact
(it spans the tabletop volume and would eject objects); Isaac finger drives
are strengthened to kp 1000 (authored stiffness 3 cannot hold weight); the
MuJoCo model uses elliptic friction cones + `noslip_iterations=3`, without
which a grasped object creeps out of the pads during transport. The demo
validates planner output against the SDK's PNVA joint limits — movLA
occasionally returns wrapped solutions (e.g. J5=-269°) that no real joint
can reach.

Validation suite (real vendor SDK over UDP, works against either backend):

```bash
SDK=/srv/robotics/shared/tianji/TJ_FX_ROBOT_CONTRL_SDK-master
TIANJI_SDK_ROOT=$SDK $SDK/.venv-urdf/bin/python test/test_twin_with_sdk.py --ip 192.168.3.4
python3 test/test_twin_offline.py        # same suite vs a fake-physics twin, no sim needed
```

## Which IP, which console (read this once)

The twin runs on THIS machine, so "the sim's IP" is just an IP of this
machine — the twin listens on all interfaces (`--bind-ip` to restrict).

| you want to drive | console (browser URL) | IP to type in its top bar |
|---|---|---|
| **sim only** (no real robot involved) | host console `http://127.0.0.1:8000` | `192.168.3.4` (this host's LAN IP) |
| **sim, while the real robot is also in use** | docker sim console `http://172.30.0.2:8000` | **`172.30.0.1`** (the sim's fixed IP, never changes) |
| **real robot** | host console `http://127.0.0.1:8000` ONLY | `192.168.1.190` |

Rules:

- The SDK **rejects 127.0.0.1** — always use a real (non-loopback) IP, even
  when console and twin run on the same machine.
- **NEVER type `192.168.1.190` (real robot) into a console you use for sim.**
  The real robot is reachable from this machine (even via Tailscale off the
  robot LAN); every command you meant for the sim would move real hardware.
  Beware: `marvin_web`'s connect API *defaults* to `192.168.1.190` when no IP
  is given — always type the sim IP explicitly.
- One failed connect poisons the console process (its UDP :4730 stays bound)
  — **restart `marvin_web` before retrying**, don't just click connect again.
- To run scripts 100% untouched (hard-coded robot IP), alias it locally — but
  only while the real robot is unreachable:
  `sudo ip link add marvin0 type dummy && sudo ip addr add 192.168.1.190/32 dev marvin0 && sudo ip link set marvin0 up`

### Real robot AND sim at the same time

Two consoles are required. The SDK hard-binds local UDP :4730 for the
controller state stream, so one network namespace = one connection — a second
console in the same netns would interleave both controllers' 1 kHz streams
and corrupt each. Start the sim's console in Docker:

```bash
scripts/sim_console_docker.sh
```

- **sim console** → open `http://172.30.0.2:8000`, connect to **`172.30.0.1`**
- **real-robot console** → run `marvin_web.py` on the host as usual, open
  `http://127.0.0.1:8000`, connect to `192.168.1.190`

The docker sim console lives on an `--internal` docker network
(`marvin-sim-net`, subnet `172.30.0.0/24`): `172.30.0.1` is this host as seen
from inside it (a fixed alias for the twin), and the container has **no route
to the robot LAN at all** — typing `192.168.1.190` into the sim console fails
with network-unreachable instead of moving real hardware. That is the point:
the sim console physically cannot touch the real robot, so keep the roles as
listed and never drive the real robot from it. (Browser on another machine?
`172.30.0.2` is only reachable from this host — tunnel with
`ssh -L 8001:172.30.0.2:8000 <this-host>` and open `http://127.0.0.1:8001`.)

## What the twin emulates

Implemented: connect + VERSION handshake (reports 100343), 1 kHz DCSS state
stream, position-mode joint streaming, PLN planned trajectories (upload +
50 Hz playback), param get/set (EMCY soft-stop → idle), RET_REQUES echo, and a
register-level **JODELL RAG gripper** emulation on the CAN passthrough.
Accepted but no force physics: torque / impedance / force modes, drag teach.
Not emulated: PVT file upload (TCP :10240), 1 kHz data collection, controller
file transfer (`get_tool_info`).

In `marvin_web` that means: monitor, XYZ jog, position control, plan
preview/execute (with the console's own collision gate), 3D mirror/tracker,
presets, gripper tab, and teleop all work; the PVT / data-collection tabs don't.

## Backend notes

**Isaac Sim** (`marvin/twin/isaac_bridge.py`): opens
`assets/Marvin_M6_Robotiq_jason.usd` — one PhysX articulation, 26 DOF
(`Joint1..7_L/R` + 6 per Robotiq 2F-85; right-side joints suffixed `_0`; only
`finger_joint` driven, followers are PhysX mimics; authored finger drive is
weak — stiffness 3 — grasping against gravity wants ~1000). Gripper geometry
is fetched from NVIDIA's S3 asset server on first load. Velocities are
finite-differenced (PhysX reports phantom ~31 °/s on the wrist joints carrying
the gripper fixed joint). 120 Hz, real-time paced.

**MuJoCo** (`marvin/twin/mujoco_bridge.py`): builds MjSpec at startup from the
vendored URDF snapshot (`assets/marvin_urdf/`, sourced from the real control
stack — refresh via `scripts/sync_urdf_snapshot.py`), so the grippers are the
**actual RAG100-050 linkages**. Fixups applied: `package://` mesh paths resolved against
tianji_base, the 14 `<mimic>` joints become equality couplings
(`follower = offset + multiplier·driver`), position servos (arms kp 4000 /
grippers kp 30) and joint damping/armature added, and **robot self-collision
is disabled** (`contype=1 / conaffinity=0` — the convexified hulls
interpenetrate at the zero pose and pin the joints; robot-vs-object contact
still works, matching PhysX articulation behavior). 500 Hz implicitfast,
real-time paced. Gripper stroke fraction maps to `grip{L,R}_finger_joint`
target `0.767·(1−f)` rad.

## Ports & sessions (the three rules that explain every "why won't it connect")

1. **One twin per machine** — the controller port :4729 is exclusive. A second
   twin exits with a pointer to `pgrep -af run_digital_twin`.
2. **One local SDK client per machine** — the vendor SDK binds :4730
   exclusively and **never unbinds it**, even after `release`. So: close
   marvin_web's connection before running `gripper.demo` / the test suite
   locally, and if a twin dies *while a client is connected*, that client
   process must be **restarted** to reconnect (release→reconnect in-process
   fails with 端口占用).
3. **Clients survive twin restarts** — if the client stays connected while the
   twin restarts, any SDK command (e.g. clicking 位置模式) re-registers it
   with the new twin. No reconnect needed.

Also: a stale client registration on the **real** controller keeps streaming
1 kHz state to this machine's :4730 and corrupts local twin sessions — release
the real robot (MarvinPlatform disconnect, or connect+release) before twinning.

## Python API (Isaac, without the twin)

```python
from marvin import env
env.launch(headless=True)          # must be the first isaacsim call

from marvin.robot import MarvinM6
sim = env.MarvinEnv()              # opens assets/Marvin_M6_Robotiq_jason.usd
robot = MarvinM6(sim)
sim.reset()
robot.initialize()                 # re-call after every reset

robot.left_gripper.close()         # ramped to 0.70 rad, steps the sim
print(robot.left_gripper.is_grasping())
robot.ramp_joint("Joint4_L", -0.5) # move the left elbow
```

## Layout

```
marvin/                     python API package
  env.py      launch() + MarvinEnv (World, ground, lights, screenshots)
  robot.py    MarvinM6 (articulation, joint targets/ramps, body poses)
  gripper.py  RobotiqGripper (open/close/move_to/is_grasping)
  twin/       digital twin: controller.py (UDP protocol), protocol.py (wire
              structs), mailbox.py (controller↔physics), isaac_bridge.py,
              mujoco_bridge.py, rag_gripper.py (virtual JODELL RAG)
marvin/scenes.py            task scenes: one definition, Isaac + MuJoCo builders
scripts/
  run_digital_twin.py       twin entry point (--backend, --scene, --env-usd)
  pickplace_demo.py         scripted pick-and-place (MuJoCo + real movLA planner)
  sync_urdf_snapshot.py     refresh assets/marvin_urdf/ from tianji_base
  gripper_loop_demo.py      floating grasp cubes + open/close loop (Isaac)
test/
  test_gripper.py           17-check Isaac gripper verification (~4 min headless)
  test_twin_with_sdk.py     twin validation via the real vendor SDK (10 checks)
  test_twin_offline.py      same, against fake physics — no sim required
assets/                     robot USD + gripper payloads (keep paths together)
  marvin_urdf/              vendored URDF+mesh snapshot for the MuJoCo backend
outputs/                    test reports and screenshots (gitignored)
_archive/                   parked experiments, gitignored — not referenced
.venv-mj/                   MuJoCo backend venv (gitignored)
```

## Troubleshooting

| symptom | cause / fix |
|---|---|
| `cannot bind UDP :4729` | another twin is running: `pgrep -af run_digital_twin` |
| docker sim console 连接失败 at `172.30.0.1` | twin not running (`pgrep -af run_digital_twin`), or the console poisoned its :4730 on a failed attempt — start a twin, then rerun `scripts/sim_console_docker.sh` |
| console 连接失败 mentioning 端口占用 | that client process already used :4730 once — restart it (rule 2 above) |
| console connected but frozen | its twin died; start a twin, then click any mode button (rule 3) |
| `marvin_web` says 8000 已被占用 | an instance is already running: `ss -tlnp \| grep 8000` |
| MuJoCo model fails to load meshes | `assets/marvin_urdf/` incomplete — rerun `scripts/sync_urdf_snapshot.py` |
| sim model out of date vs tianji_base | that's by design (frozen snapshot); `sync_urdf_snapshot.py` to pull, or `--urdf` for the live copy |
| Isaac first run stalls | downloading the Robotiq asset from S3 — needs network once |
