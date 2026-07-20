# tianji-simulation — Marvin M6 digital twin (Isaac Sim + MuJoCo)

Simulation workspace for the Tianji **Marvin M6** dual 7-DOF-arm robot. The
centerpiece is a **digital twin**: a virtual Marvin controller that speaks the
real controller's UDP wire protocol, so the entire *unmodified* control stack
from the sibling `tianji_base` repository — `fx_robot.py` / `libMarvinSDK.so`, the `marvin_web`
browser console, `marvin_gui`, exoskeleton teleop, the RAG gripper CAN API,
every `DEMO_PYTHON` showcase — drives the simulated robot exactly as it drives
the real one at `192.168.1.190`. Only the IP changes.

```
 marvin_web / marvin_gui / teleop / SDK scripts        (sibling tianji_base)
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
| `isaacsim` (default) | Isaac Sim 6.0.1 and `ISAACSIM_PYTHON_EXE` pointing to its Python launcher | ~13 s warm |
| `mujoco` | active `curobo-mujoco` Conda environment containing cuRobo, MuJoCo, Torch/CUDA and the Web dependencies | ~2 s |

Install the lightweight Web dependencies into that same Conda environment
once if they are not already present:

```bash
conda activate curobo-mujoco
python -m pip install flask meshcat numpy trimesh yourdfpy python-fcl
```

The MuJoCo model is self-contained: it builds from the git-tracked snapshot
`assets/marvin_urdf/marvin_with_grippers.urdf` (URDF + 27 meshes, vendored
from tianji_base). When tianji_base regenerates its URDF and you *want* the
sim to follow, refresh deliberately and review the diff:

```bash
python3 scripts/sync_urdf_snapshot.py     # then: git diff assets/marvin_urdf
```

`--urdf ../tianji_base/grippers/marvin_with_grippers.urdf` runs
against the live copy without touching the snapshot.

## Quickstart: drive the sim from the web console

```bash
# terminal 1: start MuJoCo and its cuRobo planning service
conda activate curobo-mujoco
cd ~/projects/tianji-simulation
python scripts/run_digital_twin.py --backend mujoco --scene pickplace --gui

# terminal 2: mount the same Conda environment into the isolated sim console
conda activate curobo-mujoco
cd ~/projects/tianji-simulation
scripts/sim_console_conda.sh                                              # → http://172.30.0.2:8000

# the IP field is prefilled with 172.30.0.1; click Connect explicitly
#    then: 运动控制 → 位置模式 → move joints / plan / jog / grippers as usual
```

The two repositories may live under any parent directory as long as they are
siblings. If they are not siblings, export `TIANJI_BASE_ROOT` before both
commands. `run_digital_twin.py` starts the planner service itself; do not run
`run_curobo_planner_service.py` separately in the normal workflow.

For the MuJoCo backend, `run_digital_twin.py` also starts the host cuRobo
planning service on port 8010. The formal trajectory selector contains exactly
two choices: cuRobo obstacle-aware planning first and selected by default, plus
an explicit Tianji MOVLA Cartesian-line option. Formal “① 计划” and
“规划到 Tracker” send the selected value. There is no automatic fallback:
if cuRobo fails, the Web reports that failure and does not silently call MOVLA.

Live Tracker dragging always calls cuRobo IK through one latest-only queue per
arm and does not allocate an executable CPointSet. XYZ jog always uses the
existing Tianji movLA path. `--no-curobo-service` or a service-start failure
does not stop the twin; explicit MOVLA formal planning and XYZ jog remain
available, while cuRobo requests correctly report the unavailable service.

Twin flags: `--backend isaacsim|mujoco`, `--scene none|pickplace` (default
none = robot only), `--env-usd <path>` (isaac: reference an NVIDIA-provided
environment USD as backdrop, e.g. `Isaac/Environments/Grid/default_environment.usd`
or `Isaac/Environments/Simple_Room/simple_room.usd` — resolved against the
Isaac assets root), `--gui`, `--duration <s>`, `--quiet` (don't log every SDK
command), `--state-hz` (default 1000), `--bind-ip`, `--usd` (isaac), `--urdf`
(mujoco), `--physics-hz` (isaac; mujoco steps at its 500 Hz model timestep).
cuRobo service flags are `--no-curobo-service`, `--curobo-host`,
`--curobo-port`, and `--tianji-base`.

### Browser access from Windows

Keep the two Ubuntu terminals above open. On Windows, forward the isolated Web
container and open http://127.0.0.1:8001:

~~~powershell
ssh -L 8001:172.30.0.2:8000 guangyu@<ubuntu-host>
~~~

This PowerShell session only forwards the port; all simulation, cuRobo and Web
code runs on Ubuntu.

## cuRobo service calls

The normal digital-twin command owns the planner child process. For service-only
debugging, use a separate terminal:

~~~bash
conda activate curobo-mujoco
cd ~/projects/tianji-simulation
TIANJI_BASE_ROOT="$(cd ../tianji_base && pwd)"
python scripts/run_curobo_planner_service.py --host 127.0.0.1 --port 8010 --scene pickplace --tianji-base "$TIANJI_BASE_ROOT"
~~~

Python callers in the Web process use the lightweight client:

~~~python
from SDK_curobo import CuroboPlannerClient

client = CuroboPlannerClient(
    initialized_marvin_kine,
    base_url="http://127.0.0.1:8010",
)

health = client.health()
points = client.plan_xyzabc_points(
    arm="A",
    end_xyzabc=[x_mm, y_mm, z_mm, a_deg, b_deg, c_deg],
    ref_joints=[j1_deg, j2_deg, j3_deg, j4_deg, j5_deg, j6_deg, j7_deg],
    world_from_arm_base=T_world_arm_base_mm,
    vel=300.0,
    acc=300.0,
    freq_hz=50,
    max_attempts=5,
)
ik = client.solve_ik_xyzabc(
    arm="A",
    end_xyzabc=[x_mm, y_mm, z_mm, a_deg, b_deg, c_deg],
    ref_joints=[j1_deg, j2_deg, j3_deg, j4_deg, j5_deg, j6_deg, j7_deg],
    world_from_arm_base=T_world_arm_base_mm,
)
~~~

plan_xyzabc_points returns N x 7 joint angles in degrees and creates no native
pointer. solve_ik_xyzabc returns planner, reachable, joints_deg,
position_error_m and rotation_error_rad. health returns the HTTP health mapping.
Only plan_xyzabc packs a caller-owned CPointSet.

The equivalent typed HTTP calls are:

~~~bash
curl -s http://127.0.0.1:8010/health

curl -s -X POST http://127.0.0.1:8010/tools/plan_to_pose -H 'Content-Type: application/json' -d '{
  "arm": "A",
  "start_joints_deg": [15.322, -36.047, -9.341, -81.979, 8.002, 1.0, -88.499],
  "goal_position_m": [0.4685582311, 0.3054157395, 0.9541903544],
  "goal_quaternion_wxyz": [-0.0156917953, -0.5253856285, 0.8504992107, 0.0193597923],
  "vel_mm_s": 300.0,
  "acc_mm_s2": 300.0,
  "freq_hz": 50,
  "max_attempts": 5
}'

curl -s -X POST http://127.0.0.1:8010/tools/solve_ik -H 'Content-Type: application/json' -d '{
  "arm": "A",
  "current_joints_deg": [15.322, -36.047, -9.341, -81.979, 8.002, 1.0, -88.499],
  "goal_position_m": [0.4585582311, 0.3054157395, 0.9541903544],
  "goal_quaternion_wxyz": [-0.0156917953, -0.5253856285, 0.8504992107, 0.0193597923]
}'
~~~

Successful responses contain ok=true. plan_to_pose additionally returns
planner, points_deg, joint_names, sample_dt_s, planning_time_s,
position_error_m, rotation_error_rad and point_count. solve_ik returns planner,
reachable, joints_deg and the two error fields. health returns readiness for
both arms, selected scene, obstacle count, cuRobo source/version and GPU state.

HTTP 400 means invalid input, 422 means an infeasible plan or IK, 503 means busy
or temporarily unavailable, and 500 means an internal failure. The error body
contains stage, code, message, retryable and details. Full architecture and
field definitions are in ../tianji_base/SDK_curobo/README.md.

## Task scenes (pick and place)

`--scene pickplace` spawns the same tabletop in either backend (defined once in
`marvin/scenes.py`): a low table (top z=0.60) in front of the robot and three 5 cm
cubes — one under each gripper at the 操作/manip preset, one in the middle.
Drive it from the web console (jog / tracker / planning + the 夹爪 tab), or
watch the scripted end-to-end demo, which deliberately uses the real vendor
kinematics `fx_kine.movLA` to validate the explicit MOVLA path. This demo is
not the Web formal-planning default. It validates grasp -> lift -> carry ->
place:

```bash
conda activate curobo-mujoco
python scripts/pickplace_demo.py [--gui]   # MuJoCo, ~1 min
```

Scene notes: in scene mode the pedestal's convex hull is taken out of contact
(it spans the tabletop volume and would eject objects); Isaac finger drives
are strengthened to kp 1000 (authored stiffness 3 cannot hold weight); the
MuJoCo model uses elliptic friction cones + `noslip_iterations=3`, without
which a grasped object creeps out of the pads during transport. The demo
validates planner output against the SDK's PNVA joint limits — movLA
occasionally returns wrapped solutions (e.g. J5=-269°) that no real joint
can reach.

The cuRobo service applies the same fixed-overlap exception only to
`Link_Base`: the generated combined YAML remains unchanged, while the
`pickplace` in-memory A/B configs exclude that one base collision link from
world checking. `Link_Stand`, both arm chains, both active grippers, the table
top, and all four legs remain collision-enabled.

Validation suite (real vendor SDK over UDP, works against either backend):

```bash
SDK="$(cd ../tianji_base && pwd)"
TIANJI_SDK_ROOT="$SDK" python test/test_twin_with_sdk.py --ip <this-host-ip>
python test/test_twin_offline.py        # same suite vs a fake-physics twin, no sim needed
```

## Which IP, which console (read this once)

The twin runs on THIS machine, so "the sim's IP" is just an IP of this
machine — the twin listens on all interfaces (`--bind-ip` to restrict).

| you want to drive | console (browser URL) | IP to type in its top bar |
|---|---|---|
| **sim only** (no real robot involved) | isolated sim console `http://172.30.0.2:8000` | **`172.30.0.1`** (prefilled; still click Connect) |
| **sim, while the real robot is also in use** | docker sim console `http://172.30.0.2:8000` | **`172.30.0.1`** (the sim's fixed IP, never changes) |
| **real robot** | host console `http://127.0.0.1:8000` ONLY | `192.168.1.190` |

Rules:

- The SDK **rejects 127.0.0.1** — always use a real (non-loopback) IP, even
  when console and twin run on the same machine.
- **NEVER type `192.168.1.190` (real robot) into a console you use for sim.**
  The real robot is reachable from this machine (even via Tailscale off the
  robot LAN); every command you meant for the sim would move real hardware.
  The isolated sim console injects `172.30.0.1` as its default; the ordinary
  host console still defaults to the real robot IP.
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

The docker sim console resolves the sibling
`tianji_base/marvin_web.py` by default and
uses `CUROBO_PLANNER_URL=http://172.30.0.1:8010`. It lives on an `--internal` docker network
(`marvin-sim-net`, subnet `172.30.0.0/24`): `172.30.0.1` is this host as seen
from inside it (a fixed alias for the twin), and the container has **no route
to the robot LAN at all** — typing `192.168.1.190` into the sim console fails
with network-unreachable instead of moving real hardware. That is the point:
the sim console physically cannot touch the real robot, so keep the roles as
listed and never drive the real robot from it. (Browser on another machine?
`172.30.0.2` is only reachable from this host — tunnel with
`ssh -L 8001:172.30.0.2:8000 <this-host>` and open `http://127.0.0.1:8001`.)

The isolation launcher mounts the active `curobo-mujoco` Conda environment
read-only into the container and executes that environment's Python. It does
not use a venv or copy Python packages. `NO_PROXY` is set for `172.30.0.1` so
cuRobo HTTP requests stay inside the simulation bridge instead of being sent
to a configured HTTP proxy.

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
