# tianji-simulation — Marvin M6 digital twin (Isaac Sim + MuJoCo)

Simulation workspace for the Tianji **Marvin M6** dual 7-DOF-arm robot. The
centerpiece is a **digital twin**: a virtual Marvin controller that speaks the
real controller's UDP wire protocol, so the entire *unmodified* control stack
from `~/tianji_base` — `fx_robot.py` / `libMarvinSDK.so`, the `marvin_web`
browser console, `marvin_gui`, exoskeleton teleop, the RAG gripper CAN API,
every `DEMO_PYTHON` showcase — drives the simulated robot exactly as it drives
the real one at `192.168.1.190`. Only the IP changes.

```
 marvin_web / marvin_gui / teleop / SDK scripts                  (~/tianji_base)
        │  UDP  cmd → :4729   state ← :4730   (1 kHz, 'FX' legacy + 'FY' 100343 framing)
        ▼
 VirtualMarvinController          marvin/twin/controller.py
        │  PhysicsMailbox         marvin/twin/mailbox.py   (thread-safe, backend-neutral)
        ▼
 ┌──────┴───────────────┐
 │ Isaac Sim backend    │  marvin/twin/isaac_bridge.py   (USD, Robotiq grippers)
 │ MuJoCo backend       │  marvin/twin/mujoco_bridge.py  (URDF, real RAG grippers)
 └──────────────────────┘

 Isaac's head + two wrist cameras ── HTTP :8765 ──→ marvin_web LeRobot recorder
```

## Requirements

| backend | needs | startup |
|---|---|---|
| `isaacsim` (default) | Isaac Sim 6.0.1 source build: `export ISAACSIM_PYTHON_EXE=/home/jason/IsaacSim/_build/linux-x86_64/release/python.sh` | ~13 s warm |
| `mujoco` | Docker (recommended), or `.venv-mj` (create once: `python3 -m venv .venv-mj && .venv-mj/bin/pip install mujoco numpy`) | ~2 s |

The MuJoCo model is self-contained: it builds from the git-tracked snapshot
`assets/marvin_urdf/marvin_with_grippers.urdf` (URDF + 27 meshes, vendored
from tianji_base). When tianji_base regenerates its URDF and you *want* the
sim to follow, refresh deliberately and review the diff:

```bash
python3 scripts/sync_urdf_snapshot.py     # then: git diff assets/marvin_urdf
```

`--urdf /home/jason/tianji_base/grippers/marvin_with_grippers.urdf` runs
against the live copy without touching the snapshot.

## Launch matrix

| use case | twin command | console command | robot IP in the console | cameras |
|---|---|---|---|---|
| Isaac collection | `scripts/run_isaac_twin.sh` | `scripts/sim_console_docker.sh` | `172.30.0.1` | three Isaac RGB streams |
| Isaac robot-only | `scripts/run_isaac_twin.sh --no-camera-server` | `scripts/sim_console_docker.sh --backend isaac --camera-mode none` | `172.30.0.1` | disabled |
| MuJoCo visible/isolated | `scripts/run_mujoco_docker.sh --gui --detach` | `scripts/sim_console_docker.sh --backend mujoco` | `172.30.0.3` | disabled |

The backend and camera mode are deliberately separate.  The unchanged/default
console command remains the Isaac collector path and checks camera health before
starting.  `--backend mujoco` safely defaults to `--camera-mode none`: it starts a
robot-control/monitoring console without waiting for port 8765.  MuJoCo currently
has no calibrated data-collection cameras, so `--backend mujoco --camera-mode
isaac` is rejected rather than silently recording mismatched images.

`sim_console_docker.sh` is the live-development path: it mounts the neighboring
`tianji_base` checkout so Web/Python edits are visible immediately, while the
full `tianji-base-console:<version>-cpu` image supplies the Python, native system,
and LeRobot dependencies. No host `.venv-urdf` is required. For a
source-independent deployment on another computer, load the same versioned image
from the SSH image store and run the base console launcher in `--mode external`
on the same internal network. The former optimizes iteration; the latter runs the
versioned application snapshot baked into the portable image.

On the shared workstation, first read the Chinese
[`多人操作手册`](docs/MULTI_USER.md) or its offline
[`HTML version`](docs/SHARED_WORKSTATION_ZH.html), then source
`scripts/sim_user_profile.sh` in every twin/console terminal. The bare defaults
are only for a single-user host.

## Quickstart: Isaac collection

```bash
# 1. start the Isaac twin (the Docker collector below uses its camera endpoint)
scripts/run_isaac_twin.sh
# equivalent to:
# $ISAACSIM_PYTHON_EXE scripts/run_digital_twin.py --gui --backend isaac --scene pickplace

# 2. start the isolated simulation web console (other terminal)
scripts/sim_console_docker.sh                              # → http://172.30.0.2:8000

# 3. in the console's top bar, connect to 172.30.0.1 (the fixed Docker bridge SIM IP)
#    (NOT 192.168.1.190, which is the real robot)
#    then: 运动控制 → 位置模式 → move joints / plan / jog / grippers as usual
#    数据采集 → create/open dataset → start → save records all three Isaac cameras

# 4. cleanly stop the isolated console and its bridge-only camera proxy
scripts/sim_console_docker.sh --stop
```

`run_isaac_twin.sh` keeps Isaac on the host and accepts extra twin flags after
its standard `--gui --backend isaac --scene pickplace` arguments. In a named
shared-workstation profile, its assigned bind IP and camera port are
authoritative. Set `ISAACSIM_PYTHON_EXE` on machines where Isaac is installed at
another path.

## Quickstart: isolated MuJoCo

```bash
# Builds tianji-mujoco-twin:0.1.0-cpu on first use, starts physics at
# 172.30.0.3, and opens the native GPU-accelerated MuJoCo viewer.
scripts/run_mujoco_docker.sh --gui --detach

# Start a robot-only console. There is no Isaac camera readiness check/proxy.
scripts/sim_console_docker.sh --backend mujoco

# In http://172.30.0.2:8000, connect to 172.30.0.3.
# If Chrome reports WebGL unavailable, open it with the sibling helper:
../tianji_base/scripts/open_web_gpu.sh http://172.30.0.2:8000

scripts/sim_console_docker.sh --stop
scripts/run_mujoco_docker.sh --stop
```

The MuJoCo image supplies the pinned Python, MuJoCo, GL, and system dependency
environment. For development, the launcher mounts the current
`tianji-simulation` checkout read-only by default, so edits to twin Python,
URDF, meshes, and scene assets need only a twin restart, not an image rebuild.
Set `TIANJI_MUJOCO_LIVE_SOURCE=0` to deliberately test the application snapshot
baked into the image. The twin does not mount or depend on `tianji_base`. It
joins the same internal-only bridge as the console but uses its own IP/network namespace:
controller commands enter `172.30.0.3:4729/udp`, and state returns to the SDK
client at `172.30.0.2:4730/udp`.  No UDP port is published on the host and the
container has no route to the real robot LAN.  `Ctrl-C` cleanly stops a
foreground twin; `--stop` handles detached twins.

The exact portable tag is read from `docker/mujoco/VERSION`; for this release it
is **`tianji-mujoco-twin:0.1.0-cpu`**.  Build without starting a twin, archive it
with the base repo's checksum-verifying image helper, and store it on the SSH
file server as follows (SSH key authentication is preferred):

```bash
scripts/run_mujoco_docker.sh --build-only

bash ../tianji_base/scripts/console_image_bundle.sh push-ssh \
  root@95.169.4.84:/srv/tianji-images/mujoco \
  tianji-mujoco-twin:0.1.0-cpu

# On another computer: download, SHA-256 verify, and docker load in one command.
bash ../tianji_base/scripts/console_image_bundle.sh pull-ssh \
  root@95.169.4.84:/srv/tianji-images/mujoco/tianji-mujoco-twin_0.1.0-cpu.tar.zst

scripts/run_mujoco_docker.sh --gui --detach
```

The SSH location is a checksum-verified file store, not an OCI registry; an
administrator must provision the directory and SSH credentials. If the server
is later replaced by an OCI registry, set `TIANJI_MUJOCO_IMAGE`
to that registry tag.  The launcher automatically `docker pull`s a missing
non-local image.

The direct host/venv backend remains available for development:

```bash
.venv-mj/bin/python scripts/run_digital_twin.py --backend mujoco --scene pickplace --gui
TIANJI_SIM_ROBOT_IP=172.30.0.1 scripts/sim_console_docker.sh --backend mujoco
```

The IP override only changes the launcher's instruction; enter `172.30.0.1` in
the console for a host MuJoCo process.  Neither MuJoCo launch mode currently
provides the calibrated camera endpoint used by the Isaac collector.

### Multiple developers on one Docker host

Use the fixed allocations and sourced profiles in the Chinese
[`多人操作手册`](docs/MULTI_USER.md). It covers concurrent per-user MuJoCo
and Isaac stacks, unique camera ports, separate writable checkouts/data, remote
access, cleanup, and the single-operator/read-only-viewer policy for the physical
robot. Start every simulation terminal with:

```bash
source scripts/sim_user_profile.sh
```

Twin flags: `--backend isaacsim|isaac|mujoco`, `--scene none|pickplace` (default
none = robot only), `--env-usd <path>` (isaac: reference an NVIDIA-provided
environment USD as backdrop, e.g. `Isaac/Environments/Grid/default_environment.usd`
or `Isaac/Environments/Simple_Room/simple_room.usd` — resolved against the
Isaac assets root), `--gui`, `--duration <s>`, `--quiet` (don't log every SDK
command), `--state-hz` (default 1000), `--bind-ip`, `--usd` (isaac), `--urdf`
(mujoco), `--physics-hz` (isaac; mujoco steps at its 500 Hz model timestep).
Isaac also publishes the calibrated 640×480 head, left-wrist, and right-wrist RGB
streams by default. Configure that local collector endpoint with `--camera-bind`,
`--camera-port`, `--camera-fps`, and `--camera-jpeg-quality`, or disable it with
`--no-camera-server`. MuJoCo does not provide this camera endpoint.

`sim_console_docker.sh` gives the vendor SDK its own network namespace and runs on
an internal-only Docker bridge, so it cannot route to the real robot LAN. It keeps
the exact Isaac command's safe localhost camera bind and, only in `isaac` camera
mode, manages a `socat` proxy that listens on `172.30.0.1`. The host checkout
remains the authoritative code/data directory and is mounted into the console
container; there is no second copy.  Console shutdown allows 150 seconds for a
running recorder to finalize before Docker may send SIGKILL.  If `docker stop`
is interrupted, the launcher leaves a still-running container intact instead of
force-removing it and risking partial episode data.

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
| **host Isaac, while the real robot is also in use** | docker sim console `http://172.30.0.2:8000` | **`172.30.0.1`** (internal bridge host) |
| **container MuJoCo** | docker sim console `http://172.30.0.2:8000` | **`172.30.0.3`** (isolated twin container) |
| **real robot** | host console `http://127.0.0.1:8000` ONLY | `192.168.1.190` |

Rules:

- The SDK **rejects 127.0.0.1** — always use a real (non-loopback) IP, even
  when console and twin run on the same machine.
- **NEVER type `192.168.1.190` (real robot) into a console you use for sim.**
  The real robot is reachable from this machine (even via Tailscale off the
  robot LAN); every command you meant for the sim would move real hardware.
  Beware: `marvin_web`'s connect API *defaults* to `192.168.1.190` when no IP
  is given — always type the sim IP explicitly.
- The current `tianji_base` SDK wrapper closes both UDP sockets on release, and
  release → reconnect in the same Console process is supported and tested.
  Only old deployed images may leave :4730 bound; restart such an old Console
  if it reports 端口占用, and upgrade it rather than relying on that workaround.
- To run scripts 100% untouched (hard-coded robot IP), alias it locally — but
  only while the real robot is unreachable:
  `sudo ip link add marvin0 type dummy && sudo ip addr add 192.168.1.190/32 dev marvin0 && sudo ip link set marvin0 up`

### Real robot AND sim at the same time

Two consoles are required. The SDK hard-binds local UDP :4730 for the
controller state stream, so one network namespace = one connection — a second
console in the same netns would interleave both controllers' 1 kHz streams
and corrupt each. Start the sim's console in Docker:

```bash
scripts/sim_console_docker.sh                          # host Isaac + cameras
# or: scripts/sim_console_docker.sh --backend mujoco  # container MuJoCo, no cameras
```

- **Isaac sim console** → open `http://172.30.0.2:8000`, connect to **`172.30.0.1`**
- **MuJoCo sim console** → open the same URL, connect to **`172.30.0.3`**
- **real-robot console** → run `marvin_web.py` on the host as usual, open
  `http://127.0.0.1:8000`, connect to `192.168.1.190`

The docker sim console lives on an `--internal` docker network
(`marvin-sim-net`, subnet `172.30.0.0/24`): `172.30.0.1` is this host as seen
from inside it, `172.30.0.3` is the optional MuJoCo twin, and the containers have **no route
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
Not emulated: PVT file upload (TCP :10240), the controller's legacy 1 kHz file
collection service, and controller file transfer (`get_tool_info`).

In `marvin_web` that means: monitor, XYZ jog, position control, plan
preview/execute (with the console's own collision gate), 3D mirror/tracker,
presets, gripper tab, teleop, and the application-level **LeRobot data collection**
tab all work. PVT and the legacy controller-file collection path do not.

## Backend notes

**Isaac Sim** (`marvin/twin/isaac_bridge.py`): opens
`assets/Marvin_M6_Robotiq_jason.usd` — one PhysX articulation, 26 DOF
(`Joint1..7_L/R` + 6 per Robotiq 2F-85; right-side joints suffixed `_0`; only
`finger_joint` driven, followers are PhysX mimics; authored finger drive is
weak — stiffness 3 — grasping against gravity wants ~1000). Gripper geometry
is fetched from NVIDIA's S3 asset server on first load. Velocities are
finite-differenced (PhysX reports phantom ~31 °/s on the wrist joints carrying
the gripper fixed joint). 120 Hz, real-time paced. The recorder creates transient
render products on the USD's three already-calibrated camera prims; it does not
modify their transforms or lens parameters. Each published frame set shares one
monotonic timestamp and frame index, so the recorder can reject frozen/stale data.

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

1. **One twin per network namespace/IP** — controller port :4729 is exclusive
   on an address.  A host Isaac twin (`172.30.0.1`) and isolated MuJoCo twin
   (`172.30.0.3`) can coexist because their sockets are in separate namespaces.
   A second host twin exits with a pointer to `pgrep -af run_digital_twin`.
2. **One active SDK client per network namespace** — the vendor SDK binds
   :4730 exclusively.  Keep the host real-robot console and Docker sim console
   in their assigned namespaces.  Current `tianji_base` releases that socket
   and supports reconnect; the restart workaround applies only to old images
   that predate the socket-lifecycle fix.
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
  run_isaac_twin.sh         one-command standard host Isaac collector twin
  run_mujoco_docker.sh      build/run isolated MuJoCo twin (.3 on internal net)
  sim_console_docker.sh     backend-aware isolated web console (.2)
  pickplace_demo.py         scripted pick-and-place (MuJoCo + real movLA planner)
  sync_urdf_snapshot.py     refresh assets/marvin_urdf/ from tianji_base
  gripper_loop_demo.py      floating grasp cubes + open/close loop (Isaac)
test/
  test_gripper.py           17-check Isaac gripper verification (~4 min headless)
  test_twin_with_sdk.py     twin validation via the real vendor SDK (10 checks)
  test_twin_offline.py      same, against fake physics — no sim required
assets/                     robot USD + gripper payloads (keep paths together)
  marvin_urdf/              vendored URDF+mesh snapshot for the MuJoCo backend
docker/mujoco/Dockerfile    portable MuJoCo runtime image (no base-repo mount)
outputs/                    test reports and screenshots (gitignored)
_archive/                   parked experiments, gitignored — not referenced
.venv-mj/                   MuJoCo backend venv (gitignored)
```

## Troubleshooting

| symptom | cause / fix |
|---|---|
| `cannot bind UDP :4729` | another twin is running: `pgrep -af run_digital_twin` |
| docker sim console 连接失败 at the assigned Isaac `.1` address | host Isaac twin not running (`pgrep -af run_digital_twin`); source the profile, start the twin, and retry. If an **old deployed image** reports 端口占用, restart/upgrade that Console |
| docker sim console 连接失败 at the assigned MuJoCo `.3` address | isolated MuJoCo twin not running: source the profile and run `scripts/run_mujoco_docker.sh --gui --detach` |
| current Console reports 端口占用 after release | unexpected with the current lifecycle fix; inspect for another SDK process on :4730. Restart is only the fallback for an old deployed image |
| console connected but frozen | its twin died; start a twin, then click any mode button (rule 3) |
| `marvin_web` says 8000 已被占用 | an instance is already running: `ss -tlnp \| grep 8000` |
| recorder says Isaac cameras are unavailable | collection requires `--backend isaac` with camera mode `isaac`; start the Isaac twin without `--no-camera-server`, then check `http://127.0.0.1:${TIANJI_ISAAC_CAMERA_PORT:-8765}/v1/health` |
| the assigned bridge camera port listens after Isaac exits | current launchers retire the proxy automatically (watchdog + Isaac EXIT cleanup). For a legacy orphan, source your user profile, then run `scripts/sim_console_docker.sh --stop-camera-proxy` |
| MuJoCo console waits for port 8765 | it was started in the wrong mode; use `scripts/sim_console_docker.sh --stop`, then `scripts/sim_console_docker.sh --backend mujoco` |
| MuJoCo `--gui` cannot open display | use the local X11/XWayland desktop with `DISPLAY` and, when needed, `XAUTHORITY`; confirm NVIDIA runtime access. Use headless only for an intentionally non-visible batch job |
| Browser reports WebGL unavailable | rendering is in host Chrome, not the Web container; run `../tianji_base/scripts/open_web_gpu.sh http://ASSIGNED-.2-IP:8000` and verify `chrome://gpu` says hardware accelerated |
| MuJoCo model fails to load meshes | `assets/marvin_urdf/` incomplete — rerun `scripts/sync_urdf_snapshot.py` |
| sim model out of date vs tianji_base | that's by design (frozen snapshot); `sync_urdf_snapshot.py` to pull, or `--urdf` for the live copy |
| Isaac first run stalls | downloading the Robotiq asset from S3 — needs network once |
