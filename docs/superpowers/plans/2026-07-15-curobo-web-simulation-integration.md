# cuRobo Web Simulation Integration Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Let the latest Marvin Web console select MOVLA or cuRobo for formal Cartesian planning while the MuJoCo twin hosts the cuRobo planner and continues executing the same 50 Hz Marvin trajectory protocol.

**Architecture:** `tianji-simulation` starts a host-side JSON/HTTP planner service in the cuRobo environment. `marvin_web.py` keeps the existing MOVLA branch and, when cuRobo is selected, calls the service for `N x 7` degree waypoints, packs them into a process-local `CPointSet`, and uses the unchanged `robot.run_pln_cart()` path. Web and simulation share the RAG100 URDF; the cuRobo YAML is regenerated from that exact file.

**Tech Stack:** Python 3.10, cuRobo, Torch/CUDA, Flask, Python `http.server`/`urllib`, MuJoCo, pytest, JavaScript/HTML.

## Global Constraints

- Source URDF SHA256 must be `a260658c176c458f54ae4545d037442345e22da2f73fa772cc787110ef75afc7`.
- Keep one combined dual-arm YAML and derive A/B single-arm configs in memory.
- The planner selector affects only `/api/planning/cart`; Tracker live IK and XYZ jog keep their current path.
- Default planner is MOVLA; cuRobo failures never fall back to MOVLA.
- Cross-process responses contain only `points_deg`; `pset` is created inside the Web process.
- cuRobo output is `N x 7`, degrees, at 50 Hz, with at least six points.
- Fixed table slab and legs are cuRobo obstacles; dynamic cubes are excluded in this first phase.
- Every changed business-code block is wrapped in full-line `==================== SDK_CUROBO` comments, using `#` for Python/shell, `//` for JavaScript, and `<!-- -->` for HTML.
- Preserve the Docker internal network that prevents the simulation console from reaching the real robot.

---

### Task 1: Regenerate and validate the RAG100 collision model

**Files:**
- Modify: `/home/cgy/projects/tianji_base/SDK_curobo/build_dual_robot_model.py`
- Modify: `/home/cgy/projects/tianji_base/SDK_curobo/robot_config/marvin_gui_dual.yml`
- Modify: `/home/cgy/projects/tianji_base/SDK_curobo/tests/test_build_dual_robot_model.py`

**Interfaces:**
- Consumes: `/home/cgy/projects/tianji_base/grippers/marvin_with_grippers.urdf`
- Produces: one combined YAML whose source hash matches the RAG100 URDF and whose tool frames are `TCP_Link_L`, `TCP_Link_R`.

- [ ] **Step 1: Add failing model-source tests**

Assert the generator exposes `rag100_050`, does not require the Robotiq package, and the committed YAML source hash equals the current URDF hash.

- [ ] **Step 2: Run the focused tests and verify failure**

Run:

```bash
cd /home/cgy/projects/tianji_base
/home/cgy/miniforge3/envs/curobo-mujoco/bin/python -m pytest \
  SDK_curobo/tests/test_build_dual_robot_model.py -q
```

Expected: failure mentioning the old Robotiq package/hash.

- [ ] **Step 3: Update the official RobotBuilder asset map**

Replace the Robotiq package entry with:

```python
"rag100_050": PROJECT_ROOT / "grippers" / "rag100_050",
```

Keep the base/stand package and existing RobotBuilder fitting, collision-matrix validation, seed, and retry behavior.

- [ ] **Step 4: Regenerate the YAML**

Run:

```bash
cd /home/cgy/projects/tianji_base
/home/cgy/miniforge3/envs/curobo-mujoco/bin/python -m SDK_curobo.build_dual_robot_model
```

Expected: selected protrusion weight is printed and `marvin_gui_dual.yml` contains RAG100 links and source hash `a260658c...`.

- [ ] **Step 5: Run model and known-pose tests**

Run both build tests and planner config tests; expect A/B seven joints, one tool frame per arm, no invalid known start, and no Robotiq links.

### Task 2: Separate pure points planning from local CPointSet packing

**Files:**
- Modify: `/home/cgy/projects/tianji_base/SDK_curobo/curobo_marvin_planner.py`
- Modify: `/home/cgy/projects/tianji_base/SDK_curobo/__init__.py`
- Create: `/home/cgy/projects/tianji_base/SDK_curobo/curobo_service_client.py`
- Modify: `/home/cgy/projects/tianji_base/SDK_curobo/tests/test_curobo_marvin_planner.py`
- Create: `/home/cgy/projects/tianji_base/SDK_curobo/tests/test_curobo_service_client.py`

**Interfaces:**
- Produces: `plan_xyzabc_points(...) -> list[list[float]]` and `CuroboPlannerClient.plan_xyzabc(...) -> (pts, pset)`.
- Consumes: service `POST /plan` response `{ok, points_deg, dt_s}`.

- [ ] **Step 1: Add failing tests for the pure planning API**

Test that `plan_xyzabc_points()` returns the retimed degree array without calling `MarvinPointSetAdapter.pack()`, while existing `plan_xyzabc()` still packs and returns `(pts, pset)`.

- [ ] **Step 2: Extract the pure API**

Implement:

```python
def plan_xyzabc_points(
    self, end_xyzabc, ref_joints, world_from_arm_base,
    vel, acc, freq_hz=50, *, max_attempts=5,
) -> List[List[float]]:
    ...
```

and an internal `plan_pose_points(...)`. Existing public methods call the pure method then `self._point_sets.pack(points)`.

- [ ] **Step 3: Add failing HTTP client tests**

Use a fake `urlopen` response and fake `kine` to assert request units, A/B, timeout behavior, validation of `N x 7`, and local point-set packing. Verify service errors raise `RuntimeError` and never call MOVLA.

- [ ] **Step 4: Implement the Web-safe client**

`CuroboPlannerClient` uses only stdlib HTTP plus the existing `MarvinPointSetAdapter`; importing it in the slim Web container must not import Torch or cuRobo.

### Task 3: Add the host cuRobo scene and planner service

**Files:**
- Modify: `/home/cgy/projects/tianji-simulation/marvin/scenes.py`
- Create: `/home/cgy/projects/tianji-simulation/marvin/curobo_scene.py`
- Create: `/home/cgy/projects/tianji-simulation/marvin/curobo_service.py`
- Create: `/home/cgy/projects/tianji-simulation/scripts/run_curobo_planner_service.py`
- Create: `/home/cgy/projects/tianji-simulation/test/test_curobo_scene.py`
- Create: `/home/cgy/projects/tianji-simulation/test/test_curobo_service.py`

**Interfaces:**
- Produces: `build_curobo_scene_model(scene_name) -> dict`, `PlannerRegistry.plan(payload) -> dict`, HTTP `GET /health`, HTTP `POST /plan`.
- Consumes: `SDK_curobo.CuroboMarvinPlanner.plan_xyzabc_points()`.

- [ ] **Step 1: Add failing scene conversion tests**

For `pickplace`, assert five table cuboids use full dimensions and `[x,y,z,w,x,y,z]` poses. Assert cube names are absent. For `none`, assert no table cuboids.

- [ ] **Step 2: Implement neutral scene export and cuRobo conversion**

Expose a public table-box iterator from `scenes.py`; convert it to:

```python
{"cuboid": {"scene_table_0": {"dims": [...], "pose": [x,y,z,1,0,0,0]}}}
```

- [ ] **Step 3: Add failing registry/service tests**

Inject fake planners and assert A/B caching, request validation, serialization, per-arm locking, structured error stages, source-hash health data, and scene ownership.

- [ ] **Step 4: Implement the planner registry and stdlib HTTP server**

Initialize one `Marvin_Kine` and one `CuroboMarvinPlanner` per arm, pass the shared static scene, and return only JSON-safe points. `/health` reports `ready`, `scene`, `robot_urdf_sha256`, and configured arms.

- [ ] **Step 5: Add the service CLI**

Arguments: `--host`, `--port`, `--scene`, `--tianji-base`. Default Tianji root comes from `TIANJI_BASE_ROOT` or `/home/cgy/projects/tianji_base`.

### Task 4: Wire the service and latest Web into the simulation launcher

**Files:**
- Modify: `/home/cgy/projects/tianji-simulation/scripts/run_digital_twin.py`
- Modify: `/home/cgy/projects/tianji-simulation/scripts/sim_console_docker.sh`
- Modify: `/home/cgy/projects/tianji-simulation/test/test_twin_offline.py`
- Create: `/home/cgy/projects/tianji-simulation/test/test_launch_wiring.py`

**Interfaces:**
- Produces: automatic planner service lifecycle for MuJoCo and `CUROBO_PLANNER_URL` inside the console container.

- [ ] **Step 1: Add failing launcher/script tests**

Parse the scripts and assert the console source is `/home/cgy/projects/tianji_base`, the old `/srv/robotics/...` SDK path is absent, the internal network remains, and the planner URL is injected.

- [ ] **Step 2: Implement service process lifecycle**

For MuJoCo, spawn the service with the same Python interpreter and selected scene before entering the simulation loop. Add `--no-curobo-service`, `--curobo-host`, `--curobo-port`, and `--tianji-base`. Terminate/wait for the child in `finally`; service failure logs an error but does not stop MOVLA simulation.

- [ ] **Step 3: Update the Docker launcher**

Mount `/home/cgy/projects/tianji_base` at the same absolute path, set it as the working directory, preserve the internal Docker network, and export:

```bash
CUROBO_PLANNER_URL=http://172.30.0.1:8010
```

Then run the latest `marvin_web.py` from that mounted directory.

### Task 5: Add the Web backend planner choice and CPointSet lifecycle

**Files:**
- Modify: `/home/cgy/projects/tianji_base/marvin_web.py`
- Modify: `/home/cgy/projects/tianji_base/SDK_curobo/tests/test_web_curobo_integration.py`

**Interfaces:**
- Consumes: request field `planner: "movla" | "curobo"` and `CuroboPlannerClient.plan_xyzabc(...)`.
- Produces: plan records and API responses containing the planner actually used.

- [ ] **Step 1: Add failing AST/unit integration tests**

Assert `pln_cart()` keeps an active MOVLA branch, has a cuRobo client branch, passes `self._T_world_base(arm)`, defaults to MOVLA, stores `planner`, and the cuRobo branch never calls `kk.movLA()`.

- [ ] **Step 2: Add marked imports and client initialization**

Import the lightweight client under a guarded block. The Web must still start when the service is unavailable; only a cuRobo plan request fails.

- [ ] **Step 3: Branch only formal Cartesian planning**

Extend `pln_cart(..., planner="movla")`. Keep the existing MOVLA lines active and visibly marked. In the cuRobo branch, call the service client with `p1`, `start`, timing values, and `self._T_world_base(arm)`.

- [ ] **Step 4: Preserve plan identity and free psets**

Store `planner` and the owning `kine` in cart plans. Destroy temporary/overwritten/cancelled/completed point sets exactly once. Do not change joint-plan execution.

- [ ] **Step 5: Pass the planner field through `/api/planning/cart`**

Validate lowercase values `movla` and `curobo`; unknown values produce `ApiError`.

### Task 6: Add the Web planner selector and complete verification

**Files:**
- Modify: `/home/cgy/projects/tianji_base/web/templates/index.html`
- Modify: `/home/cgy/projects/tianji_base/web/static/app.js`
- Modify: `/home/cgy/projects/tianji_base/web/static/wiki.html`
- Create: `/home/cgy/projects/tianji_base/SDK_curobo/tests/test_web_planner_selector.py`

**Interfaces:**
- Produces: global DOM select `#cart_planner` and request field `planner` for formal Cartesian plans and “plan to Tracker”.

- [ ] **Step 1: Add failing static integration tests**

Assert the selector has values `movla` and `curobo`, defaults to MOVLA, both formal cart request sites include `planner: val("cart_planner")`, and `/api/urdf/tracker` plus XYZ jog do not include it.

- [ ] **Step 2: Add the marked selector and JavaScript request fields**

Place the selector in the planning panel above the two arm cards. Update success text to include the backend returned by the API.

- [ ] **Step 3: Update operator documentation**

Document that live Tracker preview remains vendor IK, cuRobo applies when “①计划” is pressed, cuRobo failure does not fall back, and execution still uses `run_pln_cart()`.

- [ ] **Step 4: Run all static/unit tests**

Run the SDK tests under `curobo-mujoco`, simulation tests under an available Python, JavaScript syntax checking if Node is available, `bash -n` on shell scripts, `py_compile` on changed Python, and `git diff --check` in both repositories.

- [ ] **Step 5: Run available runtime smoke tests**

Start the planner service and query `/health`. If Docker/MuJoCo are available, run the documented twin and console commands and plan one A and one B target; otherwise report the exact unavailable dependency and leave the automated validations passing.
