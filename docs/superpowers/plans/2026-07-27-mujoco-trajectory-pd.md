# MuJoCo Trajectory PD Controller Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Replace the MuJoCo arm position servos with a standard torque PD controller that follows the unchanged 50 Hz `CPointSet` trajectory using a configurable low-level control rate.

**Architecture:** `VirtualMarvinController` remains the authoritative 50 Hz point scheduler and derives one desired joint velocity vector from adjacent points. `PhysicsMailbox` transports desired position and velocity to MuJoCo. The MuJoCo bridge runs direct torque actuators at a configurable timestep, applies `tau = Kp(qd-q) + Kd(qdotd-qdot)`, and retains position control for the grippers.

**Tech Stack:** Python 3.12, NumPy, MuJoCo 3.10, `unittest`, the existing virtual-controller UDP protocol, Docker.

## Global Constraints

- Preserve the 50 Hz `N x 7` sequence, `CPointSet`, `RunPlnCart`, SDK structures, units, and point order.
- Do not add position interpolation between 50 Hz trajectory points.
- Default the provisional MuJoCo control rate to 1000 Hz, but expose it as configuration because the real servo rate is not confirmed.
- Use the exact pure-PD law without gravity compensation, integral action, inverse dynamics, or learned control.
- `FB_Joint_Cmd` must remain the currently active original 50 Hz trajectory point.
- `FB_Joint_Pos` must remain the unmodified MuJoCo `qpos`.
- Use the arm effort limits from the URDF instead of the current synthetic 500 N m limit.
- Keep the Isaac Sim backend and direct static position commands operational.
- Surround every modified Python region with the repository-required `MODIFICATION START` and `MODIFICATION END` markers.

---

### Task 1: Carry a 50 Hz desired velocity through the virtual controller

**Files:**
- Modify: `marvin/twin/controller.py`
- Modify: `marvin/twin/mailbox.py`
- Modify: `marvin/twin/isaac_bridge.py`
- Modify: `test/test_twin_offline.py`
- Create: `test/test_trajectory_reference.py`

**Interfaces:**
- Produces: `trajectory_velocity_deg_s(points, index, sample_dt_s=0.02) -> np.ndarray`
- Produces: `PhysicsMailbox.set_joint_target(arm_idx, pos_deg7, vel_deg_s7=None)`
- Produces: `PhysicsMailbox.consume() -> (positions, velocities, grips)`
- Consumes: original `N x 7` points and a zero-based active point index.

- [ ] **Step 1: Write failing trajectory-velocity tests**

```python
import unittest
import numpy as np

from marvin.twin.controller import trajectory_velocity_deg_s


class TrajectoryVelocityTests(unittest.TestCase):
    def test_uses_forward_difference_at_first_point(self):
        points = [[0.0] * 7, [0.2] * 7, [0.6] * 7]
        actual = trajectory_velocity_deg_s(points, 0)
        np.testing.assert_allclose(actual, [10.0] * 7)

    def test_uses_central_difference_at_interior_point(self):
        points = [[0.0] * 7, [0.2] * 7, [0.6] * 7]
        actual = trajectory_velocity_deg_s(points, 1)
        np.testing.assert_allclose(actual, [15.0] * 7)

    def test_uses_zero_velocity_for_single_point(self):
        actual = trajectory_velocity_deg_s([[2.0] * 7], 0)
        np.testing.assert_allclose(actual, [0.0] * 7)
```

- [ ] **Step 2: Run the new test and verify RED**

Run:

```bash
cd /home/guangyu/projects/tianji-simulation
python3 -m unittest test.test_trajectory_reference -v
```

Expected: import failure because `trajectory_velocity_deg_s` does not exist.

- [ ] **Step 3: Implement the minimal derivative helper**

Implement a validated NumPy helper in `controller.py` that uses forward
difference at point zero, backward difference at the last point, central
difference at interior points, and returns zero for a single-point trajectory.
It must reject non-finite arrays, shapes other than `N x 7`, out-of-range
indices, and non-positive sample periods.

- [ ] **Step 4: Verify the derivative helper GREEN**

Run the same `unittest` command. Expected: all trajectory-reference tests pass.

- [ ] **Step 5: Add failing mailbox-copy tests**

Add tests that set position and velocity arrays, call `consume()`, mutate the
returned arrays, and assert a second `consume()` still returns the original
values. Use literal expected vectors and verify `vel_deg_s7=None` becomes a
zero vector for static commands.

- [ ] **Step 6: Run mailbox tests and verify RED**

Expected: tuple-unpack or signature failure because the mailbox does not carry
desired velocity yet.

- [ ] **Step 7: Extend the mailbox and all existing adapters**

Store `_target_vel_deg_s` beside `_target_deg`. Return copied positions,
velocities, and gripper fractions from `consume()`. Update:

```python
targets, target_velocities, grips = adapter.consume()
```

in both physics bridges. Isaac ignores `target_velocities`. Update
`FakePhysics.set_joint_target` to accept and ignore the optional velocity.

- [ ] **Step 8: Make trajectory playback update only at 50 Hz**

Add `traj_last_idx` to `_ArmState`. During playback:

```python
idx = int(arm.traj_play_idx)
if idx != arm.traj_last_idx:
    velocity = trajectory_velocity_deg_s(arm.traj_points, idx, TRAJ_DT)
    self.physics.set_joint_target(arm_idx, target, velocity)
```

Direct commands, mode entry, stop, and final hold publish zero desired
velocity. `arm.joint_cmd` remains exactly `arm.traj_points[idx]`.

- [ ] **Step 9: Run unit and offline protocol tests**

Run:

```bash
python3 -m unittest test.test_trajectory_reference -v
python3 test/test_twin_offline.py
```

Expected: unit tests pass; the real SDK protocol integration returns exit code
zero.

- [ ] **Step 10: Commit Task 1**

```bash
git add marvin/twin/controller.py marvin/twin/mailbox.py \
  marvin/twin/isaac_bridge.py test/test_twin_offline.py \
  test/test_trajectory_reference.py
git -c user.name=Codex -c user.email=codex@openai.com \
  commit -m "feat(twin): carry 50 Hz trajectory velocity"
```

### Task 2: Replace arm position servos with direct torque PD

**Files:**
- Create: `marvin/twin/pd_control.py`
- Create: `test/test_pd_control.py`
- Modify: `marvin/twin/mujoco_bridge.py`
- Create: `test/test_mujoco_actuators.py`

**Interfaces:**
- Produces: `joint_pd_torque(q_des_rad, qd_des_rad_s, q_rad, qd_rad_s, kp, kd, torque_limit) -> np.ndarray`
- Consumes: seven-element finite vectors in joint-side SI units.
- Produces: direct-torque MuJoCo arm actuators and unchanged position-servo gripper actuators.

- [ ] **Step 1: Write failing pure-PD tests**

```python
import unittest
import numpy as np

from marvin.twin.pd_control import joint_pd_torque


class JointPdTorqueTests(unittest.TestCase):
    def test_applies_position_and_velocity_error(self):
        actual = joint_pd_torque(
            q_des_rad=[0.2] * 7,
            qd_des_rad_s=[0.5] * 7,
            q_rad=[0.1] * 7,
            qd_rad_s=[0.2] * 7,
            kp=[100.0] * 7,
            kd=[10.0] * 7,
            torque_limit=[1000.0] * 7,
        )
        np.testing.assert_allclose(actual, [13.0] * 7)

    def test_clips_each_joint_to_its_own_torque_limit(self):
        actual = joint_pd_torque(
            [1.0] * 7, [0.0] * 7, [0.0] * 7, [0.0] * 7,
            [100.0] * 7, [0.0] * 7, [108, 108, 66, 66, 18, 18, 18],
        )
        np.testing.assert_allclose(actual, [100, 100, 66, 66, 18, 18, 18])
```

- [ ] **Step 2: Verify pure-PD tests RED**

Run:

```bash
python3 -m unittest test.test_pd_control -v
```

Expected: import failure because `pd_control.py` does not exist.

- [ ] **Step 3: Implement and validate the pure-PD function**

Normalize every input to a finite `(7,)` float64 array, require positive
`kp`, non-negative `kd`, and positive torque limits, then compute exactly:

```python
tau = kp * (q_des_rad - q_rad) + kd * (qd_des_rad_s - qd_rad_s)
return np.clip(tau, -torque_limit, torque_limit)
```

- [ ] **Step 4: Verify pure-PD tests GREEN**

Run the same `unittest` command. Expected: all PD tests pass.

- [ ] **Step 5: Write failing MuJoCo actuator tests**

Inside the MuJoCo Docker image, build the real model and assert observable
compiled behavior:

- an arm actuator has unit fixed gain and no position/velocity bias;
- a gripper actuator retains `gain = GRIP_KP`, position bias `-GRIP_KP`, and
  velocity bias `-GRIP_KV`;
- arm force ranges equal the URDF efforts
  `[108, 108, 66, 66, 18, 18, 18]` on each arm.

- [ ] **Step 6: Verify actuator tests RED in Docker**

Run:

```bash
docker run --rm --entrypoint python \
  -v /home/guangyu/projects/tianji-simulation:/home/guangyu/projects/tianji-simulation:ro \
  -w /home/guangyu/projects/tianji-simulation \
  tianji-mujoco-twin:0.1.0-cpu \
  -m unittest test.test_mujoco_actuators -v
```

Expected: assertions fail because all arm actuators are currently position
servos with a synthetic 500 N m force range.

- [ ] **Step 7: Build arm motors and retain gripper servos**

Parse each arm joint's `<limit effort="...">` from the selected URDF. Create
arm actuators with fixed unit gain, no bias, and the parsed symmetric force
range. Continue to build the two gripper position servos exactly as before.

- [ ] **Step 8: Apply the standard PD law in the  MuJoCo loop**

Convert mailbox degrees and degrees/second to radians and radians/second.
Read the matching `qpos` and `qvel`, call `joint_pd_torque`, and write the
resulting N m vector to the arm actuator controls. Gripper control remains a
position target.

- [ ] **Step 9: Run pure and MuJoCo tests GREEN**

Run both commands from Steps 4 and 6. Expected: all tests pass.

- [ ] **Step 10: Commit Task 2**

```bash
git add marvin/twin/pd_control.py marvin/twin/mujoco_bridge.py \
  test/test_pd_control.py test/test_mujoco_actuators.py
git -c user.name=Codex -c user.email=codex@openai.com \
  commit -m "feat(mujoco): apply standard joint trajectory PD"
```

### Task 3: Make the provisional low-level control rate explicit

**Files:**
- Modify: `marvin/twin/mujoco_bridge.py`
- Modify: `scripts/run_digital_twin.py`
- Modify: `test/test_mujoco_actuators.py`

**Interfaces:**
- Produces: `build_marvin_model(..., control_hz=1000.0)`
- Produces: CLI option `--mujoco-control-hz`, positive finite float, default `1000.0`.

- [ ] **Step 1: Add a failing compiled-timestep test**

Build with `control_hz=800.0` and assert:

```python
self.assertAlmostEqual(model.opt.timestep, 0.00125, places=12)
```

Also assert zero, negative, NaN, and infinity raise `ValueError`.

- [ ] **Step 2: Verify timestep test RED in Docker**

Run `python -m unittest test.test_mujoco_actuators -v` using the Task 2 Docker
command. Expected: unexpected keyword argument `control_hz`.

- [ ] **Step 3: Implement model and CLI configuration**

Add `DEFAULT_MUJOCO_CONTROL_HZ = 1000.0`, validate the argument, set
`spec.option.timestep = 1.0 / control_hz`, add the CLI option, and pass it from
`main_mujoco()` into `build_marvin_model`.

- [ ] **Step 4: Verify timestep tests GREEN**

Run the Docker actuator test suite. Expected: all tests pass.

- [ ] **Step 5: Run launcher smoke tests**

Run:

```bash
docker run --rm --entrypoint python \
  -v /home/guangyu/projects/tianji-simulation:/home/guangyu/projects/tianji-simulation:ro \
  -w /home/guangyu/projects/tianji-simulation \
  tianji-mujoco-twin:0.1.0-cpu \
  scripts/run_digital_twin.py --backend mujoco --no-camera-server \
  --no-curobo-service --scene none --duration 0.05 \
  --mujoco-control-hz 1000
```

Expected: the log reports a 1000 Hz MuJoCo loop and exits successfully.

- [ ] **Step 6: Commit Task 3**

```bash
git add marvin/twin/mujoco_bridge.py scripts/run_digital_twin.py \
  test/test_mujoco_actuators.py
git -c user.name=Codex -c user.email=codex@openai.com \
  commit -m "feat(mujoco): expose provisional control rate"
```

### Task 4: Tune per-joint gains with deterministic MuJoCo replay

**Files:**
- Create: `scripts/tune_mujoco_pd.py`
- Create: `test/test_mujoco_pd_tracking.py`
- Modify: `marvin/twin/mujoco_bridge.py`

**Interfaces:**
- Produces: `replay(model, act_ids, points_deg, kp, kd) -> metrics`
- Produces metrics: `peak_error_deg`, `rms_error_deg`,
  `final_error_deg`, `max_saturation_run_s`, and `stable`.
- Consumes a smooth 50 Hz `N x 7` reference and the production torque limits.

- [ ] **Step 1: Write a failing deterministic tracking test**

Create a 2-second 50 Hz quintic trajectory from:

```python
start = [0, 0, 0, 0, 0, 0, 0]
stop = [10, -12, 8, -10, 6, -5, 4]
smoothstep = 10*s**3 - 15*s**4 + 6*s**5
```

Replay it without wall-clock sleeps, using one 50 Hz desired point and its
finite-difference desired velocity for each group of MuJoCo control steps.
Assert stable finite state and report metrics. Initially assert the agreed
targets: peak `<= 0.5` degrees, RMS `<= 0.2` degrees, final `<= 0.1` degrees,
and no torque-limit run longer than 0.02 seconds.

- [ ] **Step 2: Verify tracking test RED**

Run in the MuJoCo image:

```bash
docker run --rm --entrypoint python \
  -v /home/guangyu/projects/tianji-simulation:/home/guangyu/projects/tianji-simulation:ro \
  -w /home/guangyu/projects/tianji-simulation \
  tianji-mujoco-twin:0.1.0-cpu \
  -m unittest test.test_mujoco_pd_tracking -v
```

Expected: failure because no replay implementation or tuned gain arrays exist.

- [ ] **Step 3: Implement the replay and tuning search**

Use the real robot model with `scene="none"` and 1000 Hz control. Set the
initial `qpos` to the first reference point and call `mj_forward`. Evaluate a
finite grid of natural frequencies `[10, 15, 20, 30, 40, 60]` rad/s and
damping ratios `[0.7, 0.9, 1.0, 1.2]`. Derive per-joint candidates from the
joint-space mass diagonal:

```text
Kp_i = inertia_i * natural_frequency^2
Kd_i = max(0, 2 * damping_ratio * inertia_i * natural_frequency
              - passive_joint_damping_i)
```

Reject unstable or non-finite candidates and rank the rest by acceptance
violations, saturation duration, peak error, then RMS error. Print the chosen
seven-element gain arrays and metrics.

- [ ] **Step 4: Run the tuner and install the measured gains**

Run:

```bash
docker run --rm --entrypoint python \
  -v /home/guangyu/projects/tianji-simulation:/home/guangyu/projects/tianji-simulation \
  -w /home/guangyu/projects/tianji-simulation \
  tianji-mujoco-twin:0.1.0-cpu scripts/tune_mujoco_pd.py
```

Copy the printed finite gain arrays into `ARM_KP` and `ARM_KD`. Do not change
the URDF torque limits to make a candidate pass.

- [ ] **Step 5: Verify the tracking test GREEN or record the pure-PD limit**

Re-run the Task 4 test. If all agreed thresholds pass, retain them. If pure PD
cannot pass because gravity creates a final offset or physical effort limits
create a peak error, retain the best stable measured gains and change no
assertion to hide the result; report the unmet metric explicitly.

- [ ] **Step 6: Run the full regression set**

Run:

```bash
python3 -m unittest test.test_trajectory_reference test.test_pd_control -v
python3 test/test_twin_offline.py
```

Then run all MuJoCo-specific `unittest` modules in the Docker image.

- [ ] **Step 7: Commit Task 4**

```bash
git add scripts/tune_mujoco_pd.py test/test_mujoco_pd_tracking.py \
  marvin/twin/mujoco_bridge.py
git -c user.name=Codex -c user.email=codex@openai.com \
  commit -m "test(mujoco): tune trajectory PD tracking"
```

### Task 5: Validate through the real SDK and Web Plot

**Files:**
- Modify only if a failing regression exposes a production defect covered by a new failing test.

**Interfaces:**
- Consumes: the unmodified `RunPlnCart` API and Web Plot data.
- Verifies: 50 Hz command identity, PD tracking error, timing, and saturation.

- [ ] **Step 1: Start the isolated MuJoCo twin at 1000 Hz**

Run the existing user-scoped launcher with live source and the configured
control rate:

```bash
cd /home/guangyu/projects/tianji-simulation
TIANJI_MUJOCO_CONTAINER=marvin-mujoco-twin-guangyu \
scripts/run_mujoco_docker.sh --headless --scene pickplace --detach -- \
  --mujoco-control-hz 1000
```

- [ ] **Step 2: Run the existing real-SDK integration**

From the paired simulation console, execute a safe `RunPlnCart` trajectory and
capture Plot data. Confirm:

- every sampled `FB_Joint_Cmd` matches an original 50 Hz command point within
  float32/SDK rounding;
- point transitions occur at 20 ms in the controller, independent of the
  low-level PD rate;
- `FB_Joint_Pos` peak and RMS errors use measured values, not visual judgment;
- no NaN, divergence, growing oscillation, or sustained saturation occurs.

- [ ] **Step 3: Re-run a cuRobo-generated 50 Hz trajectory**

Use the existing Web cuRobo route and `RunPlnCart`, then query
`/api/trajectory/plot`. Compute same-time `FB_Joint_Pos - FB_Joint_Cmd`
metrics and compare them with the pre-change 3.7933 degree peak and 1.0736
degree RMS measurements.

- [ ] **Step 4: Inspect the final diff and repository state**

Run:

```bash
git diff HEAD~4 --check
git status --short
```

Confirm there are no unrelated changes and every modified production/test
region has the required markers.

- [ ] **Step 5: Record final evidence**

Report all commands, pass/fail counts, chosen per-joint gains, torque limits,
actual control rate, before/after Plot metrics, and any pure-PD acceptance
limit that remains.

### Task 6: Hold the startup pose before the first command

**Files:**
- Modify: `marvin/twin/mujoco_bridge.py`
- Create: `test/test_mujoco_startup_hold.py`

**Interfaces:**
- Consumes: the initial MuJoCo `qpos` after `mj_forward`.
- Produces: a persistent seven-joint desired position and desired velocity
  for each arm, initialized from actual startup position and zero velocity.
- Preserves: mailbox commands replace the corresponding arm's held reference;
  the 50 Hz trajectory and `FB_Joint_Cmd` semantics remain unchanged.

- [ ] **Step 1: Write a failing no-command stiffness regression**

Run the real MuJoCo loop for 1.0 second with a fresh `PhysicsMailbox` and no
joint command. Record every published arm state and assert each arm remains
within 0.5 degrees of its startup pose. This test catches the production bug
where a direct-torque actuator receives zero torque until the first mailbox
target and falls under gravity.

- [ ] **Step 2: Run the regression and verify RED**

Run:

```bash
docker run --rm --entrypoint python \
  -v /home/guangyu/projects/tianji-simulation:/home/guangyu/projects/tianji-simulation:ro \
  -w /home/guangyu/projects/tianji-simulation \
  tianji-mujoco-twin:0.1.0-cpu \
  -m unittest test.test_mujoco_startup_hold -v
```

Expected: the maximum no-command startup drift exceeds 0.5 degrees because
the arm controls remain zero.

- [ ] **Step 3: Implement the minimal startup hold**

Immediately after `mj_forward`, copy both arms' actual joint positions into
persistent desired-position arrays and initialize persistent desired
velocities to zero. On every physics step, replace an arm's persistent
reference only when the mailbox provides a target, then always call
`joint_pd_torque` for both arms using the persistent references.

- [ ] **Step 4: Verify GREEN and run the MuJoCo regression set**

Re-run the new test, then run:

```bash
python -m unittest \
  test.test_trajectory_reference \
  test.test_pd_control \
  test.test_mujoco_actuators \
  test.test_mujoco_pd_tracking \
  test.test_mujoco_startup_hold \
  test.test_pickplace_pd_driver -v
```

Expected: the startup-hold regression and all existing trajectory, actuator,
PD, and pick/place tests pass.

- [ ] **Step 5: Restart the user-scoped twin and verify its startup**

Restart `marvin-mujoco-twin-guangyu` with the live repository mounted at
1000 Hz, then restart `marvin-web-sim-guangyu`. Confirm the twin stays running,
the log reports the 1000 Hz real-time loop, and a fresh no-command runtime
passes the same startup drift bound.

- [ ] **Step 6: Commit Task 6**

```bash
git add docs/superpowers/specs/2026-07-27-mujoco-trajectory-pd-design.md \
  docs/superpowers/plans/2026-07-27-mujoco-trajectory-pd.md \
  marvin/twin/mujoco_bridge.py test/test_mujoco_startup_hold.py
git -c user.name=Codex -c user.email=codex@openai.com \
  commit -m "fix(mujoco): hold startup pose before commands"
```
