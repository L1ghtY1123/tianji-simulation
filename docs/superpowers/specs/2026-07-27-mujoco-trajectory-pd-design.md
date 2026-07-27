# MuJoCo Trajectory PD Controller Design

## Problem

The virtual controller currently forwards one 50 Hz trajectory point as
`FB_Joint_Cmd`, while the MuJoCo bridge feeds that position directly to a
built-in position servo:

```text
tau = Kp * (q_cmd - q) - Kd * q_dot
```

The derivative term has no desired-velocity input. With the current
`Kp = 4000` and `Kd = 400`, the velocity-dependent error behaves approximately
like a 100 ms lag. The captured Plot run showed 80--136 ms of lag, 3.7933
degrees peak joint error, and 1.0736 degrees RMS error.

## Goals

- Implement the requested joint-space trajectory controller:

  ```text
  tau = Kp * (q_d - q) + Kd * (q_dot_d - q_dot)
  ```

- Preserve the existing 50 Hz `N x 7` trajectory, `CPointSet`, `RunPlnCart`,
  SDK wire structures, units, and point ordering.
- Make `FB_Joint_Cmd` report the actual desired position `q_d` used by the
  simulated controller.
- Tune independent gains for all seven arm joints.
- Keep the Isaac Sim backend operational.
- Verify tracking with automated tests and a repeatable MuJoCo trajectory
  replay.

## Non-goals

- Do not change cuRobo or MOVLA planning.
- Do not add integral control, gravity compensation, inverse dynamics, or
  learned control.
- Do not claim that MuJoCo matches the real robot until the real controller's
  reference reconstruction, gains, torque limits, and delays are measured.
- Do not change the gripper controller.

## 50 Hz Sampling Versus Controller Reference Reconstruction

cuRobo already resamples its native trajectory into joint positions at 50 Hz.
Those samples remain the only points packed into `CPointSet` and sent through
`RunPlnCart`.

MuJoCo runs at 500 Hz, so ten control cycles occur between adjacent 50 Hz
samples. A standard trajectory PD controller requires a consistent desired
position and velocity during those cycles. The virtual controller therefore
reconstructs a reference between adjacent trajectory knots:

```text
alpha = (t - t_k) / 0.02
q_d = (1 - alpha) * q[k] + alpha * q[k + 1]
q_dot_d = (q[k + 1] - q[k]) / 0.02
```

This does not replan or resample the `CPointSet`. At every 20 ms knot,
`q_d` equals the original trajectory point exactly.

Because the proprietary real controller's internal behavior is not visible in
the SDK source, reference reconstruction is configurable:

- `linear` is the default and is used for standard trajectory PD.
- `zoh` holds each original point for 20 ms and supplies zero desired velocity.

The same 50 Hz `CPointSet` is used in both modes. A future high-rate capture of
the real robot's `FB_Joint_Cmd` can select the matching mode without changing
the planner or wire protocol.

## Architecture

### Virtual controller

`marvin/twin/controller.py` remains responsible for trajectory time. It will:

- keep the original 50 Hz points unchanged;
- reconstruct `q_d` and `q_dot_d` at the controller loop rate;
- publish both values to the physics mailbox;
- set `FB_Joint_Cmd` to the reconstructed `q_d`;
- use zero desired velocity for direct static position commands and after the
  final trajectory point.

The first trajectory point is applied immediately when playback starts. The
last point is held with zero desired velocity after playback completes.

### Physics mailbox

`marvin/twin/mailbox.py` will carry desired position and desired velocity as
separate seven-element degree vectors per arm. Reads and writes remain locked
and copy their arrays.

The MuJoCo bridge consumes both vectors. The Isaac bridge consumes desired
position and ignores desired velocity because its existing articulation
controller owns the low-level control law.

### MuJoCo actuators and control loop

Arm actuators in `marvin/twin/mujoco_bridge.py` become direct torque motors.
Gripper actuators remain position servos.

At each 500 Hz physics step, each arm computes:

```text
position_error_rad = q_d_rad - q_rad
velocity_error_rad_s = q_dot_d_rad_s - q_dot_rad_s
tau = Kp * position_error_rad + Kd * velocity_error_rad_s
tau = clip(tau, -torque_limit, torque_limit)
```

The gains and limits are seven-element arrays in joint-side SI units:

- `Kp`: N m/rad
- `Kd`: N m s/rad
- torque limit: N m

The implementation records no fake feedback: `FB_Joint_Pos` continues to come
from MuJoCo `qpos`.

## Parameter Tuning

Tuning uses deterministic replay of a smooth 50 Hz seven-joint trajectory at
the 500 Hz MuJoCo timestep. It reports:

- maximum absolute joint error;
- RMS joint error;
- final joint error;
- overshoot;
- percentage of steps at the torque limit.

Each joint is tuned independently. Initial gains are derived from the model's
joint-space inertia and then adjusted using repeated replay. A candidate is
accepted only if it is stable and improves the previous metrics.

Default acceptance targets are:

- movement peak error at most 0.5 degrees;
- movement RMS error at most 0.2 degrees;
- final error at most 0.1 degrees;
- no sustained torque saturation longer than 20 ms;
- no growing oscillation.

If the exact pure-PD law cannot reach a target because of gravity load or
torque limits, the measured limitation is reported rather than hidden.

## Validation

Unit tests will cover:

- linear reconstruction at trajectory knots and between knots;
- zero-order-hold reconstruction;
- desired velocity sign and units;
- final-point hold with zero desired velocity;
- mailbox copy and thread-safety behavior;
- the exact PD torque equation and torque clipping;
- arm torque actuators and unchanged gripper position actuators.

Integration checks will cover:

- the existing offline virtual-controller protocol tests;
- the existing SDK test suite;
- a MuJoCo replay that evaluates the tracking acceptance metrics;
- `FB_Joint_Cmd` matching the reference actually consumed by the PD controller;
- `FB_Joint_Pos` remaining the unmodified MuJoCo state.

## Real-robot Correspondence

The deployable planner output remains the same 50 Hz `N x 7` array. No
simulation-only velocity or acceleration field is added to `CPointSet`.
Desired velocity exists only inside the simulated low-level controller and is
derived from adjacent position samples.

Exact dynamic correspondence requires a separate real-robot identification
run. A high-rate recording of real `FB_Joint_Cmd`, `FB_Joint_Pos`, and
`FB_Joint_Vel` during a safe trajectory can determine:

- whether the real controller uses linear reconstruction or zero-order hold;
- per-joint delay and bandwidth;
- effective damping;
- steady gravity error;
- torque or velocity limiting behavior.

Those observations can then select the reconstruction mode and tune the
MuJoCo gains without changing cuRobo or the execution API.
