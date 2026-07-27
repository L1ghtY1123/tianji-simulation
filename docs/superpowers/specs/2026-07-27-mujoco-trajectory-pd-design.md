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

## 50 Hz Point Playback Versus Low-level Control

cuRobo already resamples its native trajectory into joint positions at 50 Hz.
Those samples remain the only points packed into `CPointSet` and sent through
`RunPlnCart`.

The official controller header states that planned motion executes points at
50 Hz, and the official demos describe the controller as executing one
planned point every 20 ms. `CPointSet` contains only ordered joint vectors, so
this timing is an execution convention rather than a timestamp stored in each
point.

The public SDK does not explicitly state the real robot's low-level servo
frequency. A 1000 Hz kinematics base frequency and 1 kHz internal data capture
are evidence for using 1 kHz as the provisional simulation default, but they
are not proof of the motor servo period. The MuJoCo control frequency is
therefore configurable and must not be presented as a confirmed real-robot
parameter.

The known timing contract is modeled directly:

```text
every 20 ms:
    q_d = q[k]
    q_dot_d = derivative of the 50 Hz point sequence at k

every low-level control step:
    hold q_d and q_dot_d until the next 50 Hz point
```

There is no additional position interpolation by default. A future high-rate
capture of the real robot's `FB_Joint_Cmd` may justify adding a selectable
internal interpolation mode, but the initial implementation does not assume
one.

## Architecture

### Virtual controller

`marvin/twin/controller.py` remains responsible for trajectory time. It will:

- keep the original 50 Hz points unchanged;
- advance `q_d` exactly once per 20 ms trajectory interval;
- compute `q_dot_d` from adjacent 50 Hz points and hold it with `q_d`;
- publish both values to the physics mailbox;
- set `FB_Joint_Cmd` to the currently active original trajectory point;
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

The MuJoCo physics and PD-control timestep is configurable. It defaults to
1 ms (1 kHz) because that best matches the available SDK evidence, while
remaining explicitly provisional. At each physics step, each arm computes:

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

## Startup Stiffness Invariant

Direct-torque arm actuators do not provide an implicit position hold. A fresh
MuJoCo runtime must therefore latch both arms' current `qpos` as `q_d` before
the first physics step, set `q_dot_d` to zero, and evaluate the same standard
PD law on every physics step even when the mailbox has no joint target yet.

The latched target is replaced independently for each arm when its first
static command or 50 Hz trajectory reference arrives. This startup behavior
does not create trajectory points, alter `CPointSet`, interpolate between
points, change `FB_Joint_Cmd`, or add gravity compensation. Its only purpose
is to ensure that “no command received yet” means “hold the actual startup
pose with stiffness,” never “apply zero arm torque.”

## Parameter Tuning

Tuning uses deterministic replay of a smooth 50 Hz seven-joint trajectory at
the configured MuJoCo timestep, initially 1 kHz. It reports:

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

- exact 20 ms point advancement;
- zero-order-hold desired position between point updates;
- desired velocity derived from adjacent 50 Hz points;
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

- the real low-level servo frequency;
- whether the real controller internally interpolates between 50 Hz points;
- per-joint delay and bandwidth;
- effective damping;
- steady gravity error;
- torque or velocity limiting behavior.

Those observations can then select the reconstruction mode and tune the
MuJoCo gains without changing cuRobo or the execution API.
