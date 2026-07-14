# Controllers and the RobotState (mobile robot control example)

Source: https://docs.isaacsim.omniverse.nvidia.com/6.0.1/motion_generation/mobile_robot_control_example.html
Runnable example:
`./python.sh standalone_examples/api/isaacsim.robot_motion.experimental.motion_generation/mobile_robot_control_example.py [--noise] [--filter]`
Robot: Jetbot (differential drive, wheels `left_wheel_joint` / `right_wheel_joint`).

## Core mental model

- A **control space** is an ordered name list (joints, links, or sites) that all
  controllers agree on. Joint space typically = `Articulation.dof_names`.
- **`mg.RobotState`** is the unified state container with four optional parts:
  `joints` (JointState), `sites` / `links` (SpatialState), `root` (RootState).
  Constructors: `mg.JointState.from_name(robot_joint_space=..., positions=(names, wp.array), velocities=..., efforts=...)`,
  `mg.SpatialState.from_name(...)` (needs link/site space), `mg.RootState(linear_velocity=wp.array, angular_velocity=wp.array)`.
- **`combine_robot_states(a, b)`** merges two RobotStates; returns `None` on
  conflicts (same property defined twice, or mismatched control spaces).
- **`mg.BaseController`** interface — implement two methods:
  - `reset(estimated_state, setpoint_state, t, **kwargs) -> bool` (called once)
  - `forward(estimated_state, setpoint_state, t, **kwargs) -> Optional[RobotState]`
- Composition: `mg.SequentialController([c1, c2])` (output of c1 becomes c2's
  setpoint), `mg.ParallelController` (merge outputs), `mg.ControllerContainer`
  (runtime switching). `mg.TrajectoryFollower` exists for trajectory tracking.
- Arrays are **warp** (`wp.array`, `wp.clone`, `wp.from_numpy(..., dtype=wp.float32)`),
  not numpy; call `.numpy()` to read.

## Read robot state → RobotState

```python
def get_estimated_state_from_robot(robot: Articulation, robot_joint_space: list[str]) -> mg.RobotState:
    return mg.RobotState(
        joints=mg.JointState.from_name(
            robot_joint_space=robot_joint_space,
            positions=(robot_joint_space, robot.get_dof_positions()),
            velocities=(robot_joint_space, robot.get_dof_velocities()),
            efforts=(robot_joint_space, robot.get_dof_efforts()),
        )
    )
```

## Command a base velocity (setpoint as RootState)

```python
setpoint_state = mg.RobotState(root=mg.RootState(
    linear_velocity=wp.array([v_lin, 0.0, 0.0]),
    angular_velocity=wp.array([0.0, 0.0, v_ang]),
))
```

## Differential drive controller (essence)

Kinematics: `w_L = (2V - w*b) / (2r)`, `w_R = (2V + w*b) / (2r)`
(Jetbot: wheel_radius r=0.03, wheel_base b=0.1125.)

```python
class DifferentialDriveController(mg.BaseController):
    def forward(self, estimated_state, setpoint_state, t, **kwargs):
        if setpoint_state is None or setpoint_state.root is None:
            return None                        # no command -> do nothing
        v = setpoint_state.root.linear_velocity.numpy()[0]
        w = setpoint_state.root.angular_velocity.numpy()[2]
        wl = (2*v - w*self.wheel_base) / (2*self.wheel_radius)
        wr = (2*v + w*self.wheel_base) / (2*self.wheel_radius)
        return mg.RobotState(joints=mg.JointState.from_name(
            robot_joint_space=self.robot_joint_space,
            velocities=(["left_wheel_joint", "right_wheel_joint"], wp.array([wl, wr])),
        ))
```

A `LowPassFilterController` (alpha=0.01, `filtered = a*input + (1-a)*filtered`,
state seeded in `reset` via `wp.clone(estimated_state.joints.data_array)`) is
chained after it with `mg.SequentialController([diff, filt])` to smooth noisy
commands. JointState internals: `.data_array` / `.valid_array`.

## Apply a desired RobotState to the articulation

```python
def apply_desired_state_to_robot(robot, desired_state):
    js = desired_state.joints
    if js is None: return
    if js.positions is not None:
        robot.set_dof_position_targets(js.positions, dof_indices=js.position_indices)
    if js.velocities is not None:
        robot.set_dof_velocity_targets(js.velocities, dof_indices=js.velocity_indices)
    if js.efforts is not None:
        robot.set_dof_efforts(js.efforts, dof_indices=js.effort_indices)
```

## Control loop skeleton

```python
timeline = omni.timeline.get_timeline_interface(); timeline.play(); simulation_app.update()
est = get_estimated_state_from_robot(robot, space)
if not controller.reset(est, None, 0.0): return
dt = SimulationManager.get_physics_dt()
for step in range(int(duration / dt)):
    simulation_app.update()
    t += dt
    est = get_estimated_state_from_robot(robot, space)
    desired = controller.forward(est, make_setpoint(t), t)
    if desired is not None:
        apply_desired_state_to_robot(robot, desired)
timeline.pause()
```

Note this loop uses `simulation_app.update()` + `omni.timeline` (experimental-API
style) and the newer `Articulation.get_dof_positions()` /
`set_dof_position_targets()` API — NOT the classic
`isaacsim.core.prims.SingleArticulation.get_joint_positions()` API used
elsewhere in this workspace. Don't mix the two call styles on one object.
