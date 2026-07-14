# Trajectory Planning and Execution

Source: https://docs.isaacsim.omniverse.nvidia.com/6.0.1/motion_generation/trajectory_planning.html
Runnable: `./python.sh standalone_examples/api/isaacsim.robot_motion.experimental.motion_generation/trajectory_example.py [--linear]`
Robot: Franka Panda (7 DOF).

## Trajectory interface (duck-typed — anything with these two members works)

- `duration -> float` (read-only property, seconds)
- `get_target_state(time: float) -> Optional[mg.RobotState]` — `None` when out of
  bounds; that is the normal end-of-trajectory signal, not an error.

## Waypoints → time-optimal trajectory (trapezoidal velocity profile)

```python
waypoints = np.array([
    [0.0, -1.3, 0.0, -2.87, 0.0, 2.0, 0.75],   # home
    [0.5, -0.8, 0.5, -2.0, 0.5, 1.5, 1.0],
    [-0.5, -0.8, -0.5, -2.0, -0.5, 1.5, 0.5],
    [0.0, -1.3, 0.0, -2.87, 0.0, 2.0, 0.75],
], dtype=np.float32)
path = mg.Path(waypoints)          # also: get_waypoints(), get_waypoints_count()
trajectory = path.to_minimal_time_joint_trajectory(
    max_velocities=np.array([1.0]*7),      # rad/s
    max_accelerations=np.array([0.5]*7),   # rad/s^2
    robot_joint_space=robot_joint_space,   # full dof-name list
    active_joints=arm_joints)              # subset == waypoint columns
```

## Custom trajectory (LinearTrajectory pattern)

Implement `duration` + `get_target_state`; interpolate and return:

```python
alpha = np.clip(segment_time / self._time_per_segment, 0.0, 1.0)
target = wp0 + alpha * (wp1 - wp0)
return mg.RobotState(joints=mg.JointState.from_name(
    robot_joint_space=self._robot_joint_space,
    positions=(self._active_joints, wp.from_numpy(target))))
```

## Executing with TrajectoryFollower (a BaseController)

```python
follower = mg.TrajectoryFollower()
follower.set_trajectory(trajectory)                 # has_trajectory() -> bool
if not follower.reset(estimated_state, None, sim_time):
    raise RuntimeError("follower reset failed")
dt = SimulationManager.get_physics_dt()
for step in range(int((trajectory.duration + 1.0) / dt)):
    simulation_app.update(); sim_time += dt
    estimated_state = get_estimated_state_from_robot(robot, robot_joint_space)
    desired = follower.forward(estimated_state, None, sim_time)
    if desired is None:
        break                                        # trajectory finished
    apply_desired_state_to_robot(robot, desired)
omni.timeline.get_timeline_interface().pause()
```

## Gotchas

- Trajectories are NOT statefully tied to the Articulation — make them start at
  the robot's current configuration if executing immediately.
- Positions inside RobotState are warp arrays: build with `wp.from_numpy`,
  inspect with `.numpy().flatten()`.
- The middle argument of follower reset/forward is unused (`None`).
