# cuMotion Integration (GPU manipulation motion generation)

Sources: https://docs.isaacsim.omniverse.nvidia.com/6.0.1/cumotion/index.html + 6 tutorials.
External library docs: https://nvidia-isaac.github.io/cumotion/
Import: `import isaacsim.robot_motion.cumotion as cu_mg`. Local ext versions:
`isaacsim.robot_motion.cumotion` 1.3.1, `.examples` 0.4.1 (examples are
feature-flagged: Window > Extensions, remove `@feature` from the search bar).

cuMotion descends from Lula but the integration is DIFFERENT — do not assume
Lula API compatibility. Four algorithms, one shared world:

| Class | Job | Collision-aware? |
|---|---|---|
| `RmpFlowController` | reactive EE tracking (per-step, BaseController) | yes (obstacles) |
| `GraphBasedMotionPlanner` | sampling-based (RRT) collision-free paths | yes |
| `TrajectoryGenerator` | time-optimal traj from waypoints/path specs | NO |
| `TrajectoryOptimizer` | optimization-based collision-free trajectories | yes |

Architecture rules: ONE shared `CumotionWorldInterface` for all algorithms;
minimal wrapping (use the native `cumotion` python API for kinematics/config);
cuMotion computes in the ROBOT BASE frame — convert world poses with
`isaac_sim_to_cumotion_pose(position_world_to_target=, orientation_world_to_target=,
position_world_to_base=, orientation_world_to_base=)`. Quaternions WXYZ.

## Robot loading (tutorial_robot_configuration)

```python
robot = cu_mg.load_cumotion_supported_robot("franka")   # or "ur10"; FileNotFoundError otherwise
robot = cu_mg.load_cumotion_robot(directory=path, urdf_filename="robot.urdf",
                                  xrdf_filename="robot.xrdf")
# CumotionRobot: .robot_description (.tool_frame_names(), .num_cspace_coords(),
#   .cspace_coord_name(i), .default_cspace_configuration()), .kinematics (FK/Jacobians),
#   .controlled_joint_names, .directory (base for relative config filenames)
```

Config dir: `robot_config/{robot.urdf, robot.xrdf, rmp_flow.yaml?, graph_based_motion_planner_config.yaml?, meshes/}`.
XRDF adds: collision spheres, active vs fixed joints (fixed = held at default,
defines null-space posture), default joint positions, tool frames, self-collision
rules. Generate URDF with the "USD to URDF Exporter", XRDF with the Robot
Description Editor (`isaacsim.robot_setup.xrdf_editor`).

## World (tutorial_world_interface)

```python
wi = CumotionWorldInterface(visualize_debug_prims=True)   # default False; red=blocked, green=disabled
binding = WorldBinding(world_interface=wi, obstacle_strategy=strategy,
                       tracked_prims=objects, tracked_collision_api=TrackableApi.PHYSICS_COLLISION)
binding.initialize()
# every frame (dynamic scenes):
binding.get_world_interface().update_world_to_robot_root_transforms(articulation.get_world_poses())
binding.synchronize_transforms()
```

- cuMotion CANNOT update obstacle properties (only collision-enabled state);
  `update_*_properties` raise NotImplementedError.
- Robot base pose is NOT auto-synced — call `update_world_to_robot_root_transforms`
  whenever the base moves (re-expresses obstacles in base frame).
- Cone/Cylinder have no native cuMotion type → use OBB (maps to `cumotion.CUBOID`).
  Mesh: OBB fast, TRIANGULATED_MESH accurate.

## RMPflow (tutorial_rmpflow)

```python
controller = RmpFlowController(
    cumotion_robot=robot, cumotion_world_interface=binding.get_world_interface(),
    robot_joint_space=articulation.dof_names,
    robot_site_space=robot.robot_description.tool_frame_names(),
    tool_frame=robot.robot_description.tool_frame_names()[0],       # optional
    rmp_flow_configuration_filename="rmp_flow.yaml")                # optional, rel. to robot.directory
setpoint = mg.RobotState(sites=mg.SpatialState.from_name(
    spatial_space=robot_site_space,
    positions=([tool_frame], target_positions),        # from target.get_world_poses()
    orientations=([tool_frame], target_orientations)))
assert controller.reset(estimated, setpoint, t=t)      # must be True before forward
desired = controller.forward(estimated, setpoint, t)   # t = clock time, NOT step count
articulation.set_dof_position_targets(positions=desired.joints.positions,
                                      dof_indices=desired.joints.position_indices)
# runtime tuning:
controller.get_rmp_flow_config().set_param("cspace_target_rmp/damping_gain", 0.9)
```

rmp_flow.yaml top-level: `joint_limit_buffers`, `rmp_params`, `canonical_resolve`,
`body_capsules`, `body_collision_controllers`. rmp_params groups: `cspace_target_rmp`,
`target_rmp`, `axis_target_rmp`, `joint_velocity_cap_rmp`, `collision_rmp`,
`damping_rmp`, `joint_limit_rmp`. Tuning guide: manipulators/concepts/rmpflow_tuning_guide.html.
In-extension demo: `isaacsim/robot_motion/cumotion/examples/rmp_flow/scenario.py`.

## Graph planner (tutorial_graph_planner)

```python
planner = GraphBasedMotionPlanner(cumotion_robot=robot,
                                  cumotion_world_interface=binding.get_world_interface())
path = planner.plan_to_cspace_target(q_initial, q_target)             # Path | None
path = planner.plan_to_pose_target(q_initial, pos_world, quat_wxyz)   # world frame
path = planner.plan_to_translation_target(q_initial, pos_world)
traj = path.to_minimal_time_joint_trajectory(max_velocities=..., max_accelerations=...,
        robot_joint_space=..., active_joints=robot.controlled_joint_names)
# execute via TrajectoryFollower (see trajectory_planning.md)
planner.get_graph_planner_config()   # tune per cuMotion docs
```

## Trajectory generator (tutorial_trajectory_generator) — collision-UNAWARE

```python
gen = TrajectoryGenerator(cumotion_robot=robot, robot_joint_space=articulation.dof_names)
traj = gen.generate_trajectory_from_cspace_waypoints([q0, q1, q2])    # Trajectory | None
# native cumotion path specs:
spec = cumotion.create_cspace_path_spec(q0); spec.add_cspace_waypoint(q1)
traj = gen.generate_trajectory_from_path_specification(cumotion.create_linear_cspace_path(spec))
# task-space spec: cumotion.create_task_space_path_spec(pose0); spec.add_linear_path(pose1)
traj = gen.generate_trajectory_from_path_specification(spec, tool_frame_name="ee_link")
gen.get_cspace_trajectory_generator()   # native tuning
```
C-space specs MUST pass through `create_linear_cspace_path()` before generation.
Poses in specs are `cumotion.Pose3` in BASE frame (use `isaac_sim_to_cumotion_pose`).

## Trajectory optimizer (tutorial_trajectory_optimizer) — global, collision-free

```python
robot_joint_space = robot.controlled_joint_names   # NOT articulation.dof_names!
opt = TrajectoryOptimizer(cumotion_robot=robot, robot_joint_space=robot_joint_space,
                          cumotion_world_interface=binding.get_world_interface())
opt.get_trajectory_optimizer_config().set_param("enable_self_collision",
    cumotion.TrajectoryOptimizerConfig.ParamValue(False))
target = cumotion.TrajectoryOptimizer.CSpaceTarget(q_target,
    translation_path_constraint=cumotion.TrajectoryOptimizer.CSpaceTarget.TranslationPathConstraint.none(),
    orientation_path_constraint=cumotion.TrajectoryOptimizer.CSpaceTarget.OrientationPathConstraint.none())
# or TaskSpaceTarget(translation_constraint=...TranslationConstraint.target(p_base),
#                    orientation_constraint=...OrientationConstraint.terminal_target(R_base))
traj = opt.plan_to_goal(q_initial, target)          # CumotionTrajectory | None
# pre-check states: insp = cumotion.create_robot_world_inspector(robot.robot_description, world_view)
# insp.in_self_collision(q); insp.in_collision_with_obstacle(q); world_view.update() first
```

## Gotchas (all tools)

- reset() must return True before forward(); plan/generate return None on failure.
- Demos use `set_dof_positions()` (teleport) — real control uses
  `set_dof_position_targets` or `TrajectoryFollower`.
- Sync world (`update_world_to_robot_root_transforms` + `synchronize_transforms`)
  before every plan and every frame in dynamic scenes.
- Local runnable pick-place tutorial:
  `standalone_examples/tutorials/manipulation/tutorial_9_pick_place_cumotion.py`;
  benchmark: `standalone_examples/benchmarks/benchmark_robot_motion_cumotion_rmpflow.py`.
