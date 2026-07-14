---
name: isaac-motion-gen
description: Isaac Sim 6.0.1 motion generation reference (experimental mg API, cuMotion, PINK). Use when writing or debugging robot motion code in Isaac Sim — controllers, RobotState, differential/mobile robot drive, trajectory planning/following, IK, RMPflow, collision-aware planning, obstacle worlds (SceneQuery/WorldBinding), or when the user mentions cuMotion, PINK, Pinocchio, Jetbot, RRT/graph planners, or trajectory optimization in Isaac Sim.
---

# Isaac Sim 6.0.1 Motion Generation

Distilled from https://docs.isaacsim.omniverse.nvidia.com/6.0.1/ (robot_motion_experimental,
motion_generation, cumotion, pink sections) and verified against the local source build
`6.0.1-rc.7` at `/home/jason/IsaacSim`. Everything here is the NEW experimental stack —
the old Lula/RMPflow docs under `manipulators/` are deprecated and API-incompatible.

## The mental model

One framework: `import isaacsim.robot_motion.experimental.motion_generation as mg`
(extension `isaacsim.robot_motion.experimental.motion_generation`, local v6.1.3).

- **`mg.RobotState`** is the universal currency: optional `joints` (JointState),
  `sites`/`links` (SpatialState), `root` (RootState). Arrays are **warp** (`wp.array`),
  quaternions **wxyz**. Merge with `mg.combine_robot_states()` (None on conflict).
- **`mg.BaseController`**: `reset(est, setpoint, t) -> bool` once (must be True),
  then `forward(est, setpoint, t) -> RobotState | None` per step. `t` = clock time.
  Compose with `SequentialController` / `ParallelController` / `ControllerContainer`.
- **Obstacles**: `SceneQuery` (find prims) → `ObstacleStrategy` (representation +
  safety padding) → `WorldInterface` (adapter, warp arrays) → `WorldBinding`
  (`initialize()` once, `synchronize_transforms()` every frame).
- **Trajectories**: anything with `duration` + `get_target_state(t)`;
  `mg.Path(waypoints).to_minimal_time_joint_trajectory(...)` for time-optimal;
  execute with `mg.TrajectoryFollower` (forward returns None at trajectory end — normal).

## Which tool for which job

| Need | Use | Reference |
|---|---|---|
| custom controller / mobile robot / diff drive | `mg.BaseController` + RootState setpoints | references/controllers_and_robotstate.md |
| obstacles into a planner + sync | SceneQuery/ObstacleStrategy/WorldBinding | references/scene_interaction.md |
| waypoints → smooth execution | `mg.Path` + `TrajectoryFollower` | references/trajectory_planning.md |
| reactive EE tracking WITH obstacle avoidance | cuMotion `RmpFlowController` | references/cumotion.md |
| collision-free path/trajectory planning | cuMotion `GraphBasedMotionPlanner` / `TrajectoryOptimizer` | references/cumotion.md |
| fast smooth traj, no obstacles | cuMotion `TrajectoryGenerator` | references/cumotion.md |
| differential IK, multi-task, self-collision barriers | `PinkIKController` (no external obstacles!) | references/pink.md |
| what's installed HERE, exact paths/signatures | — | references/local_build.md |

## Cross-cutting gotchas (bite hardest)

1. **Two Articulation APIs exist — never mix.** These docs/examples use the
   experimental `isaacsim.core.experimental.prims.Articulation`
   (`get_dof_positions()`, `set_dof_position_targets(positions=, dof_indices=)`)
   with a `simulation_app.update()` + `omni.timeline` loop. This workspace's
   `marvin/` package uses the classic `isaacsim.core.prims.SingleArticulation`
   (`get_joint_positions()`, `apply_action()`) with `World.step()`.
2. `reset()` must return True before any `forward()`; `forward()`/planners
   returning `None` is a signal (no command / done / failed) — always guard.
3. cuMotion computes in the **robot base frame** — convert world poses via
   `isaac_sim_to_cumotion_pose(...)`. TrajectoryOptimizer wants
   `robot.controlled_joint_names`, NOT `articulation.dof_names`.
4. PINK's `dt` kwarg is required and must equal the control-step period.
5. Robot description formats differ: cuMotion = URDF + **XRDF** (collision
   spheres, active/fixed joints, tool frames; author with
   `isaacsim.robot_setup.xrdf_editor`); PINK = URDF (+ optional SRDF) only.
6. Trajectories aren't tied to the Articulation — start them at the robot's
   current q or it will jump.
7. `WorldBinding.initialize()` rejects scenes where tracked prims have scaled
   ancestor transforms; obstacles need a physics collision API to be discovered.
8. Everything is marked Experimental — APIs may change between 6.0.x releases;
   the in-GUI example extensions are feature-flagged (remove `@feature` in the
   Extensions search bar).

## Run the local examples (this machine)

```bash
R=/home/jason/IsaacSim/_build/linux-x86_64/release
$R/python.sh $R/standalone_examples/api/isaacsim.robot_motion.experimental.motion_generation/mobile_robot_control_example.py --noise --filter
$R/python.sh $R/standalone_examples/api/isaacsim.robot_motion.experimental.motion_generation/trajectory_example.py --linear
$R/python.sh $R/standalone_examples/api/isaacsim.robot_motion.experimental.motion_generation/scene_interaction_example.py
```
