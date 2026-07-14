# PINK Integration (differential IK via Pinocchio + QP)

Sources: https://docs.isaacsim.omniverse.nvidia.com/6.0.1/pink/index.html + 3 tutorials.
Upstream: https://stephane-caron.github.io/pink/ (github.com/stephane-caron/pink)
Local ext versions: `isaacsim.robot_motion.pink` 0.1.3, `.examples` 0.1.2
(ships pip_prebundle: pinocchio/cmeel, qpsolvers, loop_rate_limiters).
Platform: PINK/Pinocchio wheels are **Linux x86_64 only**.

PINK is a reactive per-step differential-IK controller (velocity QP, integrated
to positions) — NOT a planner. No `WorldInterface`/external-obstacle avoidance;
only self-collision and workspace barriers. Use cuMotion when obstacles matter.

## Robot loading — URDF only (no XRDF, unlike cuMotion)

```python
from isaacsim.robot_motion.pink import PinkIKController, load_pink_supported_robot, load_pink_robot
pink_robot = load_pink_supported_robot("franka")   # or "ur10"; FileNotFoundError otherwise
pink_robot = load_pink_robot(
    urdf_path="/path/robot.urdf",
    package_dirs=["/path/robot"],       # needed if URDF references meshes
    srdf_path="/path/robot.srdf",       # optional: collision-pair exclusions
    build_collision_model=True)         # required for SelfCollisionBarrier
# PinkRobot dataclass: model, data (Pinocchio), controlled_joint_names, q0,
# collision_model/collision_data (optional), directory
```

Direct Pinocchio queries: `pin.forwardKinematics(robot.model, robot.data, pin.neutral(robot.model))`,
`pin.updateFramePlacements(...)`, `robot.model.getFrameId("panda_hand")`, `robot.data.oMf[fid].translation`.

## PinkIKController (implements mg.BaseController — composable)

```python
controller = PinkIKController(
    pink_robot=pink_robot,
    robot_joint_space=articulation.dof_names,
    robot_site_space=["panda_hand"],     # Pinocchio FRAME names, not USD prim paths
    tool_frame="panda_hand",
    position_cost=1.0,        # [cost/m]
    orientation_cost=1.0,     # [cost/rad]; 0.0 = position-only IK
    posture_cost=1e-3,        # [cost/rad] regularization
    dt=1.0 / 60.0,            # REQUIRED kw-only, no default; must equal forward() call rate
    solver="osqp",            # or "clarabel"
)
assert controller.reset(estimated_state, None, 0.0)   # fails if controlled joints missing
# per physics step:
setpoint = mg.RobotState(sites=mg.SpatialState.from_name(
    spatial_space=robot_site_space,
    positions=(["panda_hand"], target_positions),
    orientations=(["panda_hand"], target_orientations)))   # quat WXYZ
desired = controller.forward(estimated_state, setpoint, sim_time)
if desired is not None:
    articulation.set_dof_position_targets(positions=desired.joints.positions,
                                          dof_indices=desired.joints.position_indices)
```

Runtime tuning: `controller.get_frame_task().set_position_cost(2.0)` /
`.set_orientation_cost(0.0)`; `controller.get_posture_task()` may be **None** —
guard before setting `.cost`. Higher cost = higher priority in the weighted
least-squares QP (`min Σ ||Je(q)v + αe(q)||²_We`).

## Multi-task and barriers

```python
import pink.tasks
from pink.barriers import SelfCollisionBarrier
from pink.tasks import RelativeFrameTask, ComTask

damping = pink.tasks.DampingTask(cost=1e-4)                      # [cost*s/rad]
barrier = SelfCollisionBarrier(n_collision_pairs=10, d_min=0.02, safe_displacement_gain=1.0)
rel = RelativeFrameTask("left_hand", "right_hand", position_cost=1.0, orientation_cost=0.5)
com = ComTask(cost=0.1)

def update_targets(configuration, setpoint_state):   # runs inside every forward()
    rel.set_target_from_configuration(configuration)
    com.set_target(desired_com_position)

controller = PinkIKController(..., extra_tasks=[damping, rel, com],
                              extra_barriers=[barrier],
                              pre_step_callback=update_targets, dt=1.0/60.0)
```

Available tasks: FrameTask, PostureTask (both managed internally), DampingTask,
RelativeFrameTask, ComTask, JointCouplingTask, JointVelocityTask,
LowAccelerationTask, LinearHolonomicTask. Barriers: SelfCollisionBarrier,
PositionBarrier, BodySphericalBarrier. Limits: AccelerationLimit,
FloatingBaseVelocityLimit.

Frame conversion helpers: `isaac_sim_position_quaternion_to_se3()` /
`se3_to_isaac_sim_position_quaternion()` (Isaac world pos + quat wxyz ↔ Pinocchio SE3).

## Gotchas

- Omitting `dt` is a TypeError; wrong `dt` breaks velocity integration.
- SelfCollisionBarrier without an SRDF checks ALL pairs (adjacent links too) →
  overly conservative solver. Load with `build_collision_model=True` + SRDF.
- Extra tasks need `pre_step_callback` to refresh their targets each step.
- Console `SparseConversionWarning` from osqp is informational noise, not an error.
- In-extension demos: `isaacsim/robot_motion/pink/examples/{ik_controller,multi_task}/scenario.py`
  (enable "PINK Examples" extension). Local runnable tutorial:
  `standalone_examples/tutorials/manipulation/tutorial_9_pick_place_pink.py`.
