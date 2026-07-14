# Ground truth: this machine's Isaac Sim build

Source build `6.0.1-rc.7+main.0.98701505.local` at `/home/jason/IsaacSim`;
runtime `/home/jason/IsaacSim/_build/linux-x86_64/release` (`python.sh` there).
Build exts symlink back to `source/extensions`; `standalone_examples` symlinks
to `source/standalone_examples`.

## Installed extensions (name | version)

- `isaacsim.robot_motion.experimental.motion_generation` | 6.1.3
- `isaacsim.robot_motion.cumotion` | 1.3.1, `isaacsim.robot_motion.cumotion.examples` | 0.4.1
- `isaacsim.robot_motion.pink` | 0.1.3, `isaacsim.robot_motion.pink.examples` | 0.1.2
- `isaacsim.robot_motion.schema` | 0.2.1

## mg package `__all__` (exact, from local source)

`BaseController, ControllerContainer, ParallelController, SequentialController,
ObstacleConfiguration, ObstacleRepresentation, ObstacleStrategy, Path, SceneQuery,
TrackableApi, Trajectory, TrajectoryFollower, JointState, RobotState, RootState,
SpatialState, combine_robot_states, WorldBinding, WorldInterface`

Source of truth for signatures:
`/home/jason/IsaacSim/source/extensions/isaacsim.robot_motion.experimental.motion_generation/python/impl/`
(`base_controller.py`, `controller_structures.py`, `obstacle_strategy.py`, `path.py`,
`scene_query.py`, `trackable_api.py`, `trajectory.py`, `trajectory_follower.py`,
`types.py`, `world_binding.py`, `world_interface.py`).

Extra local signatures beyond the docs:
- `ControllerContainer(controller_options: dict[Enum, BaseController], initial_controller_selection: Enum)`,
  `set_next_controller(Enum)`, `get_active_controller_enum()`, `get_controller(Enum)`
- `Path.to_minimal_time_joint_trajectory(...)` returns `MinimalTimeJointTrajectory(Trajectory)`
  with `duration`, `get_active_joints()`, `get_target_state(t)`
- `JointState` has both `from_name` and `from_index` classmethods
- `ObstacleStrategy.set_default_safety_tolerance(tol, allow_negative_tolerance=False)`

## Runnable examples on this machine

```
$R/standalone_examples/api/isaacsim.robot_motion.experimental.motion_generation/
    mobile_robot_control_example.py    # Jetbot diff drive (--noise --filter)
    scene_interaction_example.py
    trajectory_example.py              # Franka (--linear)
$R/standalone_examples/tutorials/manipulation/tutorial_9_pick_place_cumotion.py
$R/standalone_examples/tutorials/manipulation/tutorial_9_pick_place_pink.py
$R/standalone_examples/benchmarks/benchmark_robot_motion_cumotion_rmpflow.py
$R/standalone_examples/benchmarks/benchmark_robot_motion_lula_rmpflow.py
```
(`R=/home/jason/IsaacSim/_build/linux-x86_64/release`; run with `$R/python.sh <path>`.)

## Verbatim imports of mobile_robot_control_example.py (the experimental style)

```python
from isaacsim import SimulationApp
simulation_app = SimulationApp({"headless": False})

import isaacsim.core.experimental.utils.stage as stage_utils
import isaacsim.robot_motion.experimental.motion_generation as mg
import numpy as np
import omni.kit.app
import omni.timeline
import warp as wp
from isaacsim.core.experimental.objects import Cylinder
from isaacsim.core.experimental.prims import Articulation
from isaacsim.core.rendering_manager import ViewportManager
from isaacsim.core.simulation_manager import SimulationManager
from isaacsim.storage.native import get_assets_root_path_async
```

Note the **experimental core API** (`isaacsim.core.experimental.prims.Articulation`
with `get_dof_positions()/set_dof_position_targets()`, `SimulationManager`,
`omni.timeline` + `simulation_app.update()` loop). This differs from the classic
API used by this workspace's `marvin/` package
(`isaacsim.core.api.World`, `isaacsim.core.prims.SingleArticulation` with
`get_joint_positions()/apply_action()`). Pick one style per script; don't mix.
