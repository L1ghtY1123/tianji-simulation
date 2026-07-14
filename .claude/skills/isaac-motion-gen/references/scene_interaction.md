# Scene Interaction (obstacles for motion planning)

Source: https://docs.isaacsim.omniverse.nvidia.com/6.0.1/motion_generation/scene_interaction.html
Runnable: `./python.sh standalone_examples/api/isaacsim.robot_motion.experimental.motion_generation/scene_interaction_example.py`

Purpose: get obstacle data OUT of the USD stage and INTO a motion planner's world
model, and keep it synchronized. Planner collision modeling is deliberately
independent of PhysX collision approximation.

## Pipeline: SceneQuery → ObstacleStrategy → WorldInterface → WorldBinding

```python
import isaacsim.robot_motion.experimental.motion_generation as mg

# 1. discover obstacle prims (must carry a physics collision API)
query = mg.SceneQuery()
obstacles = query.get_prims_in_aabb(
    search_box_origin=[0, 0, 0],
    search_box_minimum=[-2, -2, -0.5],     # relative to origin
    search_box_maximum=[2, 2, 1.5],
    tracked_api=mg.TrackableApi.PHYSICS_COLLISION,   # or PHYSICS_RIGID_BODY
    exclude_prim_paths=["/Environment/groundCollider"],  # excludes children too
)
robots = query.get_robots_in_stage()

# 2. choose per-obstacle representation + safety padding (3-tier priority)
strategy = mg.ObstacleStrategy()
strategy.set_default_safety_tolerance(0.05)                                   # tier 3: global
strategy.set_default_configuration(Mesh, mg.ObstacleConfiguration("obb", 0.15))  # tier 2: per USD type
strategy.set_configuration_overrides(                                          # tier 1: per prim
    {"/World/Mesh2": mg.ObstacleConfiguration("triangulated_mesh", 0.01)})

# 3. WorldInterface = abstract adapter you (or cuMotion) implement:
#    add_spheres/add_cubes/add_cones/add_planes/add_capsules/add_cylinders/
#    add_meshes/add_triangulated_meshes/add_oriented_bounding_boxes,
#    update_obstacle_{transforms,twists,enables,scales}, update_*_properties.
#    All data arrives as warp arrays (mostly [N,1]); poses = (positions, orientations),
#    quaternions in WXYZ order. Meshes: points + face_vertex_indices; OBBs:
#    centers/rotations/half_side_lengths; planes: axes("X"|"Y"|"Z")/lengths/widths.

# 4. bind and synchronize
binding = mg.WorldBinding(world_interface=wi, obstacle_strategy=strategy,
                          tracked_prims=obstacles,
                          tracked_collision_api=mg.TrackableApi.PHYSICS_COLLISION)
binding.initialize()                 # populate planner world + validate scene
binding.synchronize_transforms()     # every frame — poses only, fast
binding.synchronize_properties()     # occasionally — USDRT change tracking
# binding.synchronize()              # both; not for high-frequency use
```

## Representations (`mg.ObstacleRepresentation`, a StrEnum — plain strings work)

`SPHERE`, `CUBE`, `OBB`, `MESH`, `TRIANGULATED_MESH`, `PLANE`.
Valid per USD type: Sphere→SPHERE|OBB; Cube→CUBE|OBB; Mesh→MESH|TRIANGULATED_MESH|OBB;
Cone/Capsule/Cylinder→native|OBB; Plane→PLANE only.
Safety tolerance is additive padding in meters (e.g. added to sphere radius).

## Gotchas

- `WorldBinding.initialize()` validates that all ancestors of tracked prims have
  identity scale (and unit `xformOp:scale:unitsResolve`) — scaled parent frames FAIL.
- Prims are discovered only if they carry PhysicsCollisionAPI (GUI: Add > Physics >
  Colliders Preset; python: `GeomPrim(..., apply_collision_apis=True)`).
- Obstacles added to the stage later are NOT auto-tracked — re-run SceneQuery and
  rebuild/reinitialize the binding.
- Data flows as arrays, not USD handles — you can inject perception noise or
  substitute real-sensor obstacle estimates.
