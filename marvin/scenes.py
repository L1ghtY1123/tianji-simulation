"""Task scenes for the digital twin (and any other sim script).

One scene definition, two builders (Isaac Sim / MuJoCo), so both twin
backends get the same floating tabletop, obstacle and target object.

Scenes:
    none       robot only (default — what the twin always was)
    pickplace  one floating table + two dynamic cuboids
"""

from dataclasses import dataclass
import sys
from typing import Any

from .project_paths import resolve_pickplace_scene_root


PICKPLACE_SCENE_ROOT = resolve_pickplace_scene_root()
if not (PICKPLACE_SCENE_ROOT / "scene_runtime" / "__init__.py").is_file():
    raise RuntimeError(
        f"pick-place scene runtime not found at {PICKPLACE_SCENE_ROOT}"
    )
if str(PICKPLACE_SCENE_ROOT) not in sys.path:
    sys.path.insert(0, str(PICKPLACE_SCENE_ROOT))

from scene_runtime import (  # noqa: E402
    default_scene_configuration,
    validate_scene_configuration,
)
from scene_runtime.scene_config import (  # noqa: E402
    CUBES,
    CUBE_MASS,
    CUBE_SIZE,
    OBJECT_COLOR,
    SCENES,
    TABLE_CENTER,
    TABLE_COLOR,
    TABLE_HALF,
    TABLE_THICK,
    TABLE_TOP_Z,
    TARGET_COLOR,
    table_boxes,
)


def _table_boxes():
    """Keep the existing simulation helper name over the shared geometry."""

    return table_boxes()


# --------------------------------------------------------------------- mujoco
# ========================================
# MODIFICATION START: build one editable tabletop and dynamic object
# ========================================
@dataclass(frozen=True)
class MujocoSceneSpec:
    """Retained editable MjSpec handles for the physical obstacle scene."""

    tabletop_geom: Any
    object_body: Any
    object_geom: Any
    object_free_joint: Any
    table_object_pair: Any
    target_body: Any
    target_geom: Any
    target_free_joint: Any
    table_target_pair: Any
    configuration: dict


def add_pickplace_mujoco(spec, configuration=None):
    """Add one tabletop plus independent obstacle and target cuboids."""
    import mujoco

    normalized = validate_scene_configuration(
        default_scene_configuration()
        if configuration is None
        else configuration
    )

    # The floor remains physical but is intentionally not a cuRobo obstacle.
    floor = spec.worldbody.add_geom()
    floor.name = "scene_floor"
    floor.type = mujoco.mjtGeom.mjGEOM_PLANE
    floor.size = [0, 0, 1]
    floor.rgba = [0.25, 0.25, 0.28, 1.0]

    table = normalized["table"]
    tabletop = spec.worldbody.add_geom()
    tabletop.name = "scene_tabletop"
    tabletop.type = mujoco.mjtGeom.mjGEOM_BOX
    tabletop.pos = list(table["pose_wxyz"][:3])
    tabletop.quat = list(table["pose_wxyz"][3:])
    tabletop.size = [value / 2.0 for value in table["size_m"]]
    tabletop.rgba = list(TABLE_COLOR) + [1.0]

    obstacle = normalized["object"]
    body = spec.worldbody.add_body()
    body.name = "scene_object"
    body.pos = list(obstacle["pose_wxyz"][:3])
    body.quat = list(obstacle["pose_wxyz"][3:])
    free_joint = body.add_freejoint()
    free_joint.name = "scene_object_free"
    object_geom = body.add_geom()
    object_geom.name = "scene_object_geom"
    object_geom.type = mujoco.mjtGeom.mjGEOM_BOX
    object_geom.size = [value / 2.0 for value in obstacle["size_m"]]
    object_geom.mass = obstacle["mass_kg"]
    object_geom.rgba = [0.90, 0.52, 0.10, 1.0]
    object_geom.friction = list(obstacle["friction"])

    # ========================================
    # MODIFICATION START: harden table-object impact contact
    # ========================================
    combined_friction = [
        max(float(tabletop.friction[index]), float(object_geom.friction[index]))
        for index in range(3)
    ]
    table_object_pair = spec.add_pair()
    table_object_pair.name = "scene_tabletop_object_contact"
    table_object_pair.geomname1 = tabletop.name
    table_object_pair.geomname2 = object_geom.name
    table_object_pair.condim = 3
    table_object_pair.margin = 0.0
    table_object_pair.gap = 0.0
    table_object_pair.solref = [0.006, 1.0]
    table_object_pair.solimp = [0.9, 0.95, 0.001, 0.5, 2.0]
    table_object_pair.friction = [
        combined_friction[0],
        combined_friction[0],
        combined_friction[1],
        combined_friction[2],
        combined_friction[2],
    ]
    # ========================================
    # MODIFICATION END: harden table-object impact contact
    # ========================================

    target = normalized["target"]
    target_body = spec.worldbody.add_body()
    target_body.name = "scene_target"
    target_body.pos = list(target["pose_wxyz"][:3])
    target_body.quat = list(target["pose_wxyz"][3:])
    target_free_joint = target_body.add_freejoint()
    target_free_joint.name = "scene_target_free"
    target_geom = target_body.add_geom()
    target_geom.name = "scene_target_geom"
    target_geom.type = mujoco.mjtGeom.mjGEOM_BOX
    target_geom.size = [value / 2.0 for value in target["size_m"]]
    target_geom.mass = target["mass_kg"]
    target_geom.rgba = list(TARGET_COLOR) + [1.0]
    target_geom.friction = list(target["friction"])

    target_friction = [
        max(float(tabletop.friction[index]), float(target_geom.friction[index]))
        for index in range(3)
    ]
    table_target_pair = spec.add_pair()
    table_target_pair.name = "scene_tabletop_target_contact"
    table_target_pair.geomname1 = tabletop.name
    table_target_pair.geomname2 = target_geom.name
    table_target_pair.condim = 3
    table_target_pair.margin = 0.0
    table_target_pair.gap = 0.0
    table_target_pair.solref = [0.006, 1.0]
    table_target_pair.solimp = [0.9, 0.95, 0.001, 0.5, 2.0]
    table_target_pair.friction = [
        target_friction[0],
        target_friction[0],
        target_friction[1],
        target_friction[2],
        target_friction[2],
    ]

    return MujocoSceneSpec(
        tabletop_geom=tabletop,
        object_body=body,
        object_geom=object_geom,
        object_free_joint=free_joint,
        table_object_pair=table_object_pair,
        target_body=target_body,
        target_geom=target_geom,
        target_free_joint=target_free_joint,
        table_target_pair=table_target_pair,
        configuration=normalized,
    )
# ========================================
# MODIFICATION END: build one editable tabletop and dynamic object
# ========================================


# ---------------------------------------------------------------------- isaac
def add_pickplace_isaac(env):
    """Spawn the same scene in an Isaac MarvinEnv. Call after MarvinEnv()
    and before env.reset(). Returns the DynamicCuboid handles."""
    import numpy as np
    from isaacsim.core.api.objects import DynamicCuboid, FixedCuboid

    for i, (center, half) in enumerate(_table_boxes()):
        FixedCuboid(prim_path=f"/World/Scene/table_{i}", name=f"table_{i}",
                    position=np.array(center, dtype=float),
                    scale=np.array(half, dtype=float) * 2.0,
                    color=np.array(TABLE_COLOR, dtype=float))

    cubes = []
    for name, pos, rgb in CUBES:
        cubes.append(DynamicCuboid(prim_path=f"/World/Scene/{name}", name=name,
                                   position=np.array(pos, dtype=float), size=CUBE_SIZE,
                                   mass=CUBE_MASS, color=np.array(rgb, dtype=float)))
    return cubes


def strengthen_isaac_fingers(robot, kp=1000.0, kd=60.0, max_effort=120.0):
    """The authored Robotiq finger drives (stiffness 3, maxForce 26) can hold a
    floating cube but not one against gravity — bump them runner-style for
    task scenes."""
    import numpy as np

    ctrl = robot.articulation.get_articulation_controller()
    kps, kds = ctrl.get_gains()
    kps, kds = np.array(kps, dtype=float), np.array(kds, dtype=float)
    efforts = np.array(ctrl.get_max_efforts(), dtype=float).reshape(-1)
    for grip in (robot.left_gripper, robot.right_gripper):
        i = robot.dof_index(grip.master)
        kps[i], kds[i], efforts[i] = kp, kd, max_effort
    ctrl.set_gains(kps=kps, kds=kds)
    ctrl.set_max_efforts(efforts)


def reference_environment_usd(env, usd_path, prim_path="/World/Env"):
    """Reference an environment USD (e.g. an NVIDIA-provided one) into the
    stage as a backdrop. Paths not starting with '/', 'omniverse:', 'http'
    or 'file:' are resolved against the Isaac assets root, so
    'Isaac/Environments/Grid/default_environment.usd' just works."""
    if not usd_path.startswith(("/", "omniverse:", "http", "file:")):
        from isaacsim.storage.native import get_assets_root_path
        root = get_assets_root_path()
        if root is None:
            raise RuntimeError("Isaac assets root not reachable — pass a full USD path")
        usd_path = f"{root}/{usd_path}"
    prim = env.stage.DefinePrim(prim_path, "Xform")
    prim.GetReferences().AddReference(usd_path)
    return usd_path
