"""Task scenes for the digital twin (and any other sim script).

One scene definition, two builders (Isaac Sim / MuJoCo), so both twin
backends get the same tabletop. The table sits at low workbench height (z=0.60) in
front of the robot (+X), well below the arms' usual travel zone, with the
cubes at x=0.38, y=±0.20 — directly under each gripper at the 操作/manip
preset; movLA reaches down to them comfortably.

Scenes:
    none       robot only (default — what the twin always was)
    pickplace  table + three 5 cm cubes for dual-arm pick-and-place
"""

# ========================================
# MODIFICATION START: SDK_CUROBO consume shared tianji_base scene geometry
# ========================================
from pathlib import Path
import sys

from .project_paths import resolve_tianji_base_root

TIANJI_BASE_ROOT = Path(resolve_tianji_base_root()).resolve()
if str(TIANJI_BASE_ROOT) not in sys.path:
    sys.path.insert(0, str(TIANJI_BASE_ROOT))

from SDK_curobo.scene_config import (  # noqa: E402
    CUBES,
    CUBE_MASS,
    CUBE_SIZE,
    LEG_HALF,
    SCENES,
    TABLE_CENTER,
    TABLE_COLOR,
    TABLE_HALF,
    TABLE_THICK,
    TABLE_TOP_Z,
    static_collision_boxes,
    table_boxes,
)


def _table_boxes():
    """Keep the existing simulation helper name over the shared geometry."""

    return table_boxes()
# ========================================
# MODIFICATION END: SDK_CUROBO consume shared tianji_base scene geometry
# ========================================


# --------------------------------------------------------------------- mujoco
def add_pickplace_mujoco(spec):
    """Add the pickplace scene to an MjSpec (call AFTER robot geoms are
    finalized: scene geoms keep default contype/conaffinity 1/1 so cubes
    collide with the table, each other, and the robot's 1/0 geoms)."""
    import mujoco

    # floor, so dropped cubes land somewhere
    floor = spec.worldbody.add_geom()
    floor.name = "scene_floor"
    floor.type = mujoco.mjtGeom.mjGEOM_PLANE
    floor.size = [0, 0, 1]
    floor.rgba = [0.25, 0.25, 0.28, 1.0]

    for i, (center, half) in enumerate(_table_boxes()):
        g = spec.worldbody.add_geom()
        g.name = f"scene_table_{i}"
        g.type = mujoco.mjtGeom.mjGEOM_BOX
        g.pos = list(center)
        g.size = list(half)
        g.rgba = list(TABLE_COLOR) + [1.0]

    for name, pos, rgb in CUBES:
        b = spec.worldbody.add_body()
        b.name = name
        b.pos = list(pos)
        b.add_freejoint()
        g = b.add_geom()
        g.name = name + "_geom"
        g.type = mujoco.mjtGeom.mjGEOM_BOX
        g.size = [CUBE_SIZE / 2] * 3
        g.mass = CUBE_MASS
        g.rgba = list(rgb) + [1.0]
        g.friction = [1.2, 0.01, 0.001]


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
