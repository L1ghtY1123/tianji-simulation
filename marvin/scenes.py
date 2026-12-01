"""Task scenes for the digital twin (and any other sim script).

Legacy Isaac demonstration scenes. MuJoCo scenes are supplied by Luna.

Scenes:
    none       robot only (default — what the twin always was)
    pickplace  one floating table + two dynamic cuboids
"""

# Geometry of the optional Isaac demonstration.
SCENES = ("none", "pickplace")
TABLE_TOP_Z = 0.60
TABLE_THICK = 0.04
TABLE_CENTER = (0.50, 0.0)
TABLE_HALF = (0.30, 0.45)
TABLE_COLOR = (0.45, 0.30, 0.18)
OBJECT_COLOR = (0.90, 0.52, 0.10)
TARGET_COLOR = (0.16, 0.68, 0.42)
CUBE_SIZE = 0.05
CUBE_MASS = 0.08
CUBES = [
    ("scene_object", (0.55, 0.0, TABLE_TOP_Z + CUBE_SIZE / 2.0), OBJECT_COLOR),
    ("scene_target", (0.55, 0.15, TABLE_TOP_Z + CUBE_SIZE / 2.0), TARGET_COLOR),
]


def table_boxes():
    return [((*TABLE_CENTER, TABLE_TOP_Z - TABLE_THICK / 2), (*TABLE_HALF, TABLE_THICK / 2))]


def _table_boxes():
    return table_boxes()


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
