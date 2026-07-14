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

SCENES = ("none", "pickplace")

TABLE_TOP_Z = 0.60            # table top surface height (m): low workbench, far
                              # below the arms' travel zone so free moves never
                              # clip the top; movLA reaches down fine
TABLE_THICK = 0.04
TABLE_CENTER = (0.50, 0.0)    # x, y of table center
TABLE_HALF = (0.30, 0.45)     # half extents of the top (x, y)
LEG_HALF = 0.03               # square leg half width
TABLE_COLOR = (0.45, 0.30, 0.18)

CUBE_SIZE = 0.05              # fits both the RAG (100 mm) and Robotiq (85 mm) stroke
CUBE_MASS = 0.08
CUBES = [                      # (name, position, rgb) — one under each gripper + a handover target
    ("cube_left",   (0.38,  0.20, TABLE_TOP_Z + CUBE_SIZE / 2), (0.85, 0.15, 0.10)),
    ("cube_right",  (0.38, -0.20, TABLE_TOP_Z + CUBE_SIZE / 2), (0.10, 0.30, 0.85)),
    ("cube_center", (0.55,  0.00, TABLE_TOP_Z + CUBE_SIZE / 2), (0.15, 0.70, 0.20)),
]


def _table_boxes():
    """Table as (center_xyz, half_extents_xyz) boxes: top slab + 4 legs."""
    cx, cy = TABLE_CENTER
    hx, hy = TABLE_HALF
    slab_cz = TABLE_TOP_Z - TABLE_THICK / 2
    boxes = [((cx, cy, slab_cz), (hx, hy, TABLE_THICK / 2))]
    leg_h = (TABLE_TOP_Z - TABLE_THICK) / 2
    for sx in (-1, 1):
        for sy in (-1, 1):
            boxes.append(((cx + sx * (hx - LEG_HALF), cy + sy * (hy - LEG_HALF), leg_h),
                          (LEG_HALF, LEG_HALF, leg_h)))
    return boxes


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
