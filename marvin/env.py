"""SimulationApp / World bootstrapping for the Marvin M6 workspace.

launch() creates the SimulationApp and must be the FIRST isaacsim call in the
process — do it before importing anything else from isaacsim/omni/pxr.
All heavyweight imports in this module are deliberately lazy for that reason.
"""

import os

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_USD = os.path.join(REPO_ROOT, "assets", "Marvin_M6_Robotiq_jason.usd")

_simulation_app = None


def launch(headless=True, **app_kwargs):
    """Create (or return the existing) SimulationApp. Call this first."""
    global _simulation_app
    if _simulation_app is None:
        from isaacsim import SimulationApp
        _simulation_app = SimulationApp({"headless": headless, **app_kwargs})
    return _simulation_app


def app():
    return _simulation_app


class MarvinEnv:
    """Opens the robot USD, owns the World, ground plane, lights and helpers."""

    def __init__(self, usd_path=DEFAULT_USD, physics_dt=1.0 / 60.0, rendering_dt=1.0 / 60.0,
                 ground=True, lights=True):
        if _simulation_app is None:
            raise RuntimeError("call marvin.env.launch() before creating MarvinEnv")
        import omni.usd
        from isaacsim.core.api import World

        ctx = omni.usd.get_context()
        ctx.open_stage(usd_path)
        for _ in range(200):
            _simulation_app.update()
            if ctx.get_stage_state() == omni.usd.StageState.OPENED:
                break
        self.stage = ctx.get_stage()
        if self.stage is None:
            raise RuntimeError(f"failed to open stage: {usd_path}")
        self.usd_path = usd_path
        self.world = World(stage_units_in_meters=1.0, physics_dt=physics_dt, rendering_dt=rendering_dt)
        if ground:
            try:
                self.world.scene.add_ground_plane(z_position=0.0)
            except Exception as exc:  # robot is bolted to the world; ground is cosmetic
                print(f"[marvin.env] ground plane skipped: {exc}")
        if lights:
            self._add_lights()

    def _add_lights(self):
        """The robot USD authors no lights; add some so renders aren't black."""
        try:
            from pxr import UsdGeom, UsdLux
            dome = UsdLux.DomeLight.Define(self.stage, "/World/MarvinDomeLight")
            dome.CreateIntensityAttr(1500.0)
            sun = UsdLux.DistantLight.Define(self.stage, "/World/MarvinSunLight")
            sun.CreateIntensityAttr(3000.0)
            UsdGeom.Xformable(sun.GetPrim()).AddRotateXYZOp().Set((315.0, 0.0, 45.0))
        except Exception as exc:
            print(f"[marvin.env] lights skipped: {exc}")

    # -- simulation control -------------------------------------------------
    def reset(self):
        self.world.reset()

    def stop(self):
        self.world.stop()

    def step(self, render=False):
        self.world.step(render=render)

    def render(self):
        self.world.render()

    def is_running(self):
        return _simulation_app.is_running()

    def close(self):
        _simulation_app.close()

    @property
    def physics_dt(self):
        return self.world.get_physics_dt()

    @property
    def sim_view(self):
        return self.world.physics_sim_view

    # -- scene helpers ------------------------------------------------------
    def add_floating_cube(self, prim_path, position, size=0.03, color=(0.9, 0.1, 0.1), mass=0.05):
        """Spawn a gravity-disabled dynamic cube. Call while stopped, then reset()
        and cube.initialize(env.sim_view) before reading poses via the tensor API."""
        import numpy as np
        from isaacsim.core.api.objects import DynamicCuboid
        from pxr import PhysxSchema

        cube = DynamicCuboid(prim_path=prim_path, name=prim_path.rsplit("/", 1)[-1],
                             position=np.asarray(position, dtype=float), size=size,
                             color=np.asarray(color, dtype=float), mass=mass)
        PhysxSchema.PhysxRigidBodyAPI.Apply(cube.prim).CreateDisableGravityAttr(True)
        return cube

    def prim_world_pos(self, prim_path):
        """Translation of any prim from the composed USD stage (authored/settled pose)."""
        import numpy as np
        from pxr import Usd, UsdGeom
        prim = self.stage.GetPrimAtPath(prim_path)
        if not prim.IsValid():
            raise ValueError(f"prim not found: {prim_path}")
        xc = UsdGeom.XformCache(Usd.TimeCode.Default())
        return np.array(xc.GetLocalToWorldTransform(prim).ExtractTranslation(), dtype=float)

    # -- viewport / screenshots ----------------------------------------------
    def set_camera(self, eye, target):
        try:
            import numpy as np
            from isaacsim.core.utils.viewports import set_camera_view
            set_camera_view(eye=np.asarray(eye, dtype=float), target=np.asarray(target, dtype=float))
            return True
        except Exception as exc:
            print(f"[marvin.env] set_camera failed: {exc}")
            return False

    def capture(self, file_path, warmup_frames=24, settle_frames=12):
        """Render and save the active viewport to file_path. Returns True on success."""
        try:
            from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
            vp = get_active_viewport()
            if vp is None:
                return False
            for _ in range(warmup_frames):
                self.render()
            capture_viewport_to_file(vp, file_path)
            for _ in range(settle_frames):
                self.render()
            return True
        except Exception as exc:
            print(f"[marvin.env] capture failed: {exc}")
            return False
