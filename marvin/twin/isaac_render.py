"""Synchronized native RTX camera render products for the M6 workcell."""
import time

import numpy as np


def depth_mm(depth_m):
    meters = np.asarray(depth_m)
    valid = np.isfinite(meters) & (meters > 0.) & (meters <= 65.535)
    result = np.zeros(meters.shape, dtype=np.uint16)
    result[valid] = np.rint(meters[valid] * 1000.).astype(np.uint16)
    return result


class RTXView:
    def __init__(self, prim, width, height, *, depth):
        import omni.replicator.core as rep

        self.shape = (height, width)
        self.enabled = True
        path = str(prim.GetPath())
        if depth:
            # RoboLab uses a tiled product for each original 640x480 policy camera.
            self.product = rep.create.render_product_tiled(cameras=[path], tile_resolution=(width, height))
        else:
            self.product = rep.create.render_product(path, (width, height), name='M6_Overview')
        self.rgb = rep.annotators.get('rgb')
        self.depth = rep.annotators.get('distance_to_image_plane') if depth else None
        for annotator in (self.rgb, self.depth):
            if annotator is not None:
                annotator.attach(self.product)

    def set_enabled(self, enabled):
        if self.enabled != enabled:
            self.product.hydra_texture.set_updates_enabled(enabled)
            self.enabled = enabled

    def read(self, include_depth=True):
        color = np.asarray(self.rgb.get_data())
        if color.shape != (*self.shape, 4) or color.dtype != np.uint8:
            return None
        if self.depth is None or not include_depth:
            return color[:, :, :3], None
        depth = np.asarray(self.depth.get_data())
        if depth.shape != self.shape:
            return None
        return color[:, :, :3], depth_mm(depth)

    def close(self):
        for annotator in (self.rgb, self.depth):
            if annotator is not None:
                annotator.detach(self.product)
        self.product.destroy()


class M6Renderer:
    def __init__(self, sensors, calibration, overview):
        self.views = {}
        for role, prim in sensors.items():
            k = calibration['cameras'][role]['intrinsics']
            self.views[role] = RTXView(prim, k['width'], k['height'], depth=True)
        # Allocate the recorder before the first exposure. Its texture stays idle until requested.
        self.views['overview'] = RTXView(overview.GetPrim(), 960, 540, depth=False)
        self.views['overview'].set_enabled(False)
        self.revision = None

    def capture(self, render, revision, roles, include_depth):
        import omni.usd

        context = omni.usd.get_context()
        changed = self.revision != revision
        if changed:
            context.reset_renderer_accumulation()
        for role, view in self.views.items():
            view.set_enabled(role in roles)
        deadline = time.monotonic() + 45.
        while True:
            render()
            if not context.get_stage_streaming_status():
                if changed:
                    render()
                frames = {role: self.views[role].read(include_depth) for role in roles}
                if all(frame is not None for frame in frames.values()) and (
                        not changed or not include_depth or all(np.any(frames[role][1]) for role in roles if role != 'overview')):
                    self.revision = revision
                    return frames
            if time.monotonic() >= deadline:
                raise RuntimeError(f'M6 RTX camera buffers were not ready for scene revision {revision}')

    def close(self):
        for view in self.views.values():
            view.close()


def create_app(*, camera=False):
    from isaacsim import SimulationApp
    if camera:
        return SimulationApp(dict(headless=True, hide_ui=True, create_new_stage=False,
                                  disable_viewport_updates=True, multi_gpu=False, limit_cpu_threads=6,
                                  renderer='RealTimePathTracing', width=640, height=480))
    return SimulationApp(dict(headless=True, hide_ui=True,
                             disable_viewport_updates=True, multi_gpu=False, limit_cpu_threads=8,
                             renderer='RealTimePathTracing', width=640, height=480,
                             extra_args=['--/app/asyncRendering=false', '--/app/renderer/waitIdle=true',
                                         '--/app/hydraEngine/waitIdle=true', '--/omni/replicator/asyncRendering=false',
                                         '--/app/updateOrder/checkForHydraRenderComplete=1000',
                                         '--/app/useFabricSceneDelegate=true']))


def render_worker(channel, robot_usd, scene_usd):
    """Render immutable PhysX snapshots. Only the parent owns the live articulation."""
    import io
    import json
    import sys
    sys.argv = sys.argv[:1]
    app = create_app(camera=True)
    renderer = None
    exit_code = 0
    try:
        import carb
        import omni.usd
        import omni.replicator.core as rep
        from PIL import Image
        from pxr import Gf, Sdf, UsdGeom
        from .isaac_cameras import camera_rig
        from .isaac_scene import RELEASE, build_workcell
        from .rgbd_server import encode_image

        ctx = omni.usd.get_context()
        ctx.new_stage()
        settings = carb.settings.get_settings()
        for path, value in {'/app/asyncRendering': False, '/app/renderer/waitIdle': True,
                            '/app/hydraEngine/waitIdle': True, '/omni/replicator/asyncRendering': False,
                            '/app/updateOrder/checkForHydraRenderComplete': 1000, '/app/player/playSimulations': False}.items():
            settings.set(path, value)
        deadline = time.monotonic() + 40.
        while 'rtx' not in ctx.get_attached_hydra_engine_names():
            app.update()
            if time.monotonic() > deadline:
                raise RuntimeError('M6 RTX delegate did not start')
        for key, value in json.loads((RELEASE / 'resources/ATLAS_RENDER.json').read_text())['settings'].items():
            carb.settings.get_settings().set(key, value)
        stage = ctx.get_stage()
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(stage, 1.)
        build_workcell(stage, robot_usd, scene_usd)
        root = UsdGeom.Xform.Define(stage, '/World/ConfiguredScene').GetPrim()
        calibration, sensors = camera_rig(stage)
        renderer = M6Renderer(sensors, calibration, UsdGeom.Camera.Get(stage, '/World/Workcell/Overview'))
        ops = {}
        layer = None
        def render_snapshot():
            rep.orchestrator.step(delta_time=0.0, rt_subframes=1, pause_timeline=True)

        channel.send(None)
        while (sample := channel.recv()) is not None:
            scene, transforms, optics, arms, stamp, sim_time, generation, revision, roles, rgbd = sample
            if scene is not None:
                layer = Sdf.Layer.CreateAnonymous('frozen-workcell.usda')
                if not layer.ImportFromString(scene):
                    raise ValueError('Invalid simulation scene layer')
                root.GetReferences().SetReferences([Sdf.Reference(layer.identifier, '/Configuration')])
                ops.clear()
            if scene is not None:
                for path in transforms:
                    prim = stage.GetPrimAtPath(path)
                    if not prim:
                        raise ValueError(f'Physical link missing from the M6 camera stage: {path}')
                    link = UsdGeom.Xformable(prim)
                    reset = link.GetResetXformStack()
                    ops[path] = link.MakeMatrixXform()
                    if reset:
                        link.SetResetXformStack(True)
            with Sdf.ChangeBlock():
                for path, matrix in transforms.items():
                    ops[path].Set(Gf.Matrix4d(matrix.tolist()))
            images = renderer.capture(render_snapshot, revision, roles, rgbd)
            frames = {}
            for role in sensors:
                if role not in images:
                    continue
                color, mm = images[role]
                profile = calibration['cameras'][role]
                frames[role] = {'rgb_jpeg_b64': encode_image(color, 'JPEG')}
                if rgbd:
                    frames[role].update(depth_png_b64=encode_image(mm, 'PNG'), intrinsics=profile['intrinsics'],
                                        serial_number=profile['serial_number'], T_world_camera=optics[role])
            jpeg = None
            if 'overview' in images:
                buf = io.BytesIO()
                Image.fromarray(images['overview'][0]).save(buf, format='JPEG', quality=90)
                jpeg = buf.getvalue()
            channel.send((frames, jpeg, arms, stamp, sim_time, generation, revision, rgbd))
    except Exception:
        import traceback
        traceback.print_exc()
        exit_code = 1
    finally:
        channel.close()
        if renderer is not None:
            renderer.close()
        app.close(wait_for_replicator=False, exit_code=exit_code)


if __name__ == '__main__':
    import sys
    from multiprocessing.connection import Connection
    render_worker(Connection(int(sys.argv[1])), sys.argv[2] or None, sys.argv[3] or None)
