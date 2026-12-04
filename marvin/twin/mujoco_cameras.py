"""Calibrated atomic RGBD for Base; no controller or task-policy operations."""
import base64
from copy import copy
import hashlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import json
from pathlib import Path
import platform
import threading
import time
from uuid import uuid4

import mujoco
import numpy as np
from PIL import Image

from ..project_paths import resolve_calibration


OPTICAL_TO_RENDER = np.diag([1., -1., -1.])


def configure_overview(camera):
    camera.lookat[:] = [.35, 0., .65]
    camera.distance = 2.6
    camera.azimuth = 135.
    camera.elevation = -25.


def configure_lighting(spec):
    """Stable neutral illumination; no per-frame exposure or RGB postprocessing."""
    spec.visual.headlight.active = 1
    spec.visual.headlight.ambient = [.65, .65, .65]
    spec.visual.headlight.diffuse = [.35, .35, .35]
    spec.visual.headlight.specular = [.05, .05, .05]


def clock_domain_id():
    path = Path('/proc/sys/kernel/random/boot_id')
    return path.read_text().strip() if path.is_file() else platform.node()


def load_calibration(path=None):
    path = Path(path) if path else resolve_calibration()
    value = json.loads(path.read_text(encoding='utf-8-sig'))
    if set(value.get('cameras', {})) != {'head', 'left_wrist', 'right_wrist'}:
        raise ValueError('Camera calibration requires three explicit roles')
    value['revision'] = hashlib.sha256(json.dumps(value, sort_keys=True, separators=(',', ':'),
                                                 allow_nan=False).encode()).hexdigest()
    return value


def install_cameras(spec, calibration):
    for role, camera in calibration['cameras'].items():
        transform = np.asarray(camera['T_parent_rgb_m'], dtype=float)
        if (transform.shape != (4, 4) or not np.isfinite(transform).all()
                or not np.allclose(transform[3], [0, 0, 0, 1])
                or not np.allclose(transform[:3, :3].T @ transform[:3, :3], np.eye(3), atol=1e-5)
                or not np.isclose(np.linalg.det(transform[:3, :3]), 1)):
            raise ValueError('Invalid camera optical transform: ' + role)
        intrinsic = camera['intrinsics']
        width, height = intrinsic['width'], intrinsic['height']
        if (type(width) is not int or type(height) is not int or not 1 <= width <= 4096
                or not 1 <= height <= 4096 or min(intrinsic['fx'], intrinsic['fy']) <= 0):
            raise ValueError('Invalid camera resolution/focal length')
        parent = spec.worldbody if camera['parent_body'] == 'world' else spec.body(camera['parent_body'])
        if parent is None:
            raise ValueError('Camera parent body missing: ' + camera['parent_body'])
        quaternion = np.empty(4)
        mujoco.mju_mat2Quat(quaternion, (transform[:3, :3] @ OPTICAL_TO_RENDER).ravel())
        parent.add_camera(name='rgbd_' + role, pos=transform[:3, 3], quat=quaternion,
                          resolution=[width, height], sensor_size=[width, height],
                          focal_pixel=[intrinsic['fx'], intrinsic['fy']],
                          principal_pixel=[width / 2 - intrinsic['cx'] - .5,
                                           height / 2 - intrinsic['cy'] - .5], ipd=0)
        spec.visual.global_.offwidth = max(spec.visual.global_.offwidth, width)
        spec.visual.global_.offheight = max(spec.visual.global_.offheight, height)


def encode_image(array, format):
    output = io.BytesIO()
    Image.fromarray(array).save(output, format=format, **({'quality': 95} if format == 'JPEG' else {}))
    return base64.b64encode(output.getvalue()).decode('ascii')


class RGBDRenderer:
    def __init__(self, model, calibration):
        self.model, self.calibration = model, calibration
        # Depth is measured at the calibrated pixel center. MSAA depth resolve
        # selects a subpixel sample and biases slanted surfaces (see plane test).
        self.model.vis.quality.offsamples = 0
        self.renderers = {}
        self.overview = None
        self.options = mujoco.MjvOption()
        self.options.geomgroup[3] = 0

    def capture(self, data):
        mujoco.mj_forward(self.model, data)
        frames = {}
        for role, camera in self.calibration['cameras'].items():
            intrinsic = camera['intrinsics']
            size = intrinsic['height'], intrinsic['width']
            if size not in self.renderers:
                self.renderers[size] = mujoco.Renderer(self.model, height=size[0], width=size[1])
            renderer = self.renderers[size]
            renderer.disable_depth_rendering()
            renderer.update_scene(data, camera='rgbd_' + role, scene_option=self.options)
            rgb = renderer.render().copy()
            renderer.enable_depth_rendering()
            try:
                depth = renderer.render().copy()
            finally:
                renderer.disable_depth_rendering()
            far = self.model.vis.map.zfar * self.model.stat.extent
            valid = np.isfinite(depth) & (depth > 0) & (depth < min(far * .9999, 65.535))
            millimeters = np.zeros(depth.shape, dtype=np.uint16)
            millimeters[valid] = np.rint(depth[valid] * 1000).astype(np.uint16)
            index = self.model.camera('rgbd_' + role).id
            pose = np.eye(4)
            pose[:3, :3] = data.cam_xmat[index].reshape(3, 3) @ OPTICAL_TO_RENDER
            pose[:3, 3] = data.cam_xpos[index]
            frames[role] = {'rgb_jpeg_b64': encode_image(rgb, 'JPEG'),
                            'depth_png_b64': encode_image(millimeters, 'PNG'),
                            'T_world_camera': pose.tolist(), 'intrinsics': intrinsic,
                            'serial_number': camera['serial_number']}
        return frames

    def overview_jpeg(self, data):
        if self.overview is None:
            self.model.vis.global_.offwidth = max(960, self.model.vis.global_.offwidth)
            self.model.vis.global_.offheight = max(540, self.model.vis.global_.offheight)
            self.overview = mujoco.Renderer(self.model, height=540, width=960)
            self.overview_camera = mujoco.MjvCamera()
            configure_overview(self.overview_camera)
        self.overview.update_scene(data, camera=self.overview_camera, scene_option=self.options)
        output = io.BytesIO()
        Image.fromarray(self.overview.render()).save(output, format='JPEG', quality=88)
        return output.getvalue()

    def capture_overview(self, data):
        intrinsic = self.calibration['cameras']['head']['intrinsics']
        renderer = self.renderers[intrinsic['height'], intrinsic['width']]
        camera = mujoco.MjvCamera()
        configure_overview(camera)
        renderer.disable_depth_rendering()
        renderer.update_scene(data, camera=camera, scene_option=self.options)
        return encode_image(renderer.render(), 'JPEG')

    def close(self):
        for renderer in self.renderers.values():
            renderer.close()
        self.renderers.clear()
        if self.overview is not None:
            self.overview.close()


class MujocoCameraServer:
    """Latest-only physics snapshots, one GL owner, cached read-only HTTP."""
    def __init__(self, calibration, *, bind='127.0.0.1', port=8766, fps=10, scene_status=None):
        if not 1 <= fps <= 30:
            raise ValueError('RGBD fps must be within 1..30')
        self.calibration = calibration
        self.instance_id = uuid4().hex
        self.clock_domain = clock_domain_id()
        self.interval = 1. / fps
        self._next_capture = 0.
        self._condition = threading.Condition()
        self._pending = self._latest = None
        self._recording_views = None
        self._recording_until = 0.
        self._overview_until = 0.
        self._overview_frame = None
        self._closed = False
        self._error = 'waiting_for_first_frame'
        self._source_model = self._render_model = None
        self._scene_revision = None
        self._sequence = 0
        self.scene_status = scene_status
        owner = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                scene = None if owner.scene_status is None else owner.scene_status()
                if self.path == '/v1/overview.jpg':
                    with owner._condition:
                        owner._overview_until = time.monotonic() + 2.
                        frame = owner._overview_frame
                        fresh = frame and 0 <= time.monotonic() - frame[0] < 1.
                        if scene and (not scene['ready'] or not frame or frame[1] != scene['config_revision']):
                            fresh = False
                    if not fresh:
                        self.send_error(503, 'Waiting for a fresh MuJoCo overview')
                        return
                    _, _, sequence, sim_time, jpeg = frame
                    self.send_response(200)
                    self.send_header('Content-Type', 'image/jpeg')
                    self.send_header('Content-Length', str(len(jpeg)))
                    self.send_header('Cache-Control', 'no-store')
                    self.send_header('X-Mujoco-Instance', owner.instance_id)
                    self.send_header('X-Mujoco-Sequence', str(sequence))
                    self.send_header('X-Mujoco-Time', str(sim_time))
                    self.end_headers()
                    self.wfile.write(jpeg)
                    return
                with owner._condition:
                    if self.path == '/v1/health':
                        body = {'ok': owner._latest is not None, 'source': 'mujoco', 'error': owner._error,
                                'simulation_instance_id': owner.instance_id, 'clock_domain_id': owner.clock_domain}
                    elif self.path == '/v1/calibration':
                        body = {'ok': True, **owner.calibration}
                    elif self.path == '/v1/recording-views':
                        now = time.monotonic()
                        if now >= owner._recording_until:
                            owner._recording_views = None
                        owner._recording_until = now + 2.
                        body = owner._recording_views or {'ok': False, 'error': 'waiting_for_recording_views'}
                    elif self.path == '/v1/frames':
                        body = owner._latest or {'ok': False, 'error': owner._error}
                    else:
                        self.send_error(404)
                        return
                    if scene is not None and self.path != '/v1/calibration':
                        source = body if self.path == '/v1/recording-views' else (owner._latest or {})
                        revision = source.get('configuration_revision')
                        if not scene['ready'] or revision != scene['config_revision']:
                            body = {'ok':False, 'error':'scene_revision_not_rendered'}
                encoded = json.dumps(body, separators=(',', ':'), allow_nan=False).encode()
                self.send_response(200 if body['ok'] else 503)
                self.send_header('Content-Type', 'application/json')
                self.send_header('Content-Length', str(len(encoded)))
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                self.wfile.write(encoded)

            def log_message(self, *args):
                pass

        self._http = ThreadingHTTPServer((bind, port), Handler)
        self._worker = threading.Thread(target=self._render, name='mujoco-rgbd', daemon=True)
        self._http_worker = threading.Thread(target=self._http.serve_forever, name='mujoco-rgbd-http', daemon=True)

    def start(self):
        self._worker.start()
        self._http_worker.start()
        return self

    def offer(self, model, data, scene_revision, *, configuration_revision=None):
        now = time.monotonic()
        if now < self._next_capture:
            return
        self._next_capture = now + self.interval
        if model is not self._source_model or scene_revision != self._scene_revision:
            self._source_model = model
            self._scene_revision = scene_revision
            self._render_model = copy(model)
            with self._condition:
                self._latest = self._overview_frame = self._recording_views = None
        frozen = mujoco.MjData(self._render_model)
        mujoco.mj_copyData(frozen, self._render_model, data)
        stamp = time.monotonic_ns() // 1000
        with self._condition:
            self._pending = self._render_model, frozen, stamp, scene_revision, configuration_revision
            self._condition.notify()

    def _render(self):
        renderer = None
        try:
            while True:
                with self._condition:
                    self._condition.wait_for(lambda: self._closed or self._pending is not None)
                    if self._closed:
                        return
                    model, data, stamp, revision, configuration_revision = self._pending
                    self._pending = None
                    record = time.monotonic() < self._recording_until
                try:
                    if renderer is None or renderer.model is not model:
                        if renderer:
                            renderer.close()
                        renderer = RGBDRenderer(model, self.calibration)
                    frames = renderer.capture(data)
                    arms = {}
                    for arm, side in [('A', 'L'), ('B', 'R')]:
                        names = [f'Joint{i}_{side}' for i in range(1, 8)]
                        if all(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name) >= 0 for name in names):
                            q = [float(data.qpos[model.joint(name).qposadr[0]]) for name in names]
                            grip = model.joint('grip' + side + '_finger_joint')
                            arms[arm] = {'joints_deg': np.degrees(q).tolist(),
                                         'gripper_position_rad': float(data.qpos[grip.qposadr[0]])}
                    self._sequence += 1
                    body = {'ok': True, 'version': 1, 'source': 'mujoco',
                            'simulation_instance_id': self.instance_id,
                            'frame_set_id': self.instance_id + ':' + str(self._sequence),
                            'sequence': self._sequence, 'capture_us': stamp, 'simulation_time_s': float(data.time),
                            'clock_domain_id': self.clock_domain, 'scene_revision': revision,
                            'configuration_revision': configuration_revision,
                            'calibration_revision': self.calibration['revision'], 'arms': arms, 'cameras': frames}
                    recording = None
                    if record:
                        try:
                            views = {role: frame['rgb_jpeg_b64'] for role, frame in frames.items()}
                            views['overview'] = renderer.capture_overview(data)
                            recording = {'ok': True, 'views': views, 'sequence': self._sequence,
                                         'capture_us': stamp, 'clock_domain_id': self.clock_domain,
                                         'simulation_instance_id': self.instance_id,
                                         'configuration_revision': configuration_revision}
                        except Exception as error:
                            recording = {'ok': False, 'error': str(error)}
                    with self._condition:
                        if model is self._render_model and revision == self._scene_revision:
                            self._latest, self._error = body, ''
                            self._recording_views = recording
                    if time.monotonic() < self._overview_until:
                        try:
                            jpeg = renderer.overview_jpeg(data)
                        except Exception:
                            jpeg = None
                        with self._condition:
                            if model is self._render_model and revision == self._scene_revision:
                                self._overview_frame = ((stamp / 1e6, configuration_revision, self._sequence,
                                                         float(data.time), jpeg) if jpeg else None)
                except Exception as error:
                    with self._condition:
                        self._latest, self._error = None, str(error)
                        self._recording_views = None
        finally:
            if renderer:
                renderer.close()

    def close(self):
        with self._condition:
            self._closed = True
            self._condition.notify_all()
        self._http.shutdown()
        self._http.server_close()
        self._http_worker.join(timeout=3)
        self._worker.join(timeout=10)
        if self._worker.is_alive():
            raise RuntimeError('RGBD renderer did not stop')
