"""Freeze physical M6 exposures and render them in an independent Kit process."""
import base64
from concurrent.futures import ThreadPoolExecutor
import json
import logging
import multiprocessing
from pathlib import Path
import subprocess
import sys
import threading
import time

import numpy as np
from pxr import UsdGeom, UsdPhysics

from .isaac_scene import ARTICULATION, RELEASE, ROBOT
from .rgbd_server import RGBDServer, versioned_calibration

OPTICAL_TO_USD = np.diag([1., -1., -1., 1.])
LOG = logging.getLogger(__name__)


def camera_rig(stage):
    resources = RELEASE / 'resources'
    profiles = json.loads((resources / 'CAMERAS.json').read_text())
    paths = json.loads((resources / 'CAMERA_PRIMS.json').read_text())
    cameras, sensors = {}, {}
    transforms = UsdGeom.XformCache()
    for role, camera_id in (('right_wrist', '1'), ('left_wrist', '2'), ('head', '3')):
        profile = profiles[role]
        path = ROBOT + paths[role].removeprefix('/World')
        prim = stage.GetPrimAtPath(path)
        if not prim or not prim.IsA(UsdGeom.Camera):
            raise ValueError(f'M6 is missing its {role} camera at {path}')
        mount = (stage.GetPrimAtPath(ARTICULATION + '/Link_Base') if role == 'head'
                 else prim.GetParent())
        if not mount or mount.GetName() != profile['mount_link']:
            raise ValueError(f'M6 camera mount differs from its release calibration for {role}')
        mount_pose = np.asarray(transforms.GetLocalToWorldTransform(mount)).T
        camera_pose = np.asarray(transforms.GetLocalToWorldTransform(prim)).T @ OPTICAL_TO_USD
        if not np.allclose(np.linalg.solve(mount_pose, camera_pose), profile['T_mount_optical'],
                           rtol=0., atol=1e-6):
            raise ValueError(f'M6 USD and camera calibration disagree for {role}')
        k, (width, height) = profile['K'], profile['resolution']
        cameras[role] = dict(camera_id=camera_id, parent_body='world' if role == 'head' else mount.GetName(),
                             T_parent_rgb_m=profile['T_mount_optical'], projection_model='ideal_pinhole',
                             serial_number='isaac-' + role, source_serial_number=profile['source_serial'],
                             intrinsics=dict(width=width, height=height, fx=k[0][0], fy=k[1][1],
                                             cx=k[0][2], cy=k[1][2]))
        sensors[role] = prim
    calibration = versioned_calibration(dict(schema_version=1, calibration_id=RELEASE.name, cameras=cameras))
    return calibration, sensors


class IsaacCameras(RGBDServer):
    def __init__(self, stage, *, robot_usd, scene_usd, environment, **options):
        calibration, self.sensors = camera_rig(stage)
        super().__init__(calibration, source='isaac', **options)
        self.stage = stage
        self.channel, child = multiprocessing.Pipe()
        assets = [str(Path(path).resolve()) if path else '' for path in (robot_usd, scene_usd)]
        self.worker = subprocess.Popen(
            [sys.executable, '-m', 'marvin.twin.isaac_render', str(child.fileno()), *assets],
            pass_fds=(child.fileno(),), env=environment, cwd=Path(__file__).resolve().parents[2])
        child.close()
        self.sender = ThreadPoolExecutor(max_workers=1, thread_name_prefix="isaac-camera-send")
        self.available = threading.Event()
        self.links = []
        self.sent_revision = None
        self.receiver = threading.Thread(target=self._receive, name='isaac-exposures', daemon=True)
        self.receiver.start()

    def _receive(self):
        try:
            while True:
                result = self.channel.recv()
                if result is not None:
                    frames, overview, arms, stamp, sim_time, generation, revision, rgbd = result
                    with self._condition:
                        if rgbd:
                            self._latest = self.frame_packet(frames, arms, stamp, sim_time,
                                                             f'{generation}:{revision}', revision)
                        else:
                            self.begin_exposure(stamp, sim_time)
                        self._error = ''
                        if overview is not None:
                            if frames:
                                self.publish_recording(self.recording_packet(
                                    frames, base64.b64encode(overview).decode('ascii'), stamp, revision))
                            self._overview_frame = (stamp / 1e6, revision, self._sequence, sim_time, overview)
                        self._condition.notify_all()
                self.available.set()
        except (EOFError, OSError):
            self.available.clear()
            with self._condition:
                self._latest = self._recording_views = self._overview_frame = None
                self._error = 'isaac_renderer_stopped'
                self._condition.notify_all()
            if not self._closed:
                LOG.error('Isaac camera process stopped')

    def capture(self, world, arms, editor):
        now = time.monotonic()
        if now < self._next_capture or not self.available.is_set():
            return
        # A camera or HTTP worker may still be publishing. Keep its requests for the next tick.
        if not self._condition.acquire(blocking=False):
            return
        try:
            changed = self.sent_revision != editor.revision
            rgbd = changed or self._frame_requested
            recording = now < self._recording_until
            preview = self._overview_requested and now < self._overview_until
            roles = tuple(self.sensors) if rgbd or recording else ()
            if preview or recording:
                roles += ('overview',)
            if not (rgbd or roles):
                return
            self._frame_requested = self._overview_requested = False
        finally:
            self._condition.release()
        self.available.clear()
        self._next_capture = now + self.interval
        layer = None
        if changed:
            self.links = [(str(prim.GetPath()), UsdGeom.Xformable(prim)) for prim in self.stage.Traverse()
                          if prim.HasAPI(UsdPhysics.RigidBodyAPI)
                          and UsdPhysics.RigidBodyAPI(prim).GetRigidBodyEnabledAttr().Get() is not False]
            layer = editor.layer.ExportToString()
            self.sent_revision = editor.revision
        stamp = time.monotonic_ns() // 1000
        transforms = {path: np.asarray(link.GetLocalTransformation()).copy() for path, link in self.links}
        optics = {}
        if rgbd:
            cache = UsdGeom.XformCache()
            optics = {role: (np.asarray(cache.GetLocalToWorldTransform(prim)).T @ OPTICAL_TO_USD).tolist()
                      for role, prim in self.sensors.items()}
        # The ready event admits one snapshot, including while its writer is blocked in the OS.
        sample = (layer, transforms, optics, arms, stamp, world.current_time,
                  editor.generation, editor.revision, roles, rgbd)
        self.sender.submit(self._send, sample)

    def _send(self, sample):
        try:
            self.channel.send(sample)
        except (EOFError, OSError):
            self.available.clear()

    def close(self):
        super().close()
        self.sender.submit(self._send, None)
        try:
            self.worker.wait(timeout=15)
        except subprocess.TimeoutExpired:
            self.worker.terminate()
            try:
                self.worker.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.worker.kill()
                self.worker.wait()
        self.sender.shutdown(wait=True)
        self.channel.close()
        self.receiver.join(timeout=2)
