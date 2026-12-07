"""Depth transport for the native RTX distance-to-image-plane annotator."""
from concurrent.futures import ThreadPoolExecutor
import importlib
import json
from multiprocessing.connection import Connection
import os
from pathlib import Path
import runpy
import sys
import time
import unittest
from unittest.mock import Mock, patch
from urllib.error import HTTPError
from urllib.request import urlopen
import numpy as np

from marvin.twin.isaac_render import M6Renderer, RTXView, depth_mm
from marvin.twin.rgbd_server import RGBDServer


class IsaacOpticalDepth(unittest.TestCase):
    def test_axial_meters_to_registered_z16(self):
        meters = np.array([[np.nan, np.inf, -1., 0.], [.5024, .6528, 65.535, 66.]], np.float32)
        result = depth_mm(meters)
        np.testing.assert_array_equal(result, [[0, 0, 0, 0], [502, 653, 65535, 0]])
        self.assertEqual(result.dtype, np.uint16)

    def test_recording_reads_only_color(self):
        view = RTXView.__new__(RTXView)
        view.shape = (2, 4)
        view.rgb = Mock()
        view.rgb.get_data.return_value = np.ones((2, 4, 4), np.uint8)
        view.depth = Mock()
        colors, depth = view.read(include_depth=False)
        self.assertEqual(colors.shape, (2, 4, 3))
        self.assertIsNone(depth)
        view.depth.get_data.assert_not_called()

    def test_isaac_launcher_uses_headless_physics_with_gui_flag(self):
        kit = Mock()
        bridge = Mock()
        launcher = Path(__file__).resolve().parents[1] / 'scripts/run_digital_twin.py'
        with patch.object(sys, 'argv', [str(launcher), '--backend', 'isaac', '--gui']), \
                patch.object(sys, 'path', list(sys.path)), \
                patch.dict(sys.modules, {'isaacsim': kit, 'marvin.twin.isaac_bridge': bridge}):
            runpy.run_path(str(launcher), run_name='__main__')
        bridge.run.assert_called_once()
        config = kit.SimulationApp.call_args.args[0]
        self.assertTrue(config['headless'] and config['disable_viewport_updates'])

    def test_blocked_render_pipe_does_not_hold_the_physics_tick(self):
        # Keep a real pipe open without reading. No GPU or controller is needed.
        usd = Mock()
        usd.UsdGeom.XformCache.return_value.GetLocalToWorldTransform.return_value = np.eye(4)
        with patch.dict(sys.modules, {'pxr': usd, 'marvin.twin.isaac_scene': Mock()}):
            cameras = importlib.import_module('marvin.twin.isaac_cameras')
        rig = {role: role for role in ('head', 'left_wrist', 'right_wrist')}
        peers = []

        def start_camera_process(command, *, pass_fds, **options):
            peer = Connection(os.dup(pass_fds[0]))
            peers.append(peer)
            peer.send(None)  # Renderer readiness handshake.
            return Mock()

        stage = Mock()
        stage.Traverse.return_value = ()
        editor = Mock(revision=1, generation=1)
        editor.layer.ExportToString.return_value = 'x' * (4 * 1024 * 1024)
        with patch.object(cameras, 'camera_rig', return_value=({'revision': 'test'}, rig)), \
                patch.object(cameras.subprocess, 'Popen', side_effect=start_camera_process):
            device = cameras.IsaacCameras(stage, robot_usd=None, scene_usd=None, environment=None, port=0).start()
        with ThreadPoolExecutor(1) as physics:
            try:
                self.assertTrue(device.available.wait(2))
                with device._condition:
                    skipped = physics.submit(device.capture, Mock(current_time=.02), {}, editor)
                    skipped.result(timeout=.5)
                    self.assertFalse(peers[0].poll())
                tick = physics.submit(device.capture, Mock(current_time=.04), {}, editor)
                self.assertTrue(peers[0].poll(2))
                tick.result(timeout=.5)
            finally:
                peers[0].close()
                device.close()

    def test_request_updates_only_visible_views_and_recording_gets_four(self):
        rig = {role: role for role in ('head', 'left_wrist', 'right_wrist')}
        profiles = {role: {'intrinsics': {'width': 640, 'height': 480}} for role in rig}
        overview = Mock()
        overview.GetPrim.return_value = 'overview'
        omni = Mock()
        omni.usd.get_context.return_value.get_stage_streaming_status.return_value = False
        products = {}

        def make_view(prim, *size, depth):
            view = RTXView.__new__(RTXView)
            view.product = Mock()
            view.enabled = True
            view.read = Mock(return_value=(None, np.ones(1) if depth else None))
            products[prim] = view
            return view

        with patch.dict(sys.modules, {'omni': omni, 'omni.usd': omni.usd}), \
                patch('marvin.twin.isaac_render.RTXView', side_effect=make_view):
            renderer = M6Renderer(rig, {'cameras': profiles}, overview)
            self.assertEqual(set(products), {*rig, 'overview'})
            products['overview'].product.hydra_texture.set_updates_enabled.assert_called_once_with(False)
            render = Mock()
            self.assertEqual(set(renderer.capture(render, 1, tuple(rig), True)), set(rig))
            products['overview'].read.assert_not_called()
            self.assertFalse(products['overview'].enabled)
            recording = (*rig, 'overview')
            self.assertEqual(set(renderer.capture(render, 1, recording, False)), set(recording))
            self.assertEqual(set(renderer.capture(render, 1, ('overview',), False)), {'overview'})
            for role in rig:
                products[role].product.hydra_texture.set_updates_enabled.assert_called_with(False)
            renderer.capture(render, 1, tuple(rig), True)
            products['overview'].product.hydra_texture.set_updates_enabled.assert_called_with(False)
            for role in rig:
                products[role].product.hydra_texture.set_updates_enabled.assert_called_with(True)

    def test_health_is_passive_and_rgbd_request_waits_for_an_exposure(self):
        camera = RGBDServer({'revision': 'cal'}, port=0, source='isaac').start()
        uri = f'http://127.0.0.1:{camera._http.server_port}/v1'
        def get(path):
            with urlopen(uri + path, timeout=2) as response:
                return json.load(response)

        def publish(stamp, sim_time):
            with camera._condition:
                camera._latest = camera.frame_packet({}, {}, stamp, sim_time, '1:3', 3)
                camera._condition.notify_all()

        try:
            publish(time.monotonic_ns() // 1000 - 2_000_000, 0.)
            self.assertEqual(get('/health')['last_exposure']['sequence'], 1)
            self.assertFalse(camera._frame_requested)
            with ThreadPoolExecutor(1) as reads:
                pending = reads.submit(get, '/frames')
                with camera._condition:
                    self.assertTrue(camera._condition.wait_for(lambda: camera._frame_requested, timeout=1.))
                self.assertFalse(pending.done())
                stamp = time.monotonic_ns() // 1000
                publish(stamp, .02)
                self.assertEqual(pending.result()['capture_us'], stamp)
            self.assertEqual(get('/health')['rgbd_sequence'], 2)
        finally:
            camera.close()

    def test_expired_group_on_timeout_is_unavailable(self):
        camera = RGBDServer({'revision': 'cal'}, port=0, source='isaac').start()
        try:
            with camera._condition:
                expired = time.monotonic_ns() // 1000 - 2_000_000
                camera._latest = camera.frame_packet({}, {}, expired, 0., '1:3', 3)
                camera._error = ''
            with self.assertRaises(HTTPError) as response:
                urlopen(f'http://127.0.0.1:{camera._http.server_port}/v1/frames', timeout=3)
            self.assertEqual(response.exception.code, 503)
            with response.exception as error:
                self.assertEqual(json.load(error)['error'], 'fresh_frame_unavailable')
        finally:
            camera.close()
