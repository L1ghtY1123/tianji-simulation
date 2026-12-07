import base64
import io
import json
import time
import unittest
from urllib.error import HTTPError
from urllib.request import ProxyHandler, build_opener

import mujoco
import numpy as np
from PIL import Image

from marvin.twin.mujoco_cameras import MujocoCameraServer, RGBDRenderer, install_cameras


class CalibratedRGBDTests(unittest.TestCase):
    def test_cached_frames_wait_for_applied_and_rendered_scene(self):
        scene = dict(ready=True, config_revision=4)
        server = MujocoCameraServer({'revision': 'calibration'}, port=0, scene_status=lambda: dict(scene)).start()
        opener = build_opener(ProxyHandler({}))
        origin = f'http://127.0.0.1:{server._http.server_port}'

        def read(path):
            try:
                response = opener.open(origin+'/v1/'+path, timeout=2)
            except HTTPError as error:
                response = error
            with response:
                return response.status, json.load(response)

        try:
            with server._condition:
                server._latest = server.frame_packet({}, {}, time.monotonic_ns() // 1000, 0., '1:4', 4)
            self.assertEqual(read('frames')[0], 200)
            scene.update(ready=False, config_revision=5)
            self.assertEqual(read('frames')[0], 503)
            self.assertEqual(read('health')[0], 503)
            self.assertEqual(read('calibration')[0], 200)
            scene['ready'] = True
            self.assertEqual(read('frames')[0], 503)
            with server._condition:
                server._latest = server.frame_packet({}, {}, time.monotonic_ns() // 1000, 0., '1:5', 5)
            self.assertEqual(read('frames'), (200, server._latest))
            self.assertEqual(read('health')[0], 200)
        finally:
            server.close()

    def test_stable_lighting_improves_visibility_without_changing_depth(self):
        from marvin.twin.mujoco_cameras import configure_lighting

        spec = mujoco.MjSpec()
        spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[2, 2, .1],
                               pos=[0, 0, 2], rgba=[.5, .5, .5, 1])
        calibration = {'cameras': {'head': {
            'parent_body': 'world', 'T_parent_rgb_m': np.eye(4).tolist(),
            'serial_number': 'head', 'intrinsics': {
                'fx': 60., 'fy': 60., 'cx': 31.5, 'cy': 23.5, 'width': 64, 'height': 48}}}}
        install_cameras(spec, calibration)
        frames = []
        for adjusted in (False, True):
            if adjusted:
                configure_lighting(spec)
            model = spec.compile()
            renderer = RGBDRenderer(model, calibration)
            try:
                frames.append(renderer.capture(mujoco.MjData(model))['head'])
            finally:
                renderer.close()
        rgb = [np.asarray(Image.open(io.BytesIO(base64.b64decode(frame['rgb_jpeg_b64'])))) for frame in frames]
        self.assertGreater(float(rgb[1].mean()) - float(rgb[0].mean()), 30.)
        self.assertGreater(float(rgb[1].mean()), 100.)
        self.assertLess(float(rgb[1].max()), 240.)
        self.assertEqual(frames[0]['depth_png_b64'], frames[1]['depth_png_b64'])

    def test_noncentral_principal_point_matches_analytic_tilted_plane(self):
        spec = mujoco.MjSpec()
        angle = .24
        spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[5, 5, .1], pos=[0, 0, 2],
            quat=[np.cos(angle / 2), 0, np.sin(angle / 2), 0])
        calibration = {'cameras': {'head': {
            'camera_id': '3', 'parent_body': 'world', 'T_parent_rgb_m': np.eye(4).tolist(),
            'serial_number': 'mujoco-head', 'intrinsics': {
                'fx': 60., 'fy': 63., 'cx': 27.2, 'cy': 19.7, 'width': 64, 'height': 48}}}}
        install_cameras(spec, calibration)
        model = spec.compile()
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        renderer = RGBDRenderer(model, calibration)
        try:
            frame = renderer.capture(data)['head']
        finally:
            renderer.close()
        depth = np.asarray(Image.open(io.BytesIO(base64.b64decode(frame['depth_png_b64'])))) * .001
        expected = (2 * np.cos(angle) - .1) / (np.cos(angle) + np.sin(angle) * (np.arange(64) - 27.2) / 60.)
        np.testing.assert_allclose(depth[24], expected, atol=.0006)

    def test_registered_metric_depth_and_one_frame_group(self):
        spec = mujoco.MjSpec()
        spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[1, 1, .1], pos=[0, 0, 2])
        calibration = {'cameras': {role: {
            'camera_id': ident, 'parent_body': 'world', 'T_parent_rgb_m': np.eye(4).tolist(),
            'serial_number': 'mujoco-' + role, 'intrinsics': {
                'fx': 60., 'fy': 63., 'cx': 31.2, 'cy': 23.7, 'width': 64, 'height': 48}}
            for ident, role in [('1', 'right_wrist'), ('2', 'left_wrist'), ('3', 'head')]}}
        install_cameras(spec, calibration)
        model = spec.compile()
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        renderer = RGBDRenderer(model, calibration)
        try:
            frames = renderer.capture(data)
        finally:
            renderer.close()
        self.assertEqual(set(frames), {'head', 'left_wrist', 'right_wrist'})
        for frame in frames.values():
            depth = np.asarray(Image.open(io.BytesIO(base64.b64decode(frame['depth_png_b64']))))
            self.assertEqual(depth.shape, (48, 64))
            self.assertAlmostEqual(float(depth[24, 32]) * .001, 1.9, places=3)
            np.testing.assert_allclose(frame['T_world_camera'], np.eye(4), atol=1e-6)


if __name__ == '__main__':
    unittest.main()
