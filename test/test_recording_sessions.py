import unittest
from unittest.mock import patch
from urllib.error import HTTPError
from urllib.request import ProxyHandler, Request, build_opener

from marvin.twin.rgbd_server import RGBDServer


class RecordingSessionTests(unittest.TestCase):
    def test_stalled_reader_and_explicit_release(self):
        server = RGBDServer({'revision': 'test'}, port=0, source='test').start()
        self.addCleanup(server.close)
        url = f'http://127.0.0.1:{server._http.server_port}/v1/recording-views'
        opener = build_opener(ProxyHandler({}))

        def request(owner=None, *, end=False):
            headers = {'X-Recording-Id': owner} if owner else {}
            message = Request(url + ('/end' if end else ''), headers=headers, method='POST' if end else 'GET')
            try:
                response = opener.open(message, timeout=2)
            except HTTPError as error:
                response = error
            with response:
                return response.status

        first, second = 'a' * 32, 'b' * 32
        # There is no renderer in this fixture. A 503 read still requests new frames.
        with patch('marvin.twin.rgbd_server.time') as clock:
            clock.monotonic.return_value = 100.
            self.assertEqual(request(first), 503)
            clock.monotonic.return_value = 104.5
            self.assertGreater(server._recording_until, clock.monotonic())
            self.assertEqual(request(second), 409)
            self.assertEqual(request(second, end=True), 204)
            self.assertGreater(server._recording_until, clock.monotonic())
            self.assertEqual(request(first, end=True), 204)
            self.assertLessEqual(server._recording_until, clock.monotonic())
            self.assertEqual(request(), 503)
            self.assertEqual(server._recording_until, 106.5)
            self.assertEqual(request(second), 503)
            self.assertEqual(server._recording_until, 112.5)
            clock.monotonic.return_value = 113.
            self.assertEqual(request(first), 503)
            self.assertEqual(request(second, end=True), 204)
            self.assertEqual(server._recording_until, 121.)
