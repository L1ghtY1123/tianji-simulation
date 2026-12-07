"""Calibrated, synchronized RGBD transport shared by the physics backends."""
import base64
from collections import deque
import hashlib
from http.server import ThreadingHTTPServer
import io
import json
from pathlib import Path
import platform
import re
import threading
import time
from uuid import uuid4

from PIL import Image

from ..project_paths import resolve_calibration
from .base_peer import BaseRequestHandler


def clock_domain_id():
    path = Path('/proc/sys/kernel/random/boot_id')
    return path.read_text().strip() if path.is_file() else platform.node()


def load_calibration(path=None):
    path = Path(path) if path else resolve_calibration()
    return versioned_calibration(json.loads(path.read_text(encoding='utf-8-sig')))


def versioned_calibration(value):
    if set(value.get('cameras', {})) != {'head', 'left_wrist', 'right_wrist'}:
        raise ValueError('Camera calibration requires three explicit roles')
    value['revision'] = hashlib.sha256(json.dumps(value, sort_keys=True, separators=(',', ':'),
                                                 allow_nan=False).encode()).hexdigest()
    return value


def encode_image(array, format):
    output = io.BytesIO()
    Image.fromarray(array).save(output, format=format, **({'quality': 95} if format == 'JPEG' else {}))
    return base64.b64encode(output.getvalue()).decode('ascii')


class RGBDServer:
    """Serve synchronized camera measurements from one simulation instance to Base."""
    def __init__(self, calibration, *, bind='127.0.0.1', port=8766, fps=10, scene_status=None, source):
        if not 1 <= fps <= 30:
            raise ValueError('RGBD fps must be within 1..30')
        self.source = source
        self.calibration = calibration
        self.instance_id = uuid4().hex
        self.clock_domain = clock_domain_id()
        self.interval = 1. / fps
        self._next_capture = 0.
        self._frame_requested = False
        self._condition = threading.Condition()
        self._latest = None
        self._recording_views = None
        self._recording_history = deque(maxlen=64)  # bounded ring of real, synchronized JPEG exposures
        self._overview_requested = False
        self._recording_id = None
        self._session_until = 0.
        self._preview_recording_until = 0.
        self._overview_until = 0.
        self._overview_frame = None
        self._closed = False
        self._error = 'waiting_for_first_frame'
        self._sequence = 0
        self._last_exposure = None
        self.scene_status = scene_status
        owner = self

        class Handler(BaseRequestHandler):
            def do_POST(self):
                if self.path != '/v1/recording-views/end':
                    self.send_error(404)
                    return
                recording_id = self.headers.get('X-Recording-Id', '')
                if not re.fullmatch('[0-9a-f]{32}', recording_id):
                    self.send_error(400, 'Invalid recording ID')
                    return
                with owner._condition:
                    if recording_id == owner._recording_id:
                        owner._recording_id = None
                        owner._session_until = 0.
                self.send_response(204)
                self.end_headers()

            def do_GET(self):
                scene = None if owner.scene_status is None else owner.scene_status()
                if self.path == '/v1/overview.jpg':
                    with owner._condition:
                        owner._overview_requested = True
                        owner._overview_until = time.monotonic() + 2.
                        frame = owner._overview_frame
                        fresh = frame and 0 <= time.monotonic() - frame[0] < 1.
                        if scene and (not scene['ready'] or not frame or frame[1] != scene['config_revision']):
                            fresh = False
                    if not fresh:
                        self.send_error(503, 'Waiting for a fresh simulation overview')
                        return
                    _, _, sequence, sim_time, jpeg = frame
                    self.send_response(200)
                    self.send_header('Content-Type', 'image/jpeg')
                    self.send_header('Content-Length', str(len(jpeg)))
                    self.send_header('Cache-Control', 'no-store')
                    self.send_header('X-Simulation-Backend', owner.source)
                    # Header names are part of the original Base overview contract.
                    self.send_header('X-Mujoco-Instance', owner.instance_id)
                    self.send_header('X-Mujoco-Sequence', str(sequence))
                    self.send_header('X-Mujoco-Time', str(sim_time))
                    self.end_headers()
                    self.wfile.write(jpeg)
                    return
                with owner._condition:
                    if self.path == '/v1/health':
                        body = {'ok': owner._latest is not None, 'source': owner.source, 'error': owner._error,
                                'simulation_instance_id': owner.instance_id, 'clock_domain_id': owner.clock_domain,
                                'scene_revision': (owner._latest or {}).get('scene_revision'),
                                'calibration_revision': owner.calibration['revision'],
                                'last_exposure': owner._last_exposure,
                                'rgbd_sequence': (owner._latest or {}).get('sequence')}
                    elif self.path == '/v1/calibration':
                        body = {'ok': True, **owner.calibration}
                    elif self.path == '/v1/recording-views':
                        now = time.monotonic()
                        cursor = self.headers.get('X-Recording-After-Sequence')
                        if cursor is not None and (not cursor.isascii() or not cursor.isdecimal() or len(cursor) > 19):
                            self.send_error(400, 'Invalid recording sequence')
                            return
                        recording_id = self.headers.get('X-Recording-Id')
                        if recording_id is not None and not re.fullmatch('[0-9a-f]{32}', recording_id):
                            self.send_error(400, 'Invalid recording ID')
                            return
                        if recording_id and now < owner._session_until and recording_id != owner._recording_id:
                            self.send_error(409, 'Another recording session is active')
                            return
                        if now >= owner._recording_until:
                            owner._recording_views = None
                        if recording_id:
                            owner._recording_id = recording_id
                            owner._session_until = now + 8.
                        else:
                            owner._preview_recording_until = now + 2.
                        body = owner._recording_views or {'ok': False, 'error': 'waiting_for_recording_views'}
                        if cursor is not None:
                            if body['ok']:
                                cursor = int(cursor)
                                # The live packet still certifies device identity, freshness and scene revision.
                                previous = next((frame for frame in owner._recording_history
                                                 if cursor < frame['sequence'] < body['sequence']), None)
                                if previous is not None:
                                    body = {**body, 'next_recorded': previous}
                    elif self.path == '/v1/frames':
                        earliest = time.monotonic_ns() // 1000 - int(owner.interval * 1e6)
                        def fresh():
                            packet = owner._latest or {}
                            return (packet.get('capture_us', 0) >= earliest and
                                    (scene is None or packet.get('configuration_revision') == scene['config_revision']))
                        if not fresh():
                            owner._frame_requested = True
                            owner._condition.notify_all()
                            owner._condition.wait_for(lambda: owner._closed or fresh(), timeout=1.)
                        if fresh() and not owner._closed:
                            body = owner._latest
                        else:
                            body = {'ok': False, 'error': owner._error or 'fresh_frame_unavailable'}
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
        self._http_worker = threading.Thread(target=self._http.serve_forever, name=source+'-rgbd-http', daemon=True)

    @property
    def _recording_until(self):
        return max(self._session_until, self._preview_recording_until)

    def start(self):
        self._http_worker.start()
        return self

    def begin_exposure(self, stamp, sim_time):
        self._sequence += 1
        self._last_exposure = {'sequence': self._sequence, 'capture_us': stamp, 'simulation_time_s': float(sim_time)}

    def frame_packet(self, frames, arms, stamp, sim_time, revision, configuration_revision):
        self.begin_exposure(stamp, sim_time)
        return {'ok': True, 'version': 1, 'source': self.source, 'simulation_instance_id': self.instance_id,
                'frame_set_id': f'{self.instance_id}:{self._sequence}', 'sequence': self._sequence,
                'capture_us': stamp, 'simulation_time_s': float(sim_time), 'clock_domain_id': self.clock_domain,
                'scene_revision': revision, 'configuration_revision': configuration_revision,
                'calibration_revision': self.calibration['revision'], 'arms': arms, 'cameras': frames}

    def publish_recording(self, packet):
        # Called under the publication lock, after the complete exposure has been encoded.
        self._recording_views = packet
        if packet and packet.get('ok'):
            self._recording_history.append(packet)

    def recording_packet(self, frames, overview, stamp, configuration_revision):
        return {'ok': True, 'views': {**{role: frame['rgb_jpeg_b64'] for role, frame in frames.items()},
                                      'overview': overview},
                'sequence': self._sequence, 'capture_us': stamp, 'clock_domain_id': self.clock_domain,
                'simulation_instance_id': self.instance_id, 'configuration_revision': configuration_revision}

    def close(self):
        with self._condition:
            self._closed = True
            self._condition.notify_all()
        self._http.shutdown()
        self._http.server_close()
        self._http_worker.join(timeout=3)
