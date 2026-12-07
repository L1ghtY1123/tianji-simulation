"""Private Simulation administration endpoint; no dependency on a running Base."""
import json
from contextlib import nullcontext
from http.server import ThreadingHTTPServer
import threading

from .base_peer import BaseRequestHandler
from .scene_state import SceneState

MAX_BODY_BYTES = 32*1024*1024


class SceneServer:
    def __init__(self, root, *, bind='127.0.0.1', port=8767, edit_guard=nullcontext,
                 initial_configuration=None, environment_object_ids=()):
        self.state = SceneState(root, initial_configuration, environment_object_ids=environment_object_ids)
        state = self.state

        class Handler(BaseRequestHandler):
            def log_message(self, *args):
                pass

            def respond(self, status, payload):
                data = json.dumps(payload,allow_nan=False).encode()
                self.send_response(status)
                self.send_header('Content-Type','application/json')
                self.send_header('Content-Length',str(len(data)))
                self.end_headers()
                self.wfile.write(data)

            def do_GET(self):
                if self.path in ('/v1/scene','/v1/health'):
                    value = state.snapshot()
                    self.respond(503 if self.path == '/v1/health' and not value['ready'] else 200,value)
                else:
                    self.respond(404,dict(ok=False,message='unknown scene route'))

            def do_POST(self):
                try:
                    length = int(self.headers.get('Content-Length','0'))
                    if not 0 < length <= MAX_BODY_BYTES:
                        raise ValueError('scene request is empty or exceeds 32 MiB')
                    payload = json.loads(self.rfile.read(length))
                    if self.path == '/v1/scene/config':
                        if not isinstance(payload,dict) or set(payload) != {'configuration','expected_revision'}:
                            raise ValueError('configuration and expected_revision are required')
                        with edit_guard():
                            value = state.replace_configuration(**payload)
                    elif self.path == '/v1/scene/reset':
                        if not isinstance(payload, dict) or set(payload) != {'expected_revision'}:
                            raise ValueError('expected_revision is required')
                        with edit_guard(True):
                            value = state.reset(**payload)
                    elif self.path == '/v1/scene/meshes':
                        value = dict(ok=True,asset_id=state.assets.put(payload))
                    else:
                        self.respond(404,dict(ok=False,message='unknown scene route'))
                        return
                    self.respond(200,value)
                except (ValueError, KeyError, TypeError, FileNotFoundError) as error:
                    self.respond(409 if 'revision conflict' in str(error) else 400,dict(ok=False,message=str(error)))
                except OSError:
                    self.respond(503,dict(ok=False,message='simulation scene storage is unavailable'))

        self.server = ThreadingHTTPServer((bind,port),Handler)
        self.server.daemon_threads = True
        self.thread = threading.Thread(target=self.server.serve_forever,name='simulation-scene',daemon=True)

    def start(self):
        self.thread.start()
        return self

    def close(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=3)
