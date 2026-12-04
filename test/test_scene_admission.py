"""Simulation enforces scene admission independently of Base and Luna."""
import json
import socket
import struct
import threading
from urllib.error import HTTPError
from urllib.request import ProxyHandler, Request, build_opener

import pytest

from marvin.twin import protocol
from marvin.twin.controller import VirtualMarvinController
from marvin.twin.mailbox import PhysicsMailbox
from marvin.twin.scene_server import SceneServer


@pytest.fixture
def controller(monkeypatch):
    monkeypatch.setattr(protocol, 'UDP_CTRL_PORT', 0)
    controller = VirtualMarvinController(PhysicsMailbox(), bind_ip='127.0.0.1', log_commands=False)
    try:
        yield controller
    finally:
        controller.stop()


@pytest.mark.parametrize('busy', ['enabled', 'trajectory', 'gripper'])
def test_http_edit_rejects_busy_controller_without_changing_revision(controller, tmp_path, busy):
    server = SceneServer(tmp_path, port=0, edit_guard=controller.scene_edit).start()
    opener = build_opener(ProxyHandler({}))
    url = f'http://127.0.0.1:{server.server.server_port}/v1/scene/config'
    original = server.state.snapshot()
    body = json.dumps(dict(configuration=original['configuration'], expected_revision=original['config_revision'])).encode()
    if busy == 'enabled': controller.arms[0].cur_state = 1
    if busy == 'trajectory': controller.arms[1].traj_state = 1
    if busy == 'gripper': controller.grippers[0].target = 0
    try:
        with pytest.raises(HTTPError) as error:
            opener.open(Request(url, body, {'Content-Type': 'application/json'}))
        assert error.value.code == 400
        assert server.state.snapshot()['config_revision'] == original['config_revision']
        controller.arms[0].cur_state = 0
        controller.arms[1].traj_state = 0
        controller.grippers[0].target = controller.grippers[0].position
        with opener.open(Request(url, body, {'Content-Type': 'application/json'})) as response:
            assert json.load(response)['config_revision'] == original['config_revision'] + 1
    finally:
        server.close()


def test_udp_enable_waits_until_scene_compilation_releases_guard(controller, monkeypatch):
    received = threading.Event()
    original = controller._trans_state
    def transition(arm, state):
        original(arm, state)
        received.set()
    monkeypatch.setattr(controller, '_trans_state', transition)
    payload = struct.pack('<i', 1)
    ins = protocol.CMD_TRANS_STATE
    cell = bytes([ins, 0, len(payload), (-ins-len(payload)) % 256, -sum(payload) % 256]) + payload
    header = b'FY' + bytes([1, len(cell), 0])
    frame = header + bytes([-sum(header) % 256, sum(cell) % 256]) + cell
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
        with controller.scene_edit():
            controller.start()
            sender.sendto(frame, controller._sock.getsockname())
            assert not received.wait(.05)
            assert controller.arms[0].cur_state == 0
        assert received.wait(2.)
        assert controller.arms[0].cur_state == 1
        with pytest.raises(ValueError):
            with controller.scene_edit():
                pytest.fail('enabled controller must not admit a scene edit')
