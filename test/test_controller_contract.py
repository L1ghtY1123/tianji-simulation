"""Regression checks at the SDK-facing controller and both physics mailboxes."""
from http.client import HTTPConnection
import struct
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

import numpy as np

from marvin.twin import protocol as wire
from marvin.twin.controller import VirtualMarvinController
from marvin.twin.mailbox import PhysicsMailbox
from marvin.twin.scene_server import SceneServer


def batch(serial, points):
    return struct.pack('<i', serial) + np.repeat(points, 7).astype('<f4').tobytes()


class ControllerContractTests(unittest.TestCase):
    def setUp(self):
        self.mail = PhysicsMailbox()
        with patch('marvin.twin.controller.socket.socket') as socket:
            self.device = VirtualMarvinController(self.mail, log_commands=False)
        self.sock = socket.return_value
        self.measured = np.array([[.1] * 7, [-.3] * 7])
        self.mail.publish_state(self.measured, np.zeros((2, 7)))

    def command(self, arm, ins, data=b''):
        self.device._apply_cell(arm * 100 + ins, data)

    def prepare(self, arm):
        self.command(arm, wire.CMD_TRANS_STATE, struct.pack('<i', 1))
        self.command(arm, wire.CMD_INIT_TRAJ, struct.pack('<i', 4))
        self.command(arm, wire.CMD_SET_TRAJ, batch(0, [0, 1, 2, 3]))

    def test_sdk_fault_reset_clears_only_addressed_faults_and_preserves_upload(self):
        self.command(1, wire.CMD_INIT_TRAJ, struct.pack('<i', 100))
        right = self.device.arms[1]
        right.err_code, right.cur_state = 17, 100
        self.device.arms[0].err_code = 8
        self.device.params.update(SERVO0ERR3=27, SERVO1ERR2=31, SERVO1ERR4=42)
        def set_param(name, value):
            frame = struct.pack('<30sBBifh', name.encode(), 0, wire.CFG_OP_SET_INT32, value, 0., 3)
            self.command(0, wire.CMD_CFG_OPERATION, frame)
        set_param('RESETS1', 2)
        self.assertEqual(self.device.params['SERVO1ERR2'], 0)
        self.assertEqual(self.device.params['SERVO1ERR4'], 42)
        set_param('RESET1', 0)
        self.assertEqual((right.err_code, right.cur_state, right.traj_state), (0, 0, 1))
        self.assertEqual(self.device.params['SERVO1ERR4'], 0)
        self.assertEqual((self.device.arms[0].err_code, self.device.params['SERVO0ERR3']), (8, 27))
        self.command(1, wire.CMD_STOP_TRAJ)
        self.assertEqual(right.traj_state, 0)

    def test_disable_and_emergency_stop_hold_encoder_and_leave_peer_running(self):
        for arm, emergency in [(0, False), (1, True)]:
            with self.subTest(arm=arm):
                for i in (0, 1):
                    self.command(i, wire.CMD_STOP_TRAJ)
                    self.prepare(i)
                    self.command(i, wire.CMD_RUN_TRAJ)
                self.device._tick_trajectories(.005)
                if emergency:
                    param = struct.pack('<30sBBifh', b'EMCY1', 0, wire.CFG_OP_SET_INT32, 0, 0., 3)
                    self.command(0, wire.CMD_CFG_OPERATION, param)
                else:
                    self.command(arm, wire.CMD_TRANS_STATE, struct.pack('<i', 0))
                self.device._tick_trajectories(.02)
                stopped, peer = self.device.arms[arm], self.device.arms[1-arm]
                self.assertEqual((stopped.cur_state, stopped.traj_state, stopped.traj_points), (0, 0, []))
                self.assertEqual(peer.traj_state, 3)
                pos, vel, _ = self.mail.consume()
                np.testing.assert_array_equal(pos[arm], self.measured[arm])
                np.testing.assert_array_equal(vel[arm], np.zeros(7))
                self.assertGreater(pos[1-arm][0], 1.)
                with self.assertRaises(ValueError):
                    self.command(arm, wire.CMD_RUN_TRAJ)

    def test_retries_holes_and_conflicts_never_change_complete_path(self):
        self.command(0, wire.CMD_INIT_TRAJ, struct.pack('<i', 5))
        one = batch(0, [0, 1, 2])
        self.command(0, wire.CMD_SET_TRAJ, one)
        self.command(0, wire.CMD_SET_TRAJ, one)
        for invalid in [batch(0, [0, 2, 1]), batch(2, [3, 4]), batch(1, [3, 4, 5]), batch(1, [np.nan])]:
            with self.subTest(), self.assertRaises(ValueError):
                self.command(0, wire.CMD_SET_TRAJ, invalid)
        self.assertEqual(len(self.device.arms[0].traj_points), 3)
        self.assertEqual(self.device.arms[0].traj_state, 1)
        last = batch(1, [3, 4])
        self.command(0, wire.CMD_SET_TRAJ, last)
        self.command(0, wire.CMD_SET_TRAJ, last)
        self.assertEqual(self.device.arms[0].traj_state, 2)
        with self.assertRaises(ValueError):
            self.command(0, wire.CMD_RUN_TRAJ)  # still disabled
        self.assertEqual(self.device.arms[0].traj_state, 2)
        self.assertIsNone(self.mail.consume()[0][0])

    def test_joint_impedance_converts_degree_gains_and_restores_position_drive(self):
        sdk_k, sdk_d = [2, 0, 1, 3, 4, 1, .5], [.2] * 7
        self.command(1, wire.CMD_SET_JOINT_KD, struct.pack('<14f', *sdk_k, *sdk_d))
        self.command(1, wire.CMD_TRANS_STATE, struct.pack('<i', 3))
        self.command(1, wire.CMD_SET_IMP_TYPE, struct.pack('<i', 1))
        gains = self.mail.consume_drive_command()[-1]
        self.assertIsNone(gains[0])
        np.testing.assert_allclose(gains[1], np.rad2deg([sdk_k, sdk_d]))
        self.command(1, wire.CMD_TRANS_STATE, struct.pack('<i', 1))
        self.assertEqual(self.mail.consume_drive_command()[-1], (None, None))

    def test_unsupported_compound_command_does_not_enable_or_ack(self):
        def cell(code, data):
            head = bytes([code]) + len(data).to_bytes(2, 'big')
            return head + bytes([-sum(head) % 256, -sum(data) % 256]) + data
        fields = cell(wire.CMD_TRANS_STATE, struct.pack('<i', 3))
        fields += cell(wire.CMD_SET_IMP_TYPE, struct.pack('<i', 2)) + cell(wire.CMD_RET_REQUES, b'\x25')
        head = b'FY\x03' + len(fields).to_bytes(2, 'little')
        packet = head + bytes([-sum(head)%256, sum(fields)%256]) + fields
        self.sock.recvfrom.side_effect = [(packet, ('127.0.0.1', 40000)), BlockingIOError()]
        with self.assertLogs('marvin.twin', level='WARNING'):
            self.device._drain_rx()
        self.assertEqual(self.device.arms[0].cur_state, 0)
        self.assertEqual(self.device.pad_echo, 0)
        self.sock.sendto.assert_not_called()

    def test_invalid_trailing_cell_rejects_whole_frame(self):
        self.assertIsNone(wire.parse_command_frame_legacy(b'FX\x02' + bytes([wire.CMD_STOP_TRAJ, wire.CMD_TRANS_STATE, 1])))
        fields = bytes([wire.CMD_STOP_TRAJ, wire.CMD_TRANS_STATE, 1])
        head = b'FY\x02' + len(fields).to_bytes(2, 'little')
        self.assertIsNone(wire.parse_command_frame(head + bytes([-sum(head)%256, sum(fields)%256]) + fields))

    def test_gripper_uses_elapsed_time_and_new_command_starts_on_arrival(self):
        clock = [0.]
        loops = [0]
        gripper = self.device.grippers[0]
        def receive():
            if loops[0] == 0:
                clock[0] = 1.
            elif loops[0] == 1:
                gripper.target = 0
                clock[0] += .05
            else:
                self.device._stop.set()
            loops[0] += 1
        self.device._drain_rx = receive
        gripper.tick = Mock(wraps=gripper.tick)
        with patch('marvin.twin.controller.time.monotonic', side_effect=lambda: clock[0]), patch('marvin.twin.controller.time.sleep'):
            self.device._spin()
        np.testing.assert_allclose([call.args[0] for call in gripper.tick.call_args_list], [0, 1., .05])

    def test_udp_feedback_keeps_the_configured_base_peer(self):
        self.device._client_addr = ('127.0.0.1', 42000)
        self.sock.recvfrom.side_effect = [(b'FX\x01' + bytes([wire.CMD_RET_REQUES, 9]), ('192.0.2.9', 43000)), BlockingIOError()]
        self.device._drain_rx()
        self.assertEqual(self.device._client_addr, ('127.0.0.1', 42000))
        self.assertEqual(self.device.pad_echo, 0)
        self.sock.sendto.assert_not_called()

    def test_only_loopback_health_is_visible_to_non_base_http_peer(self):
        with patch.dict('os.environ', TIANJI_SIM_CONSOLE_IP='192.0.2.9'), TemporaryDirectory() as root:
            server = SceneServer(root, port=0).start()
            try:
                port = server.server.server_address[1]
                connection = HTTPConnection('127.0.0.1', port, timeout=2)
                connection.request('GET', '/v1/scene')
                self.assertEqual(connection.getresponse().status, 403)
                connection.close()
                connection.request('GET', '/v1/health')
                self.assertIn(connection.getresponse().status, (200, 503))
                connection.close()
            finally:
                server.close()
