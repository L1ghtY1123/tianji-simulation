"""Exercise the simulation controller's full SDK frames without moving an arm."""
import logging
import struct
import unittest
from unittest.mock import Mock, patch

from marvin.twin import protocol as wire
from marvin.twin.controller import VirtualMarvinController
from marvin.twin.mailbox import PhysicsMailbox


def command_frame(instruction, payload, tag, legacy=False):
    def cell(code, data):
        if legacy or code in (wire.CMD_STOP_TRAJ, wire.CMD_STOP_TRAJ + 100):
            return bytes([code]) + data
        header = bytes([code]) + len(data).to_bytes(2, "big")
        return header + bytes([-sum(header) % 256, -sum(data) % 256]) + data

    cells = cell(instruction, payload) + cell(wire.CMD_RET_REQUES, bytes([tag]))
    if legacy:
        return b"FX\x02" + cells
    header = b"FY\x02" + len(cells).to_bytes(2, "little")
    return header + bytes([-sum(header) % 256, sum(cells) % 256]) + cells


class TrajectoryAcknowledgementTests(unittest.TestCase):
    def upload(self, total, arm=0, legacy=False, stop=False):
        socket = Mock()
        with patch("marvin.twin.controller.socket.socket", return_value=socket):
            controller = VirtualMarvinController(PhysicsMailbox(), log_commands=False)
        self.addCleanup(socket.close)
        frames = []
        def add(instruction, payload):
            tag = 41 + len(frames)
            frames.append(command_frame(instruction + 100 * arm, payload, tag, legacy))

        add(wire.CMD_INIT_TRAJ, struct.pack("<i", total))
        for start in range(0, total, 50):
            count = min(50, total - start)
            add(wire.CMD_SET_TRAJ, struct.pack("<i", start // 50) + b"\x00" * (28 * count))
            if stop:
                add(wire.CMD_STOP_TRAJ, b"")
                break
        endpoint = ("127.0.0.1", 50000)
        socket.recvfrom.side_effect = [(frame, endpoint) for frame in frames] + [BlockingIOError()]
        with self.assertLogs("marvin.twin", level=logging.INFO) as logs:
            controller._drain_rx()
        states = [wire.DCSS.from_buffer_copy(call.args[0], 2) for call in socket.sendto.call_args_list]
        self.assertEqual([int.from_bytes(s.m_Out[0].m_pad, "little") for s in states],
                         list(range(41, 41 + len(frames))))
        expected_state = 0 if stop else 2
        self.assertEqual(controller.arms[arm].traj_state, expected_state)
        self.assertEqual(len(controller.arms[arm].traj_points), 0 if stop else total)
        self.assertEqual(int.from_bytes(states[-1].m_Out[arm].m_TrajState, "little"), expected_state)
        for serial, start in enumerate(range(0, 50 if stop else total, 50)):
            self.assertTrue(any(f"serial={serial} " in line and
                                f"received={min(start + 50, total)}/{total} " in line and
                                f"ack={42 + serial} " in line and "sent_monotonic_ns=" in line
                                for line in logs.output), logs.output)

    def test_single_and_multiple_batches(self):
        for total in (50, 51, 201):
            with self.subTest(total=total):
                self.upload(total)

    def test_legacy_frames_on_second_arm(self):
        self.upload(51, arm=1, legacy=True)

    def test_stop_during_upload(self):
        self.upload(201, stop=True)
