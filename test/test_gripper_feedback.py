"""The CAN position register must report contact-limited physics feedback."""
import struct
import unittest

from marvin.twin.mailbox import PhysicsMailbox
from marvin.twin.rag_gripper import (
    EXT_FLAG, POS_MAX, PRODUCT_ID, REG_INFO, REG_POSITION, REG_STATE, REG_TORQUE,
    VirtualRAGGripper,
)


class GripperFeedbackTests(unittest.TestCase):
    def test_feedback_replies_echo_the_request_product_id(self):
        for device in (1, 2):
            gripper = VirtualRAGGripper(dev_id=device)
            for product in (0x01, 0x7A):
                for register in (REG_INFO, REG_STATE, REG_POSITION):
                    with self.subTest(device=device, product=product, register=register):
                        request = struct.pack('<4B12x', device, product, register, 0x81)
                        reply = gripper.handle_frame(request)
                        self.assertIsNotNone(reply)
                        self.assertEqual(len(reply), 16)
                        self.assertEqual(reply[:4], request[:4])

    def test_both_product_ids_write_the_same_gripper_registers(self):
        gripper = VirtualRAGGripper(dev_id=2)
        for writer, reader, torque in ((0x01, 0x7A, 45), (0x7A, 0x01, 55)):
            with self.subTest(writer=writer, reader=reader):
                write = struct.pack('<4BH10x', 0x82, writer, REG_TORQUE, 0x81, torque)
                read = struct.pack('<4B12x', 2, reader, REG_TORQUE, 0x81)
                self.assertIsNone(gripper.handle_frame(write))
                expected = struct.pack('<4BH10x', 2, reader, REG_TORQUE, 0x81, torque)
                self.assertEqual(gripper.handle_frame(read), expected)

    def test_wrong_device_or_unknown_product_is_ignored(self):
        gripper = VirtualRAGGripper(dev_id=1)
        for device, product in ((2, 0x01), (2, 0x7A), (1, 0x02)):
            with self.subTest(device=device, product=product):
                read = struct.pack('<4B12x', device, product, REG_POSITION, 0x81)
                write = struct.pack('<4BH10x', device | 0x80, product, REG_POSITION, 0x81, 100)
                self.assertIsNone(gripper.handle_frame(read))
                self.assertIsNone(gripper.handle_frame(write))
                self.assertEqual(gripper.target, POS_MAX)

    def test_settled_servo_error_is_not_an_opening_obstruction(self):
        gripper = VirtualRAGGripper()
        for _ in range(400):
            gripper.tick(.001, measured_open_fraction=(POS_MAX - 2) / POS_MAX)
        self.assertEqual(gripper.action_state, 0)
        self.assertEqual(round(gripper.position), POS_MAX - 2)

    def test_opening_obstruction_outside_endpoint_tolerance_is_preserved(self):
        gripper = VirtualRAGGripper()
        for _ in range(400):
            gripper.tick(.001, measured_open_fraction=(POS_MAX - 100) / POS_MAX)
        self.assertEqual(gripper.action_state, 3)
        self.assertEqual(round(gripper.position), POS_MAX - 100)

    def test_contact_does_not_turn_target_into_measured_position(self):
        gripper = VirtualRAGGripper()
        gripper.target = 0.
        for _ in range(2000):
            gripper.tick(.001, measured_open_fraction=.5)
        request = struct.pack('<I', EXT_FLAG | REG_POSITION << 16 | PRODUCT_ID << 8 | 1)
        reply = gripper.handle_frame(request + bytes(12))
        self.assertEqual(struct.unpack_from('<H', reply, 4)[0], round(POS_MAX * .5))
        self.assertEqual(gripper.open_fraction, 0.)
        self.assertEqual(gripper.action_state, 5)

    def test_encoder_jitter_at_contact_reports_blocked_without_changing_position(self):
        gripper = VirtualRAGGripper()
        gripper.target = gripper.command_position = 0.
        for sample in range(24):
            counts = 5136 if sample % 2 else 5139
            gripper.tick(.02, counts / POS_MAX)
        self.assertEqual(gripper.action_state, 5)
        self.assertEqual(round(gripper.position), 5136)

    def test_slow_progress_toward_target_remains_in_motion(self):
        gripper = VirtualRAGGripper()
        gripper.target = gripper.command_position = 0.
        for counts in range(5200, 5160, -1):
            gripper.tick(.02, counts / POS_MAX)
            self.assertEqual(gripper.action_state, 4)

    def test_opening_uses_target_and_reports_measured_motion(self):
        gripper = VirtualRAGGripper()
        gripper.target = 0.
        for _ in range(2000):
            gripper.tick(.001, measured_open_fraction=.5)
        gripper.target = float(POS_MAX)
        gripper.tick(.01, measured_open_fraction=.6)
        self.assertEqual(gripper.action_state, 2)
        self.assertAlmostEqual(gripper.position / POS_MAX, .6)
        for _ in range(2000):
            gripper.tick(.001, measured_open_fraction=1.)
        self.assertEqual(gripper.action_state, 0)

    def test_physics_mailbox_separates_feedback_from_commands(self):
        mailbox = PhysicsMailbox()
        self.assertIsNone(mailbox.get_gripper_state())
        mailbox.set_gripper_fraction(0, 0.)
        mailbox.publish_gripper_state([.5, 1.])
        self.assertEqual(mailbox.get_gripper_state(), [.5, 1.])
        self.assertEqual(mailbox.consume()[2], [0., 1.])
        with self.assertRaises(ValueError):
            mailbox.publish_gripper_state([float('nan'), 1.])


if __name__ == '__main__':
    unittest.main()
