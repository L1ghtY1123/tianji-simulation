# ========================================
# MODIFICATION START: verify 50 Hz trajectory reference transport
# ========================================
import os
import sys
import unittest
from unittest.mock import patch

import numpy as np

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO_ROOT)

from marvin.twin.controller import trajectory_velocity_deg_s
from marvin.twin import controller as controller_module
from marvin.twin.mailbox import PhysicsMailbox


class TrajectoryVelocityTests(unittest.TestCase):
    def test_uses_forward_difference_at_first_point(self):
        points = [[0.0] * 7, [0.2] * 7, [0.6] * 7]

        actual = trajectory_velocity_deg_s(points, 0)

        np.testing.assert_allclose(actual, [10.0] * 7)

    def test_uses_central_difference_at_interior_point(self):
        points = [[0.0] * 7, [0.2] * 7, [0.6] * 7]

        actual = trajectory_velocity_deg_s(points, 1)

        np.testing.assert_allclose(actual, [15.0] * 7)

    def test_uses_backward_difference_at_last_point(self):
        points = [[0.0] * 7, [0.2] * 7, [0.6] * 7]

        actual = trajectory_velocity_deg_s(points, 2)

        np.testing.assert_allclose(actual, [20.0] * 7)

    def test_uses_zero_velocity_for_single_point(self):
        actual = trajectory_velocity_deg_s([[2.0] * 7], 0)

        np.testing.assert_allclose(actual, [0.0] * 7)

    def test_rejects_invalid_point_index(self):
        with self.assertRaisesRegex(ValueError, "index"):
            trajectory_velocity_deg_s([[0.0] * 7], 1)


class PhysicsMailboxReferenceTests(unittest.TestCase):
    def test_copies_position_and_velocity_references(self):
        mailbox = PhysicsMailbox()
        position = np.arange(7, dtype=np.float64)
        velocity = np.arange(7, dtype=np.float64) + 10.0
        mailbox.set_joint_target(0, position, velocity)

        positions, velocities, _grips = mailbox.consume()
        positions[0][0] = 999.0
        velocities[0][0] = 999.0
        positions_again, velocities_again, _grips_again = mailbox.consume()

        np.testing.assert_allclose(positions_again[0], np.arange(7))
        np.testing.assert_allclose(
            velocities_again[0],
            np.arange(7) + 10.0,
        )

    def test_static_target_defaults_to_zero_desired_velocity(self):
        mailbox = PhysicsMailbox()
        mailbox.set_joint_target(1, [3.0] * 7)

        _positions, velocities, _grips = mailbox.consume()

        np.testing.assert_allclose(velocities[1], [0.0] * 7)


class ContinuousTrajectoryReferenceTests(unittest.TestCase):
    def test_sample_position_and_velocity_agree_between_wire_points(self):
        points = [[0.] * 7, [.2] * 7, [.6] * 7, [.9] * 7]
        sample = controller_module.trajectory_reference_deg
        for index in (0.4, 1.4, 2.4):
            position, velocity = sample(points, index)
            before, _ = sample(points, index - 1e-5)
            after, _ = sample(points, index + 1e-5)
            np.testing.assert_allclose(velocity, (after-before)/(2e-5*.02), rtol=1e-7)
            self.assertTrue(np.isfinite(position).all())
        for index in range(len(points)):
            position, _ = sample(points, float(index))
            np.testing.assert_allclose(position, points[index], atol=1e-12)
        for index in (1., 2.):
            _, before = sample(points, index-1e-7)
            _, after = sample(points, index+1e-7)
            np.testing.assert_allclose(before, after, atol=1e-4)

    def test_playback_updates_within_each_20ms_interval_then_holds_endpoint(self):
        controller = controller_module.VirtualMarvinController.__new__(controller_module.VirtualMarvinController)
        controller.physics = PhysicsMailbox()
        controller.arms = [controller_module._ArmState(), controller_module._ArmState()]
        controller.log_commands = False
        arm = controller.arms[0]
        arm.traj_state = 3
        arm.traj_points = [[0.] * 7, [.2] * 7, [.4] * 7]
        controller._tick_trajectories(.005)
        positions_before, _, _ = controller.physics.consume()
        controller._tick_trajectories(.005)
        positions_after, _, _ = controller.physics.consume()
        self.assertGreater(positions_after[0][0], positions_before[0][0])
        self.assertLess(positions_after[0][0], .2)
        controller._tick_trajectories(.030001)
        positions, velocities, _ = controller.physics.consume()
        np.testing.assert_allclose(positions[0], [.4] * 7)
        np.testing.assert_allclose(velocities[0], [0.] * 7)
        self.assertEqual(arm.traj_state, 0)
        self.assertIsNone(positions[1])

    def test_scheduler_delay_advances_an_uploaded_path_by_elapsed_time(self):
        with patch.object(controller_module.socket, 'socket'):
            controller = controller_module.VirtualMarvinController(PhysicsMailbox(), log_commands=False)
        arm = controller.arms[0]
        arm.traj_points = [[0.] * 7, [.2] * 7, [.4] * 7]
        arm.traj_state = 2
        arm.cur_state = 1
        clock = [10.]
        passes = [0]
        def receive():
            if passes[0] == 0:
                controller._apply_cell(controller_module.P.CMD_RUN_TRAJ, b'')
                clock[0] += .06
            else:
                controller._stop.set()
            passes[0] += 1
        controller._drain_rx = receive
        with patch.object(controller_module.time, 'monotonic', side_effect=lambda: clock[0]), \
             patch.object(controller_module.time, 'sleep'):
            controller._spin()
        self.assertEqual(arm.traj_state, 0)
        positions, velocities, _ = controller.physics.consume()
        np.testing.assert_allclose(positions[0], [.4] * 7)
        np.testing.assert_allclose(velocities[0], [0.] * 7)

    def test_stop_cancels_continuous_playback_and_holds_measured_position(self):
        controller = controller_module.VirtualMarvinController.__new__(controller_module.VirtualMarvinController)
        controller.physics = PhysicsMailbox()
        controller.arms = [controller_module._ArmState(), controller_module._ArmState()]
        controller.log_commands = False
        arm = controller.arms[0]
        arm.traj_state = 3
        arm.traj_points = [[0.] * 7, [.2] * 7, [.4] * 7]
        controller._tick_trajectories(.01)
        measured = np.array([[.03] * 7, [0.] * 7])
        controller.physics.publish_state(measured, np.zeros((2,7)))
        controller._apply_cell(controller_module.P.CMD_STOP_TRAJ, b'')
        controller._tick_trajectories(.02)
        after, velocities, _ = controller.physics.consume()
        np.testing.assert_array_equal(after[0], measured[0])
        np.testing.assert_array_equal(velocities[0], np.zeros(7))
        self.assertEqual(arm.traj_state, 0)


if __name__ == "__main__":
    unittest.main()
# ========================================
# MODIFICATION END: verify 50 Hz trajectory reference transport
# ========================================
