# ========================================
# MODIFICATION START: verify 50 Hz trajectory reference transport
# ========================================
import os
import sys
import unittest

import numpy as np

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO_ROOT)

from marvin.twin.controller import trajectory_velocity_deg_s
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


if __name__ == "__main__":
    unittest.main()
# ========================================
# MODIFICATION END: verify 50 Hz trajectory reference transport
# ========================================
