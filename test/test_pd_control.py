# ========================================
# MODIFICATION START: verify the standard joint PD torque law
# ========================================
import os
import sys
import unittest

import numpy as np

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO_ROOT)

from marvin.twin.pd_control import joint_pd_torque


class JointPdTorqueTests(unittest.TestCase):
    def test_applies_position_and_velocity_error(self):
        actual = joint_pd_torque(
            q_des_rad=[0.2] * 7,
            qd_des_rad_s=[0.5] * 7,
            q_rad=[0.1] * 7,
            qd_rad_s=[0.2] * 7,
            kp=[100.0] * 7,
            kd=[10.0] * 7,
            torque_limit=[1000.0] * 7,
        )

        np.testing.assert_allclose(actual, [13.0] * 7)

    def test_clips_each_joint_to_its_own_torque_limit(self):
        actual = joint_pd_torque(
            q_des_rad=[1.0] * 7,
            qd_des_rad_s=[0.0] * 7,
            q_rad=[0.0] * 7,
            qd_rad_s=[0.0] * 7,
            kp=[100.0] * 7,
            kd=[0.0] * 7,
            torque_limit=[108, 108, 66, 66, 18, 18, 18],
        )

        np.testing.assert_allclose(actual, [100, 100, 66, 66, 18, 18, 18])

    def test_rejects_non_finite_joint_vectors(self):
        with self.assertRaisesRegex(ValueError, "finite"):
            joint_pd_torque(
                q_des_rad=[float("nan")] + [0.0] * 6,
                qd_des_rad_s=[0.0] * 7,
                q_rad=[0.0] * 7,
                qd_rad_s=[0.0] * 7,
                kp=[100.0] * 7,
                kd=[10.0] * 7,
                torque_limit=[1000.0] * 7,
            )


if __name__ == "__main__":
    unittest.main()
# ========================================
# MODIFICATION END: verify the standard joint PD torque law
# ========================================
