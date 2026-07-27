# ========================================
# MODIFICATION START: verify MuJoCo arm torque actuators
# ========================================
import os
import sys
import unittest

import mujoco
import numpy as np

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO_ROOT)

from marvin.twin.mujoco_bridge import (
    ARM_JOINTS,
    GRIP_DRIVERS,
    GRIP_KP,
    GRIP_KV,
    build_marvin_model,
)


class MujocoActuatorTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model, cls.act_ids = build_marvin_model(scene="none")

    def test_arm_actuators_are_unbiased_unit_gain_motors(self):
        for joint_name in ARM_JOINTS[0] + ARM_JOINTS[1]:
            actuator_id = self.act_ids[joint_name]
            self.assertEqual(
                self.model.actuator_gaintype[actuator_id],
                mujoco.mjtGain.mjGAIN_FIXED,
            )
            self.assertEqual(
                self.model.actuator_biastype[actuator_id],
                mujoco.mjtBias.mjBIAS_NONE,
            )
            self.assertAlmostEqual(
                self.model.actuator_gainprm[actuator_id, 0],
                1.0,
            )
            np.testing.assert_allclose(
                self.model.actuator_biasprm[actuator_id, :3],
                [0.0, 0.0, 0.0],
            )

    def test_arm_force_ranges_come_from_urdf_effort_limits(self):
        expected = np.asarray([108, 108, 66, 66, 18, 18, 18])
        for arm_names in ARM_JOINTS:
            actual = np.asarray(
                [
                    self.model.actuator_forcerange[self.act_ids[name]]
                    for name in arm_names
                ]
            )
            np.testing.assert_allclose(actual[:, 0], -expected)
            np.testing.assert_allclose(actual[:, 1], expected)

    def test_grippers_remain_position_servos(self):
        for joint_name in GRIP_DRIVERS:
            actuator_id = self.act_ids[joint_name]
            self.assertAlmostEqual(
                self.model.actuator_gainprm[actuator_id, 0],
                GRIP_KP,
            )
            self.assertAlmostEqual(
                self.model.actuator_biasprm[actuator_id, 1],
                -GRIP_KP,
            )
            self.assertAlmostEqual(
                self.model.actuator_biasprm[actuator_id, 2],
                -GRIP_KV,
            )

    def test_control_rate_sets_compiled_timestep(self):
        model, _ = build_marvin_model(scene="none", control_hz=800.0)
        self.assertAlmostEqual(model.opt.timestep, 0.00125, places=12)

    def test_control_rate_must_be_positive_and_finite(self):
        for invalid in (0.0, -1.0, float("nan"), float("inf")):
            with self.subTest(control_hz=invalid):
                with self.assertRaisesRegex(ValueError, "control_hz"):
                    build_marvin_model(scene="none", control_hz=invalid)


if __name__ == "__main__":
    unittest.main()
# ========================================
# MODIFICATION END: verify MuJoCo arm torque actuators
# ========================================
