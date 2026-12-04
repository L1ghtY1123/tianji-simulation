# ========================================
# MODIFICATION START: verify stiffness before the first joint command
# ========================================
import os
import sys
import unittest

import mujoco
import numpy as np

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO_ROOT)

from marvin.twin.mailbox import PhysicsMailbox
from marvin.twin.mujoco_bridge import (
    ARM_JOINTS,
    build_marvin_model,
    run_twin_sim_mujoco,
)


class RecordingPhysicsMailbox(PhysicsMailbox):
    """Record real MuJoCo feedback published through the production mailbox."""

    def __init__(self):
        super().__init__()
        self.position_history_deg = []

    def publish_state(self, pos_deg, vel_deg):
        super().publish_state(pos_deg, vel_deg)
        self.position_history_deg.append(np.asarray(pos_deg, dtype=float).copy())


class MujocoStartupHoldTests(unittest.TestCase):
    def test_starts_and_holds_observe_before_first_joint_command(self):
        model, act_ids = build_marvin_model(
            scene="none",
            control_hz=1000.0,
        )
        initial_data = mujoco.MjData(model)
        model_reference_pose_deg = np.asarray(
            [
                [
                    np.degrees(
                        initial_data.qpos[
                            int(model.joint(joint_name).qposadr[0])
                        ]
                    )
                    for joint_name in arm_joint_names
                ]
                for arm_joint_names in ARM_JOINTS
            ]
        )
        np.testing.assert_allclose(
            model_reference_pose_deg,
            np.zeros((2, 7), dtype=float),
            atol=1e-9,
        )
        mailbox = RecordingPhysicsMailbox()
        expected_startup_pose_deg = np.asarray([
            [-30.116, 55.982, 21.322, -109.932, 14.629, -29.333, -60.589],
            [30.1164, 55.9825, -21.3251, -109.9317, -14.6296, -29.333, 60.5892],
        ])

        run_twin_sim_mujoco(
            model,
            act_ids,
            mailbox,
            duration=1.0,
        )

        positions_deg = np.asarray(mailbox.position_history_deg)
        startup_position_deg = positions_deg[0]
        np.testing.assert_allclose(
            startup_position_deg,
            expected_startup_pose_deg,
            atol=1e-9,
        )
        maximum_drift_deg = float(
            np.max(np.abs(positions_deg - startup_position_deg))
        )

        self.assertLessEqual(
            maximum_drift_deg,
            0.5,
            f"arm lost startup stiffness: maximum drift {maximum_drift_deg:.6f} deg",
        )


if __name__ == "__main__":
    unittest.main()
# ========================================
# MODIFICATION END: verify stiffness before the first joint command
# ========================================
