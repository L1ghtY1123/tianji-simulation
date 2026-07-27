# ========================================
# MODIFICATION START: verify stiffness before the first joint command
# ========================================
import os
import sys
import unittest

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
    def test_holds_actual_startup_pose_before_first_joint_command(self):
        model, act_ids = build_marvin_model(scene="none", control_hz=1000.0)
        startup_pose_deg = [
            -42.5614,
            -56.1709,
            66.8511,
            -117.6257,
            -147.2020,
            -10.4969,
            34.3999,
        ]
        for arm_joint_names in ARM_JOINTS:
            for joint_name, position_deg in zip(
                arm_joint_names,
                startup_pose_deg,
            ):
                qpos_address = int(model.joint(joint_name).qposadr[0])
                model.qpos0[qpos_address] = np.radians(position_deg)
        mailbox = RecordingPhysicsMailbox()

        run_twin_sim_mujoco(
            model,
            act_ids,
            mailbox,
            duration=1.0,
        )

        positions_deg = np.asarray(mailbox.position_history_deg)
        startup_position_deg = positions_deg[0]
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
