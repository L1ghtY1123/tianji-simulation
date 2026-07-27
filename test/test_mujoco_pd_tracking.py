# ========================================
# MODIFICATION START: verify deterministic 50 Hz trajectory tracking in MuJoCo
# ========================================
import os
import sys
import unittest

import numpy as np

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO_ROOT)

from marvin.twin.mujoco_bridge import ARM_KD, ARM_KP, build_marvin_model
from scripts.tune_mujoco_pd import replay


def _quintic_reference():
    start = np.zeros(7)
    stop = np.asarray([10.0, -12.0, 8.0, -10.0, 6.0, -5.0, 4.0])
    s = np.linspace(0.0, 1.0, 101)
    blend = 10.0 * s**3 - 15.0 * s**4 + 6.0 * s**5
    return start + blend[:, None] * (stop - start)


class MujocoPdTrackingTests(unittest.TestCase):
    def test_tracks_smooth_50_hz_reference_within_agreed_limits(self):
        model, act_ids = build_marvin_model(scene="none", control_hz=1000.0)
        metrics = replay(
            model,
            act_ids,
            _quintic_reference(),
            kp=ARM_KP,
            kd=ARM_KD,
        )

        self.assertTrue(metrics["stable"], metrics)
        self.assertLessEqual(metrics["peak_error_deg"], 0.5, metrics)
        self.assertLessEqual(metrics["rms_error_deg"], 0.2, metrics)
        self.assertLessEqual(metrics["final_error_deg"], 0.1, metrics)
        self.assertLessEqual(metrics["max_saturation_run_s"], 0.02, metrics)


if __name__ == "__main__":
    unittest.main()
# ========================================
# MODIFICATION END: verify deterministic 50 Hz trajectory tracking in MuJoCo
# ========================================
