"""Regression for the retained approach-to-grasp vibration, without network I/O."""
import json
from pathlib import Path
import sys
import unittest

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from marvin.twin.controller import trajectory_reference_deg
from marvin.twin.mujoco_bridge import ARM_KP, ARM_KD, build_marvin_model
from marvin.twin.pd_control import joint_pd_torque
from scripts.tune_mujoco_pd import _arm_addresses


class MujocoGraspReferenceTests(unittest.TestCase):
    def test_captured_grasp_tracks_without_periodic_velocity_pulses(self):
        points = json.loads((Path(__file__).parent / 'fixtures/curobo_grasp_reference.json').read_text())
        model, acts = build_marvin_model(scene='none', control_hz=1000.)
        qidx, vidx, aidx = _arm_addresses(model, acts)
        data = mujoco.MjData(model)
        peer = np.array([-11., -33.5, -2.5, -70., 1., -6.5, 84.])
        data.qpos[qidx[0]] = np.radians(points[0])
        data.qpos[qidx[1]] = np.radians(peer)
        mujoco.mj_forward(model, data)
        errors = []
        position_errors = []
        saturated = []
        duration_steps = (len(points)-1) * 20
        for step in range(duration_steps + 200):
            qdes, vdes = trajectory_reference_deg(points, step / 20.)
            for arm in (0, 1):
                torque = joint_pd_torque(
                    np.radians(qdes if arm == 0 else peer),
                    np.radians(vdes if arm == 0 else np.zeros(7)),
                    data.qpos[qidx[arm]], data.qvel[vidx[arm]],
                    ARM_KP, ARM_KD, model.actuator_forcerange[aidx[arm], 1],
                )
                data.ctrl[aidx[arm]] = torque
                if arm == 0 and 200 <= step < duration_steps-100:
                    saturated.append(abs(torque) >= model.actuator_forcerange[aidx[0], 1]-1e-8)
            mujoco.mj_step(model, data)
            if 200 <= step < duration_steps-100:
                errors.append(np.degrees(data.qvel[vidx[0]])-vdes)
                position_errors.append(np.degrees(data.qpos[qidx[0]])-qdes)
        rms_velocity = np.sqrt(np.mean(np.asarray(errors)**2, axis=0))
        saturation = np.mean(saturated, axis=0)
        print('grasp velocity RMS (deg/s):', rms_velocity.tolist(), flush=True)
        print('grasp torque saturation fraction:', saturation.tolist(), flush=True)
        self.assertTrue(np.isfinite(data.qpos).all())
        self.assertLess(float(rms_velocity.max()), .15)
        self.assertLess(float(np.max(np.abs(position_errors))), .5)
        self.assertEqual(float(saturation.max()), 0.)


if __name__ == '__main__':
    unittest.main()
