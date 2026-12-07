import copy
import tempfile
import unittest
from pathlib import Path

import mujoco
import numpy as np

from marvin.scene_config import validate_configuration
from marvin.twin.scene_server import SceneState
from marvin.twin.scene_editor import MujocoSceneEditor


def item(name, shape='box', **overrides):
    value = dict(id=name, label=name, shape=shape, size_m=[.1, .1, .1],
                 pose_wxyz=[0., 0., 1., 1., 0., 0., 0.], color_rgba=[1., 0., 0., 1.],
                 gravity_enabled=True, fixed=False, mass_kg=.2)
    value.update(overrides)
    return value


class SceneChecks(unittest.TestCase):
    def test_contract(self):
        for shape in ('box', 'sphere', 'cylinder', 'capsule', 'ellipsoid'):
            size = [.1,.1,.2] if shape == 'capsule' else [.1,.1,.1]
            value = dict(schema_version=1, objects=[item('object',shape,size_m=size)])
            self.assertEqual(validate_configuration(value),value)
        invalid = [item('x', gravity_enabled='false'), item('x', size_m=[0,.1,.1]),
                   item('x', shape='sphere', size_m=[.1,.2,.1]), item('x', fixed=True),
                   item('x', mass_kg=float('nan'))]
        for obj in invalid:
            with self.subTest(obj=obj), self.assertRaises(ValueError):
                validate_configuration(dict(schema_version=1,objects=[obj]))
        with self.assertRaises(ValueError):
            validate_configuration(dict(schema_version=1,objects=[item('x'),item('x')]))

    def test_physics(self):
        spec = mujoco.MjSpec.from_string('<mujoco><worldbody><body name="robot"><joint name="robot_joint"/><geom size=".03"/></body></worldbody></mujoco>')
        editor = MujocoSceneEditor(spec=spec)
        model = spec.compile()
        data = mujoco.MjData(model)
        data.qpos[0] = .25
        objects = [item('fall'),item('float',gravity_enabled=False,pose_wxyz=[.3,0,1,1,0,0,0]),
                   item('fixed',fixed=True,gravity_enabled=False,pose_wxyz=[.6,0,1,1,0,0,0])]
        snapshot = dict(config_revision=1,configuration=dict(schema_version=1,objects=objects),mesh_resources={})
        model, data, changed = editor.apply(snapshot,model,data)
        self.assertTrue(changed)
        self.assertAlmostEqual(data.qpos[0],.25)
        for _ in range(100): mujoco.mj_step(model,data)
        mujoco.mj_forward(model,data)
        self.assertLess(data.body('scene_fall').xpos[2],.9)
        self.assertAlmostEqual(data.body('scene_float').xpos[2],1.)
        self.assertAlmostEqual(data.body('scene_fixed').xpos[2],1.)
        data.xfrc_applied[model.body('scene_float').id,0] = 1.
        for _ in range(100): mujoco.mj_step(model,data)
        mujoco.mj_forward(model,data)
        self.assertGreater(data.body('scene_float').xpos[0],.35)
        np.testing.assert_allclose(model.geom('scene_fall_geom').rgba,[1,0,0,1])
        bad = copy.deepcopy(snapshot)
        bad['config_revision'] = 2
        bad['configuration']['objects'][0]['shape']='unknown'
        with self.assertRaises(ValueError): editor.apply(bad,model,data)
        self.assertEqual(editor.applied_revision,1)
        empty = dict(config_revision=2,configuration=dict(schema_version=1,objects=[]),mesh_resources={})
        model, data, changed = editor.apply(empty,model,data)
        self.assertTrue(changed)
        self.assertEqual(model.nq,1)

    def test_state_revision_and_restart(self):
        with tempfile.TemporaryDirectory() as folder:
            state = SceneState(Path(folder))
            self.assertEqual(state.snapshot()['config_revision'],1)
            cfg = dict(schema_version=1,objects=[item('box')])
            snapshot = state.replace_configuration(cfg,expected_revision=1)
            self.assertEqual(snapshot['config_revision'],2)
            with self.assertRaises(ValueError): state.replace_configuration(cfg,expected_revision=1)
            self.assertEqual(state.consume_configuration()['configuration'],cfg)
            self.assertIsNone(state.consume_configuration())
            self.assertEqual(SceneState(Path(folder)).snapshot()['configuration']['objects'],[])
            state.publish_physics({'applied_revision':2})
            self.assertEqual(SceneState(Path(folder)).snapshot()['configuration'],cfg)


    def test_fixed_environment_fixtures_are_removed_once_from_editable_layouts(self):
        fixed_ids = ('table_left', 'table_right')
        board, explicit_copy = item('table_main'), item('table_left_1')
        expected = dict(schema_version=1, objects=[board, explicit_copy])
        recipe = dict(schema_version=1, objects=[board, item('table_left'), item('table_right'), explicit_copy])
        with tempfile.TemporaryDirectory() as folder:
            fresh = SceneState(folder, lambda _: recipe, environment_object_ids=fixed_ids)
            self.assertEqual(fresh.config_revision, 1)
            self.assertEqual(fresh.consume_configuration()['configuration'], expected)

            previous = SceneState(folder)
            previous.replace_configuration(recipe, expected_revision=1)
            previous.publish_physics({'applied_revision': 2})
            migrated = SceneState(folder, environment_object_ids=fixed_ids)
            self.assertEqual(migrated.config_revision, 3)
            self.assertEqual(migrated.consume_configuration()['configuration'], expected)
            with self.assertRaisesRegex(ValueError, 'revision conflict'):
                migrated.replace_configuration(recipe, expected_revision=2)
            with self.assertRaisesRegex(ValueError, 'fixed environment'):
                migrated.replace_configuration(recipe, expected_revision=3)
            self.assertEqual(migrated.config_revision, 3)
            self.assertIsNone(migrated.consume_configuration())

            migrated.publish_physics({'applied_revision': 3})
            reopened = SceneState(folder, environment_object_ids=fixed_ids)
            self.assertEqual(reopened.config_revision, 3)
            self.assertEqual(reopened.snapshot()['configuration'], expected)


if __name__=='__main__': unittest.main()
