"""Finger pads have a torsional contact only against movable scene geometry."""
import numpy as np

from marvin.scene_objects import add_objects
from marvin.twin.mujoco_bridge import build_marvin_runtime
from test_scene_editor import item


def test_torsional_pad_contact_is_scoped_to_both_grippers_and_movable_surfaces():
    spec = build_marvin_runtime(scene='none').spec.copy()
    add_objects(spec, {'objects': [item('target'), item('table', fixed=True)]}, {})
    model = spec.compile()

    target = model.geom('scene_target_geom').id
    table = model.geom('scene_table_geom').id
    pads = set()
    for pair in range(model.npair):
        a, b = model.pair_geom1[pair], model.pair_geom2[pair]
        assert table not in (a, b)
        if target in (a, b):
            pad = b if a == target else a
            pads.add(model.body(model.geom_bodyid[pad]).name)
            assert model.pair_dim[pair] == 4
            slide, twist, roll = model.geom_friction[target]
            np.testing.assert_allclose(model.pair_friction[pair], [slide, slide, twist, roll, roll])
    assert pads == {f'grip{side}_Link3_{jaw}' for side in ('L', 'R') for jaw in ('L', 'R')}
    assert model.geom_condim[target] == model.geom_condim[table] == 3
