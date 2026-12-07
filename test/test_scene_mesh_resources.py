"""Neutral meshes retain cavities without a CAD library or a Base scene import."""
import mujoco
import numpy as np
import pytest

from marvin.twin.mujoco_bridge import build_marvin_runtime
from marvin.twin.scene_state import SceneState
from test_scene_editor import item


def resource():
    vertices=[[-.05,-.05,0],[.05,-.05,0],[0,.05,0],[0,0,.1]]
    faces=[[0,2,1],[0,1,3],[1,2,3],[2,0,3]]
    mesh=dict(vertices=vertices,faces=faces)
    return dict(geometry=mesh,collision_parts=[mesh])


def test_generic_mesh_compiles_color_and_separate_collision_without_cad(tmp_path,monkeypatch):
    monkeypatch.setenv('TIANJI_CAD_ROOT',str(tmp_path/'no-library'))
    state=SceneState(tmp_path)
    identifier=state.assets.put(resource())
    cfg=dict(schema_version=1,objects=[item('imported','mesh',asset_id=identifier,color_rgba=[.2,.4,.8,1],
                                                pose_wxyz=[.8,-.7,1,1,0,0,0]),
                                    item('second','mesh',asset_id=identifier,pose_wxyz=[.5,0,1,1,0,0,0])])
    state.replace_configuration(cfg,expected_revision=1)
    runtime=build_marvin_runtime()
    model,data,applied=runtime.scene_editor.apply(state.consume_configuration(),runtime.model,mujoco.MjData(runtime.model))
    assert applied and model.body('scene_imported').geomnum[0]==2
    assert model.body('scene_second').geomnum[0]==2
    assert model.geom('scene_imported_visual').contype[0]==0
    assert model.geom('scene_imported_contact_0').contype[0]==1
    np.testing.assert_allclose(model.geom('scene_imported_visual').rgba,[.2,.4,.8,1])
    for _ in range(50):mujoco.mj_step(model,data)
    assert data.body('scene_imported').xpos[2]<1.


def test_mesh_hash_and_configuration_are_checked_before_persistence(tmp_path):
    state=SceneState(tmp_path)
    identifier=state.assets.put(resource())
    bad=item('mesh','mesh',asset_id=identifier,size_m=[.2,.1,.1])
    with pytest.raises(ValueError):state.replace_configuration(dict(schema_version=1,objects=[bad]),expected_revision=1)
    assert state.snapshot()['config_revision']==1
    path=state.assets.root/(identifier+'.json')
    path.write_text('{}')
    with pytest.raises(ValueError):state.assets.get(identifier)
    with pytest.raises(ValueError):state.assets.get('../outside')
