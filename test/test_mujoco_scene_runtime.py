"""Neutral scene revisions preserve the robot and withstand physical contacts."""
import mujoco
import numpy as np
import pytest

from marvin.twin.mujoco_bridge import build_marvin_runtime
from marvin.twin.scene_server import SceneServer
from test_scene_editor import item


def table_and_object(height=.05):
    return dict(schema_version=1, objects=[
        item('table',fixed=True,gravity_enabled=False,size_m=[.8,.8,.04],pose_wxyz=[2,0,.58,1,0,0,0]),
        item('object',size_m=[.05,.05,height],pose_wxyz=[2,0,.85+height/2,1,0,0,0])])


@pytest.mark.parametrize('height',[.05,.3])
def test_dynamic_objects_settle_on_a_thin_fixed_table(height):
    runtime=build_marvin_runtime()
    model,data,_=runtime.scene_editor.apply(dict(config_revision=1,configuration=table_and_object(height)),
                                           runtime.model,mujoco.MjData(runtime.model))
    data.qvel[model.joint('scene_object_free').dofadr[0]+2]=-3.
    minimum=10.
    for _ in range(1500):
        mujoco.mj_step(model,data)
        minimum=min(minimum,float(data.body('scene_object').xpos[2]-height/2))
    assert minimum > .59
    assert data.body('scene_object').xpos[2] == pytest.approx(.6+height/2,abs=.004)


def test_edits_preserve_robot_tree_dynamics_and_measured_joints():
    runtime=build_marvin_runtime()
    old=runtime.model
    data=mujoco.MjData(old)
    data.qpos[:]=np.linspace(0,.15,old.nq)
    data.qvel[:]=np.linspace(0,.02,old.nv)
    data.ctrl[:]=np.linspace(0,.1,old.nu)
    model,new,applied=runtime.scene_editor.apply(dict(config_revision=1,configuration=table_and_object()),old,data)
    assert applied
    for index in range(old.njnt):
        a,b=old.joint(index),model.joint(old.joint(index).name)
        assert new.qpos[b.qposadr[0]] == data.qpos[a.qposadr[0]]
        assert new.qvel[b.dofadr[0]] == data.qvel[a.dofadr[0]]
        assert old.dof_damping[a.dofadr[0]] == model.dof_damping[b.dofadr[0]]
    np.testing.assert_allclose(new.ctrl,data.ctrl)
    for index in range(1,old.nbody):
        a,b=old.body(index),model.body(old.body(index).name)
        assert a.mass[0] == b.mass[0]
        np.testing.assert_allclose(a.inertia,b.inertia)
        assert old.body(int(a.parentid[0])).name == model.body(int(b.parentid[0])).name
    cfg=table_and_object(.2)
    model,new,_=runtime.scene_editor.apply(dict(config_revision=2,configuration=cfg),model,new)
    np.testing.assert_allclose(model.geom('scene_object_geom').size,[.025,.025,.1])
    np.testing.assert_allclose(new.qvel[model.joint('scene_object_free').dofadr[0]:],0)


def test_scene_state_is_latest_only_and_http_health_waits_for_physics(tmp_path):
    import json
    from urllib.error import HTTPError
    from urllib.request import ProxyHandler,build_opener
    server=SceneServer(tmp_path,port=0).start()
    url='http://127.0.0.1:'+str(server.server.server_port)
    opener=build_opener(ProxyHandler({}))
    try:
        with pytest.raises(HTTPError):opener.open(url+'/v1/health')
        first=server.state.replace_configuration(table_and_object(),expected_revision=1)
        second=server.state.replace_configuration(table_and_object(.2),expected_revision=first['config_revision'])
        assert server.state.consume_configuration()['configuration']==second['configuration']
        assert server.state.consume_configuration() is None
        server.state.publish_physics(dict(applied_revision=second['config_revision']))
        with opener.open(url+'/v1/health') as response:assert json.load(response)['ready']
        server.state.report_apply_error(ValueError('invalid mesh'))
        with pytest.raises(HTTPError):opener.open(url+'/v1/health')
    finally:server.close()
