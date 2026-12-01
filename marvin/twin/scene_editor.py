"""Compile Luna's neutral scene in the physics thread, without calling Base."""
from contextlib import nullcontext
from copy import deepcopy

import mujoco
import numpy as np

from ..scene_config import validate_configuration
from ..scene_objects import add_objects


class MujocoSceneEditor:
    def __init__(self, *, spec):
        self._robot_spec = spec.copy()
        self.configuration = {'schema_version': 1, 'objects': []}
        self.applied_revision = 0
        self._runtime = None

    def bind_runtime(self, runtime):
        self._runtime = runtime

    def apply(self, snapshot, model, data, viewer=None, startup_qpos=None):
        revision = snapshot.get('config_revision')
        if type(revision) is not int or revision < 1:
            raise ValueError('scene revision must be a positive integer')
        if revision <= self.applied_revision:
            return model, data, False
        configuration = validate_configuration(snapshot.get('configuration'))
        candidate = self._robot_spec.copy()
        add_objects(candidate, configuration, snapshot.get('mesh_resources', {}))
        # Invalid meshes must leave the running model intact.
        new_model = candidate.compile()
        new_data = mujoco.MjData(new_model)
        resetting = snapshot.get('reset_robot') is True
        if resetting and startup_qpos is None:
            raise ValueError('initial robot configuration required for reset')
        with nullcontext() if viewer is None else viewer.lock():
            for index in range(model.njnt):
                old_joint = model.joint(index)
                if old_joint.name.startswith('scene_'):
                    continue
                new_joint = new_model.joint(old_joint.name)
                joint_type = int(old_joint.type[0])
                nq = 7 if joint_type == mujoco.mjtJoint.mjJNT_FREE else 4 if joint_type == mujoco.mjtJoint.mjJNT_BALL else 1
                nv = 6 if nq == 7 else 3 if nq == 4 else 1
                old_q, new_q = int(old_joint.qposadr[0]), int(new_joint.qposadr[0])
                old_v, new_v = int(old_joint.dofadr[0]), int(new_joint.dofadr[0])
                if resetting:
                    new_data.qpos[new_q:new_q+nq] = startup_qpos[old_joint.name]
                else:
                    new_data.qpos[new_q:new_q+nq] = data.qpos[old_q:old_q+nq]
                    new_data.qvel[new_v:new_v+nv] = data.qvel[old_v:old_v+nv]
            if new_model.nu != model.nu or new_model.na != model.na:
                raise ValueError('scene compilation changed robot actuators')
            if not resetting:
                new_data.ctrl[:] = data.ctrl
                new_data.act[:] = data.act
                new_data.time = data.time
            mujoco.mj_forward(new_model, new_data)
            if not np.isfinite(new_data.qpos).all():
                raise ValueError('compiled scene has invalid positions')
        self.configuration = deepcopy(configuration)
        self.applied_revision = revision
        if self._runtime is not None:
            self._runtime.model = new_model
            self._runtime.spec = candidate
        return new_model, new_data, True

    def actual_physics_state(self, model, data):
        # Physical object poses are never exported to robot observations.
        return {'applied_revision': self.applied_revision}
