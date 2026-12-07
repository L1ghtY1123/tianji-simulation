"""Persist the last Luna recipe and exchange revisions with the physics thread."""
from copy import deepcopy
import json
from pathlib import Path
import threading
import time
from uuid import uuid4

from ..scene_assets import MeshAssetStore
from ..scene_config import validate_configuration


class SceneState:
    def __init__(self, root, initial_configuration=None, *, environment_object_ids=()):
        self.root = Path(root)
        self.assets = MeshAssetStore(self.root/'meshes')
        self.instance_id = str(uuid4())
        self._lock = threading.RLock()
        self._environment_object_ids = frozenset(environment_object_ids)
        path = self.root/'scene.json'
        persisted = path.is_file()
        if persisted:
            stored = json.loads(path.read_bytes())
        else:
            configuration = initial_configuration(self.assets) if initial_configuration else {'schema_version': 1, 'objects': []}
            stored = {'config_revision': 1, 'configuration': configuration}
        self.configuration = validate_configuration(stored['configuration'])
        self.config_revision = stored['config_revision']
        if type(self.config_revision) is not int or self.config_revision < 1:
            raise ValueError('invalid persisted scene revision')
        self.applied_revision = 0
        self._last_physics_time = 0.
        self._persisted_revision = self.config_revision if persisted else 0
        if self._environment_object_ids:
            objects = self.configuration['objects']
            editable = [obj for obj in objects if obj['id'] not in self._environment_object_ids]
            self.configuration['objects'] = editable
            if persisted and len(editable) != len(objects):
                # Outstanding edits to the old fixture list must reload before applying.
                self.config_revision += 1
        self._last_persist_attempt = 0.
        self._apply_error = None
        self._pending = self._request_snapshot()

    def _request_snapshot(self):
        resources = {}
        for obj in self.configuration['objects']:
            if obj['shape'] == 'mesh':
                identifier = obj['asset_id']
                if identifier not in resources:
                    resources[identifier] = self.assets.get(identifier)
                vertices = resources[identifier]['geometry']['vertices']
                extents = [max(v[i] for v in vertices)-min(v[i] for v in vertices) for i in range(3)]
                if any(abs(a-b) > 1e-6 for a,b in zip(extents,obj['size_m'])):
                    raise ValueError('CAD dimensions must match the registered mesh')
        return dict(config_revision=self.config_revision, configuration=deepcopy(self.configuration), mesh_resources=resources)

    def snapshot(self):
        with self._lock:
            return dict(ok=True, runtime_mode='simulation', provider='tianji-simulation',
                        instance_id=self.instance_id, configuration=deepcopy(self.configuration),
                        config_revision=self.config_revision, applied_revision=self.applied_revision,
                        ready=time.monotonic()-self._last_physics_time < 3 and self.applied_revision == self.config_revision and self._apply_error is None,
                        apply_error=self._apply_error)

    def replace_configuration(self, configuration, *, expected_revision):
        normalized = validate_configuration(configuration)
        with self._lock:
            if type(expected_revision) is not int or expected_revision != self.config_revision:
                raise ValueError('scene revision conflict; reload before editing')
            for obj in normalized['objects']:
                if obj['id'] in self._environment_object_ids:
                    raise ValueError(f"scene object {obj['id']} belongs to the fixed environment")
            old_configuration, old_revision = self.configuration, self.config_revision
            self.configuration, self.config_revision = normalized, self.config_revision+1
            try:
                pending = self._request_snapshot()
            except Exception:
                self.configuration, self.config_revision = old_configuration, old_revision
                raise
            self._pending = pending
            self._apply_error = None
            return self.snapshot()

    def reset(self, *, expected_revision):
        with self._lock:
            result = self.replace_configuration(self.configuration, expected_revision=expected_revision)
            self._pending['reset_robot'] = True
            return result

    def consume_configuration(self):
        with self._lock:
            pending, self._pending = self._pending, None
            return pending

    def publish_physics(self, payload):
        with self._lock:
            self.applied_revision = payload['applied_revision']
            self._last_physics_time = time.monotonic()
            # Persist only a compiled revision. A bad draft cannot prevent the
            # next Simulation startup and thereby block Base/Luna recovery.
            if (self.applied_revision == self.config_revision and self._persisted_revision != self.config_revision
                    and self._last_physics_time-self._last_persist_attempt >= 2.):
                self._last_persist_attempt = self._last_physics_time
                try:
                    self.root.mkdir(parents=True,exist_ok=True)
                    temporary = self.root/'scene.json.tmp'
                    temporary.write_text(json.dumps(dict(configuration=self.configuration,
                        config_revision=self.config_revision),allow_nan=False)+'\n')
                    temporary.replace(self.root/'scene.json')
                    self._persisted_revision = self.config_revision
                    self._apply_error = None
                except OSError:
                    self._apply_error = 'Applied scene could not be saved; check Simulation storage'

    def report_apply_error(self, error):
        with self._lock:
            self._apply_error = None if error is None else str(error)
