"""Content-addressed triangle resources; no CAD library or converter dependency."""
from copy import deepcopy
import hashlib
import json
import math
from pathlib import Path
import re


def mesh_id(value):
    if not isinstance(value, str) or not re.fullmatch('[0-9a-f]{64}', value):
        raise ValueError('mesh asset ID must be a SHA-256 digest')
    return value


def validate_triangles(value):
    if not isinstance(value, dict) or set(value) != {'vertices', 'faces'}:
        raise ValueError('mesh requires vertices and triangular faces')
    vertices, faces = value['vertices'], value['faces']
    if not isinstance(vertices, list) or not 4 <= len(vertices) <= 100000:
        raise ValueError('mesh vertex count is outside the supported range')
    if not isinstance(faces, list) or not 4 <= len(faces) <= 200000:
        raise ValueError('mesh triangle count is outside the supported range')
    for vertex in vertices:
        if (not isinstance(vertex, list) or len(vertex) != 3
                or any(type(v) not in (int, float) or not math.isfinite(v) or abs(v) > 3 for v in vertex)):
            raise ValueError('mesh vertices must be finite metre coordinates within +/-3 m')
    for face in faces:
        if (not isinstance(face, list) or len(face) != 3 or len(set(face)) != 3
                or any(type(v) is not int or not 0 <= v < len(vertices) for v in face)):
            raise ValueError('mesh triangles contain invalid indices')
    return deepcopy(value)


def validate_resource(value):
    if not isinstance(value, dict) or set(value) != {'geometry', 'collision_parts'}:
        raise ValueError('resource requires geometry and convex collision parts')
    parts = value['collision_parts']
    if not isinstance(parts, list) or not 1 <= len(parts) <= 128:
        raise ValueError('resource requires 1..128 convex collision parts')
    resource = {'geometry': validate_triangles(value['geometry']),
                'collision_parts': [validate_triangles(part) for part in parts]}
    if sum(len(p['vertices']) for p in resource['collision_parts']) > 100000:
        raise ValueError('collision vertex budget exceeded')
    return resource


def resource_bytes(resource):
    return json.dumps(resource, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()


class MeshAssetStore:
    def __init__(self, root):
        self.root = Path(root)

    def put(self, value):
        resource = validate_resource(value)
        data = resource_bytes(resource)
        identifier = hashlib.sha256(data).hexdigest()
        self.root.mkdir(parents=True, exist_ok=True)
        path = self.root / (identifier + '.json')
        try:
            with path.open('xb') as stream:
                stream.write(data)
        except FileExistsError:
            if path.read_bytes() != data:
                raise ValueError('mesh asset integrity mismatch')
        return identifier

    def get(self, identifier):
        path = self.root / (mesh_id(identifier) + '.json')
        data = path.read_bytes()
        if hashlib.sha256(data).hexdigest() != identifier:
            raise ValueError('mesh asset integrity mismatch')
        return json.loads(data)
