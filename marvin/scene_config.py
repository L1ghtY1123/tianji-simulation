"""Neutral physical-scene contract. CAD conversion and scene recipes belong to Luna."""
from copy import deepcopy
import math
import re

from .scene_assets import mesh_id


def vector(value, count, name):
    if (not isinstance(value, list) or len(value) != count
            or any(type(v) not in (int, float) or not math.isfinite(v) for v in value)):
        raise ValueError(f'{name} requires {count} finite numbers')
    return value


def validate_configuration(value):
    if (not isinstance(value, dict) or set(value) != {'schema_version', 'objects'}
            or type(value['schema_version']) is not int or value['schema_version'] != 1):
        raise ValueError('scene requires schema_version=1 and objects')
    objects = value['objects']
    if not isinstance(objects, list) or len(objects) > 128:
        raise ValueError('scene supports at most 128 objects')
    names = set()
    for obj in objects:
        required = {'id', 'label', 'shape', 'size_m', 'pose_wxyz', 'color_rgba', 'gravity_enabled', 'fixed', 'mass_kg'}
        if not isinstance(obj, dict) or not required <= obj.keys() or obj.keys() - required - {'asset_id'}:
            raise ValueError('object contains missing or unknown fields')
        name = obj['id']
        if not isinstance(name, str) or not re.fullmatch('[a-z][a-z0-9_]{0,63}', name) or name in names:
            raise ValueError('object IDs must be unique lowercase identifiers')
        names.add(name)
        if not isinstance(obj['label'], str) or not 1 <= len(obj['label']) <= 100:
            raise ValueError('object label requires 1..100 characters')
        shape = obj['shape']
        if shape not in ('box', 'sphere', 'cylinder', 'capsule', 'ellipsoid', 'mesh'):
            raise ValueError('unsupported object shape')
        size = vector(obj['size_m'], 3, 'size_m')
        if any(v <= 0 or v > 6 for v in size):
            raise ValueError('object dimensions must be within (0,6] metres')
        if shape in ('sphere', 'cylinder', 'capsule') and abs(size[0]-size[1]) > 1e-9:
            raise ValueError('round shapes require equal X/Y diameters')
        if shape == 'sphere' and abs(size[0]-size[2]) > 1e-9:
            raise ValueError('sphere requires three equal diameters')
        if shape == 'capsule' and size[2] <= size[0]:
            raise ValueError('capsule total length must exceed its diameter')
        pose = vector(obj['pose_wxyz'], 7, 'pose_wxyz')
        if any(abs(v) > 10 for v in pose[:3]) or abs(sum(v*v for v in pose[3:])-1) > 1e-6:
            raise ValueError('pose requires a unit quaternion and position within +/-10 metres')
        if any(v < 0 or v > 1 for v in vector(obj['color_rgba'], 4, 'color_rgba')):
            raise ValueError('RGBA channels must be within [0,1]')
        if type(obj['gravity_enabled']) is not bool or type(obj['fixed']) is not bool:
            raise ValueError('gravity_enabled and fixed must be booleans')
        if obj['fixed'] and obj['gravity_enabled']:
            raise ValueError('fixed objects cannot enable gravity')
        mass = obj['mass_kg']
        if type(mass) not in (int, float) or not math.isfinite(mass) or not .0001 <= mass <= 1000:
            raise ValueError('mass_kg must be within [0.0001,1000]')
        if shape == 'mesh':
            mesh_id(obj.get('asset_id'))
        elif 'asset_id' in obj:
            raise ValueError('only mesh objects can specify asset_id')
    return deepcopy(value)
