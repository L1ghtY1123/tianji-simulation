"""Compose the RoboLab workcell in Base coordinates and apply Base's physical scene."""
from pathlib import Path

import numpy as np
from trimesh.transformations import quaternion_matrix
import omni.client
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt

ASSETS = Path('/opt/robolab/assets')
RELEASE = Path('/opt/release/TIANJI_PICKPLACE_ATLASBLUE_M6_UPSTREAM_SELF_OFF_RC1')
ROBOT = '/World/M6'
ARTICULATION = ROBOT + '/Robot/Geometry'
SCENE_FILE = ASSETS / 'scenes/_tianji_pickplace_m6.usda'
FIXED_CABINETS = ('TABLE_LEFT', 'TABLE_RIGHT')
ACTORS = ('TABLE_MAIN', *FIXED_CABINETS, 'LEFT_BLUE_BIN', 'RIGHT_BLUE_BIN', 'BLACK_BLOCK')


def build_workcell(stage, robot_usd=None, scene_usd=None):
    # Kit uses omni.client for USD resolution, including on the internal-only network.
    omni.client.add_default_search_path(str(RELEASE.parent))
    robot_file = Path(robot_usd) if robot_usd else ASSETS / 'robots/tianji_m6_rc1.usda'
    scene_file = Path(scene_usd) if scene_usd else SCENE_FILE
    mount = UsdGeom.Xform.Define(stage, ROBOT)
    mount.GetPrim().GetReferences().AddReference(str(robot_file))
    base = stage.GetPrimAtPath(ARTICULATION + '/Link_Base')
    if not base or not stage.GetPrimAtPath(ARTICULATION).HasAPI(UsdPhysics.ArticulationRootAPI):
        raise ValueError(f'M6 articulation missing in {robot_file}. Verify the G44 release and asset paths.')
    # The RoboLab contact layer binds this material to the four Link3 fingertip pads.
    pad = UsdPhysics.MaterialAPI.Get(stage, ROBOT + '/DynamicTaskMaterials/GripperPad')
    if pad:
        pad.CreateStaticFrictionAttr(1.5)
        pad.CreateDynamicFrictionAttr(1.2)
        PhysxSchema.PhysxMaterialAPI.Apply(pad.GetPrim()).CreateFrictionCombineModeAttr('max')
    # The authored cell's origin differs from the controller base by about 20 mm.
    into_base = UsdGeom.XformCache().GetLocalToWorldTransform(base).GetInverse()
    mount.AddTransformOp(opSuffix='baseFrame').Set(into_base)
    cell = UsdGeom.Xform.Define(stage, '/World/Workcell')
    cell.AddTransformOp().Set(into_base)
    # The two cabinets and their support boards stay in the authored room.
    # Editable objects are instantiated by the scene editor at the requested poses.
    for name in ACTORS:
        if name not in FIXED_CABINETS:
            stage.OverridePrim(cell.GetPath().AppendChild(name)).SetActive(False)
    cell.GetPrim().GetReferences().AddReference(str(scene_file), '/world')
    field = stage.GetPrimAtPath(cell.GetPath().AppendPath('AtlasBackground/GaussianField'))
    if not field or field.GetTypeName() != 'ParticleField3DGaussianSplat':
        raise ValueError(f'M6 room is missing its Gaussian field in {scene_file}')
    # The physical front camera is part of the room scan. Its position is in authored workcell metres.
    overview = UsdGeom.Camera.Define(stage, cell.GetPath().AppendChild('Overview'))
    eye = Gf.Vec3d(1.48, -0.025, 0.99)
    target = Gf.Vec3d(0.25, -0.025, 0.82)
    view = Gf.Matrix4d().SetLookAt(eye, target, Gf.Vec3d.ZAxis())
    overview.AddTransformOp().Set(view.GetInverse())
    # A 90-degree horizontal field of view keeps both bins in the 16:9 recording.
    overview.CreateFocalLengthAttr(18.)
    overview.CreateHorizontalApertureAttr(36.)
    overview.CreateVerticalApertureAttr(20.25)
    # The scanned support extends 13 cm in front of the lens. Exclude it from the recording.
    overview.CreateClippingRangeAttr(Gf.Vec2f(0.18, 100.))
    return np.asarray(into_base).T


def mesh(stage, path, data):
    shape = UsdGeom.Mesh.Define(stage, path)
    shape.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(np.asarray(data['vertices'], dtype=np.float32)))
    faces = np.asarray(data['faces'], dtype=np.int32)
    shape.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(faces), 3, dtype=np.int32)))
    shape.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(faces.ravel()))
    shape.CreateSubdivisionSchemeAttr('none')
    return shape


def primitive(stage, path, kind, size):
    x, y, z = size
    if kind == 'box':
        shape = UsdGeom.Cube.Define(stage, path)
        shape.CreateSizeAttr(1.)
        shape.AddScaleOp().Set(Gf.Vec3f(*size))
    elif kind in ('sphere', 'ellipsoid'):
        shape = UsdGeom.Sphere.Define(stage, path)
        shape.CreateRadiusAttr(x / 2)
        if kind == 'ellipsoid' and (y != x or z != x):
            # PhysX represents a sphere with a uniform radius. Use a convex surface
            # for a true three-axis ellipsoid in both rendering and collision.
            from math import cos, pi, sin
            stage.RemovePrim(path)
            vertices = [(0, 0, -z/2)]
            for ring in range(1, 16):
                lat = pi * (ring / 16 - .5)
                vertices.extend((x/2 * cos(lat) * cos(a * pi/16),
                                 y/2 * cos(lat) * sin(a * pi/16), z/2 * sin(lat)) for a in range(32))
            top = len(vertices)
            vertices.append((0, 0, z/2))
            faces = []
            for a in range(32):
                b = (a+1) % 32
                faces.extend(((0, 1+b, 1+a), (top, top-32+a, top-32+b)))
                for n in range(1, top-32, 32):
                    faces.extend(((n+a, n+b, n+32+b), (n+a, n+32+b, n+32+a)))
            shape = mesh(stage, path, dict(vertices=vertices, faces=faces))
            UsdPhysics.MeshCollisionAPI.Apply(shape.GetPrim()).CreateApproximationAttr('convexHull')
    else:
        schema = UsdGeom.Capsule if kind == 'capsule' else UsdGeom.Cylinder
        shape = schema.Define(stage, path)
        shape.CreateAxisAttr('Z')
        shape.CreateRadiusAttr(x / 2)
        shape.CreateHeightAttr(z - x if kind == 'capsule' else z)
    return shape


def pose_matrix(item):
    pose = item['pose_wxyz']
    transform = quaternion_matrix(pose[3:])
    transform[:3, 3] = pose[:3]
    return transform


class IsaacSceneEditor:
    def __init__(self, stage, scene_file, into_base, preset):
        self.target = UsdGeom.Xform.Define(stage, '/World/ConfiguredScene').GetPrim()
        self.scene_file = str(scene_file or SCENE_FILE)
        self.into_base = into_base
        self.native = {item['id']: item for item in preset['objects']}
        self.by_mesh = {item['asset_id']: item for item in preset['objects'] if item['shape'] == 'mesh'}
        source = Usd.Stage.Open(self.scene_file)
        self.source_roots = [p.GetName() for p in source.GetDefaultPrim().GetChildren()
                             if p.GetName() != 'Looks' and not p.IsAbstract()]
        self.layer = None
        self.revision = 0
        self.generation = 0

    def _native_item(self, item):
        source, sep, suffix = item['id'].rpartition('_')
        default = self.native.get(item['id'])
        if default is None and sep and suffix.isdecimal():
            default = self.native.get(source)
        if default and default['shape'] == item['shape'] and default.get('asset_id') == item.get('asset_id'):
            return default
        return self.by_mesh.get(item.get('asset_id'))

    def _place_native(self, draft, path, item, default):
        # Referencing the whole scene retains the authored material and inherit targets
        # used by the wood, foam and the block decals. Mask other actors BEFORE composing.
        root = UsdGeom.Xform.Define(draft, path)
        name = default['id'].upper()
        for other in self.source_roots:
            if other != name:
                draft.OverridePrim(root.GetPath().AppendChild(other)).SetActive(False)
        root.GetPrim().GetReferences().AddReference(self.scene_file, '/world')
        scale = np.diag([*(np.asarray(item['size_m']) / default['size_m']), 1.])
        change = pose_matrix(item) @ scale @ np.linalg.inv(pose_matrix(default)) @ self.into_base
        root.AddTransformOp(opSuffix='configured').Set(Gf.Matrix4d(change.T.tolist()))
        body = root.GetPrim().GetChild(name)
        if name.endswith('_BIN'):
            # The visual shell is explicitly disabled for collision in the release. Keep
            # the SDF shell and liner as the only contacts with the inside of the bin.
            shell = body.GetChild('SourceCADVisual')
            if UsdPhysics.CollisionAPI(shell).GetCollisionEnabledAttr().Get() is False:
                shell.RemoveAPI(UsdPhysics.CollisionAPI)
                shell.RemoveAPI(UsdPhysics.MeshCollisionAPI)
        # HTML colour controls round each channel to eight bits. Choosing the
        # preset colour must restore its original wood, print or foam material.
        if not np.allclose(item['color_rgba'], default['color_rgba'], rtol=0., atol=.5/255):
            surface = body.GetChild('Board' if name.startswith('TABLE') else
                                    'Geometry' if name == 'BLACK_BLOCK' else 'SourceCADVisual')
            mat = UsdShade.Material.Define(draft, path + '/ConfiguredSurface')
            shader = UsdShade.Shader.Define(draft, path + '/ConfiguredSurface/Shader')
            shader.CreateIdAttr('UsdPreviewSurface')
            color = Gf.ConvertDisplayToLinear(Gf.Vec3f(*item['color_rgba'][:3]))
            shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(color)
            shader.CreateInput('opacity', Sdf.ValueTypeNames.Float).Set(item['color_rgba'][3])
            mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
            UsdShade.MaterialBindingAPI.Apply(surface).Bind(mat, bindingStrength=UsdShade.Tokens.strongerThanDescendants)
        if not item['fixed'] or body.HasAPI(UsdPhysics.RigidBodyAPI):
            UsdPhysics.RigidBodyAPI.Apply(body).CreateRigidBodyEnabledAttr(not item['fixed'])
        if not item['fixed']:
            PhysxSchema.PhysxRigidBodyAPI.Apply(body).CreateDisableGravityAttr(not item['gravity_enabled'])
            UsdPhysics.MassAPI.Apply(body).CreateMassAttr(item['mass_kg'])

    def apply(self, request):
        revision = request['config_revision']
        layer = Sdf.Layer.CreateAnonymous('base-scene.usda')
        draft = Usd.Stage.Open(layer)
        UsdGeom.Xform.Define(draft, '/Configuration')
        root = f'/Configuration/Revision_{revision}'
        UsdGeom.Xform.Define(draft, root)
        material = UsdShade.Material.Define(draft, root + '/ContactMaterial')
        contact = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
        contact.CreateStaticFrictionAttr(1.)
        contact.CreateDynamicFrictionAttr(1.)
        for item in request['configuration']['objects']:
            path = root + '/' + item['id']
            default = self._native_item(item)
            if default is not None:
                self._place_native(draft, path, item, default)
                continue
            body = UsdGeom.Xform.Define(draft, path)
            xyz, quat = item['pose_wxyz'][:3], item['pose_wxyz'][3:]
            body.AddTranslateOp().Set(Gf.Vec3d(*xyz))
            body.AddOrientOp().Set(Gf.Quatf(quat[0], Gf.Vec3f(*quat[1:])))
            if not item['fixed']:
                UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
                PhysxSchema.PhysxRigidBodyAPI.Apply(body.GetPrim()).CreateDisableGravityAttr(not item['gravity_enabled'])
                UsdPhysics.MassAPI.Apply(body.GetPrim()).CreateMassAttr(item['mass_kg'])
            if item['shape'] == 'mesh':
                data = request['mesh_resources'][item['asset_id']]
                visual = mesh(draft, path + '/Visual', data['geometry'])
                for idx, part in enumerate(data['collision_parts']):
                    hull = mesh(draft, path + f'/Contact_{idx}', part)
                    hull.CreateVisibilityAttr('invisible')
                    UsdPhysics.CollisionAPI.Apply(hull.GetPrim())
                    UsdPhysics.MeshCollisionAPI.Apply(hull.GetPrim()).CreateApproximationAttr('convexHull')
            else:
                visual = primitive(draft, path + '/Shape', item['shape'], item['size_m'])
                UsdPhysics.CollisionAPI.Apply(visual.GetPrim())
            visual.CreateDisplayColorAttr([Gf.ConvertDisplayToLinear(Gf.Vec3f(*item['color_rgba'][:3]))])
            visual.CreateDisplayOpacityAttr([item['color_rgba'][3]])
            UsdShade.MaterialBindingAPI.Apply(body.GetPrim()).Bind(material, materialPurpose='physics')
        # Limit the USD resync notice to this subtree. A root sublayer change also
        # invalidates the live PhysX articulation handles outside the edited scene.
        self.target.GetReferences().SetReferences([Sdf.Reference(layer.identifier, '/Configuration')])
        self.layer, self.revision = layer, revision
        self.generation += 1
