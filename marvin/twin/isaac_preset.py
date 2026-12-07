"""Seed a new Base scene volume from RoboLab's named M6 workcell fixtures."""
import numpy as np
from pxr import Usd, UsdGeom, UsdPhysics
import trimesh
from scipy.spatial import ConvexHull, QhullError

from .isaac_scene import ACTORS, SCENE_FILE


def mesh_geometry(prim):
    mesh = UsdGeom.Mesh(prim)
    vertices = np.asarray(mesh.GetPointsAttr().Get(), dtype=np.float64)
    counts = np.asarray(mesh.GetFaceVertexCountsAttr().Get(), dtype=np.int64)
    indices = np.asarray(mesh.GetFaceVertexIndicesAttr().Get(), dtype=np.int64)
    starts = np.cumsum(counts) - counts
    faces = []
    for offset in range(1, int(counts.max()) - 1):
        corners = starts[counts > offset + 1]
        faces.append(np.column_stack((indices[corners], indices[corners+offset], indices[corners+offset+1])))
    return vertices, np.concatenate(faces)


def _triangles(vertices, faces):
    # Some source CAD faces repeat a vertex index. They cover no surface.
    a, b, c = faces.T
    faces = faces[(a != b) & (a != c) & (b != c)]
    return dict(vertices=vertices.tolist(), faces=faces.tolist())


def _hull(vertices):
    vertices = np.unique(vertices, axis=0)
    if len(vertices) < 4:
        return None
    try:
        hull = ConvexHull(vertices)
    except QhullError:
        return None
    # Keep the hull vertex budget independent of the tessellation of the source mesh.
    selected, faces = np.unique(hull.simplices.ravel(), return_inverse=True)
    faces = faces.reshape(-1, 3)
    points = vertices[selected]
    triangles = points[faces]
    inward = np.einsum('ij,ij->i', np.cross(triangles[:,1]-triangles[:,0], triangles[:,2]-triangles[:,0]),
                       hull.equations[:, :3]) < 0
    faces[inward] = faces[inward][:, ::-1]
    return _triangles(points, faces)


def _resource(actor, cache, is_bin):
    # Express both visual geometry and convex contacts in the authored actor frame.
    inv = np.linalg.inv(np.asarray(cache.GetLocalToWorldTransform(actor)).T)
    def part(prim):
        vertices, faces = mesh_geometry(prim)
        matrix = inv @ np.asarray(cache.GetLocalToWorldTransform(prim)).T
        return vertices @ matrix[:3,:3].T + matrix[:3,3], faces
    visual = actor.GetChild('SourceCADVisual' if is_bin else 'Geometry')
    verts, faces = part(visual)
    pieces = []
    rear_sections = {}
    for collider in actor.GetChild('Collision').GetChildren():
        if not collider.IsA(UsdGeom.Mesh):
            continue
        points, indices = part(collider)
        if is_bin and collider.GetName() == 'Shell':
            # Base's mesh contract uses convex parts. Split the SDF shell by height
            # and azimuth so a single convex hull cannot seal the bin mouth.
            centers = points[indices].mean(axis=1)
            sector = np.floor((np.arctan2(centers[:,1], centers[:,0]) + np.pi) * 20/(2*np.pi)).astype(int) % 20
            heights = np.digitize(centers[:,2], [.015, .045, .09, .13])
            groups = sector + 20 * heights
            pieces.extend(_hull(points[indices[groups == group]].reshape(-1, 3)) for group in np.unique(groups))
        elif not is_bin and collider.GetName().startswith('Rear_'):
            # The release has 157 native hulls. Pair adjacent rear-section cells to
            # fit the 128-part device format while preserving the separate bosses.
            pair = int(collider.GetName().split('_')[-1]) // 2
            rear_sections.setdefault(pair, []).append(points)
        else:
            pieces.append(_hull(points))
    pieces.extend(_hull(np.concatenate(group)) for group in rear_sections.values())
    if is_bin:
        pad, pad_faces = part(actor.GetChild('Liner').GetChild('Pad'))
        faces, verts = np.concatenate((faces, pad_faces+len(verts))), np.concatenate((verts, pad))
        pieces.append(_hull(pad))
    return dict(geometry=_triangles(verts, faces), collision_parts=[p for p in pieces if p]), np.ptp(verts, axis=0)


def workcell_configuration(store, *, scene_file, into_base):
    stage = Usd.Stage.Open(str(scene_file or SCENE_FILE))
    cache = UsdGeom.XformCache()
    objects = []
    # Keep native templates for explicit copies in older layouts as well as the editable originals.
    for name in ACTORS:
        actor = stage.GetPrimAtPath('/world/'+name)
        fixed = name.startswith('TABLE')
        prim = actor.GetChild('Board') if fixed else actor
        pose = into_base @ np.asarray(cache.GetLocalToWorldTransform(prim)).T
        extra = {}
        if fixed:
            verts, _ = mesh_geometry(prim)
            center = (verts.max(axis=0) + verts.min(axis=0))/2
            pose[:3,3] += pose[:3,:3] @ center
            size = np.ptp(verts, axis=0)
            color, mass = [.80, .80, .80, 1.], 10.
        else:
            is_bin = name.endswith('BIN')
            resource, size = _resource(actor, cache, is_bin)
            extra['asset_id'] = store.put(resource)
            mass = float(UsdPhysics.MassAPI(actor).GetMassAttr().Get())
            color = [.007, .113, .62, 1.] if is_bin else [.025, .025, .025, 1.]
        objects.append(dict(id=name.lower(), label=name, shape='box' if fixed else 'mesh',
                            pose_wxyz=[*pose[:3,3].tolist(), *trimesh.transformations.quaternion_from_matrix(pose).tolist()],
                            size_m=size.tolist(), color_rgba=color, fixed=fixed, gravity_enabled=not fixed,
                            mass_kg=mass, **extra))
    return dict(schema_version=1, objects=objects)
