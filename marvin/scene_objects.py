"""Neutral primitives and convex CAD geometry compiled through public MjSpec APIs."""
import mujoco


def add_objects(spec, configuration, mesh_resources):
    pads = gripper_pad_names(spec)
    mesh_names = {mesh.name for mesh in spec.meshes}
    for item in configuration['objects']:
        name = 'scene_' + item['id']
        body = spec.worldbody.add_body(name=name, pos=item['pose_wxyz'][:3], quat=item['pose_wxyz'][3:],
                                       gravcomp=0. if item['gravity_enabled'] else 1.)
        if not item['fixed']:
            body.add_freejoint(name=name+'_free')
        shape = item['shape']
        contact = dict(friction=[1., .01, .001], priority=0 if item['fixed'] else 1,
                       solref=[.003, 1.], solimp=[.95,.99,.001,.5,2.])
        if shape == 'mesh':
            identifier = item['asset_id']
            resource = mesh_resources[identifier]
            visual = add_mesh(spec, mesh_names, 'scene_mesh_'+identifier, resource['geometry'], convex=False)
            body.add_geom(name=name+'_visual', type=mujoco.mjtGeom.mjGEOM_MESH, meshname=visual,
                          contype=0, conaffinity=0, mass=0., rgba=item['color_rgba'])
            mass = item['mass_kg'] / len(resource['collision_parts'])
            for index, part in enumerate(resource['collision_parts']):
                mesh = add_mesh(spec, mesh_names, f'scene_collision_{identifier}_{index}', part, convex=True)
                body.add_geom(name=f'{name}_contact_{index}', type=mujoco.mjtGeom.mjGEOM_MESH,
                              meshname=mesh, mass=mass, group=3, **contact)
        else:
            x, y, z = item['size_m']
            types = dict(box=mujoco.mjtGeom.mjGEOM_BOX, sphere=mujoco.mjtGeom.mjGEOM_SPHERE,
                         cylinder=mujoco.mjtGeom.mjGEOM_CYLINDER, capsule=mujoco.mjtGeom.mjGEOM_CAPSULE,
                         ellipsoid=mujoco.mjtGeom.mjGEOM_ELLIPSOID)
            size = [x/2,y/2,z/2]
            if shape == 'sphere': size = [x/2,0.,0.]
            if shape == 'cylinder': size = [x/2,z/2,0.]
            if shape == 'capsule': size = [x/2,(z-x)/2,0.]
            body.add_geom(name=name+'_geom', type=types[shape], size=size,
                          mass=item['mass_kg'], rgba=item['color_rgba'], **contact)

        if not item['fixed']:
            for surface in body.geoms:
                if not (surface.contype or surface.conaffinity):
                    continue
                slide, twist, roll = surface.friction
                for pad in pads:
                    # A finite finger pad resists twisting about its contact normal.
                    spec.add_pair(geomname1=pad, geomname2=surface.name, condim=4,
                                  friction=[slide, slide, twist, roll, roll],
                                  solref=surface.solref, solimp=surface.solimp)


def gripper_pad_names(spec):
    names = []
    for side in ('L', 'R'):
        for jaw in ('L', 'R'):
            body = spec.body(f'grip{side}_Link3_{jaw}')
            if body is None:
                continue
            for index, geom in enumerate(body.geoms):
                if geom.contype or geom.conaffinity:
                    if not geom.name:
                        geom.name = f'{body.name}_pad_{index}'
                    names.append(geom.name)
    return names


def add_mesh(spec, mesh_names, name, geometry, *, convex):
    # MjSpec's name lookup is not refreshed after every insertion in one edit.
    if name not in mesh_names:
        spec.add_mesh(name=name, uservert=[v for row in geometry['vertices'] for v in row],
                      userface=[i for row in geometry['faces'] for i in row],
                      inertia=mujoco.mjtMeshInertia.mjMESH_INERTIA_CONVEX if convex else mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL)
        mesh_names.add(name)
    return name
