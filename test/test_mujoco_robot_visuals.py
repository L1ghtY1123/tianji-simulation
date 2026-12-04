"""Preserve authored contact geometry while separating simulation/display colors."""

from pathlib import Path
import struct
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from marvin.twin.mujoco_bridge import DEFAULT_URDF, build_marvin_runtime


def test_all_gripper_obj_faces_survive_compile_and_recompile():
    runtime = build_marvin_runtime()
    root = ET.parse(DEFAULT_URDF).getroot()
    # Recompile after the builder's temporary canonical MJCF has been removed.
    models = [runtime.model, runtime.spec.recompile(
        runtime.model, mujoco.MjData(runtime.model)
    )[0]]
    for mesh in root.findall("./link/visual/geometry/mesh"):
        path = Path(DEFAULT_URDF).parent / mesh.get("filename")
        if not path.name.startswith("grip") or path.suffix != ".obj":
            continue
        triangle_count = sum(
            len(line.split()) - 3
            for line in path.read_text().splitlines() if line.startswith("f ")
        )
        for model in models:
            mesh_id = model.mesh(path.stem).id
            assert model.mesh_facenum[mesh_id] == triangle_count, path.name
            geom_ids = np.flatnonzero(model.geom_dataid == mesh_id)
            visible = [i for i in geom_ids if model.geom_group[i] < 3]
            assert len(visible) == 1, path.name
            assert model.geom_contype[visible[0]] == 0
            assert model.geom_conaffinity[visible[0]] == 0
    # The current public model authors the base housing as an STL contact mesh.
    for side in ("L", "R"):
        body_id = runtime.model.body(f"grip{side}_Base").id
        contacts = np.flatnonzero(
            (runtime.model.geom_bodyid == body_id)
            & (runtime.model.geom_contype != 0)
        )
        assert len(contacts) == 1
        assert runtime.model.geom_type[contacts[0]] == mujoco.mjtGeom.mjGEOM_MESH
        assert runtime.model.mesh(runtime.model.geom_dataid[contacts[0]]).name == 'rag100_Base_no_cable__collision'


def test_simulation_uses_neutral_materials():
    model = build_marvin_runtime().model
    root = ET.parse(DEFAULT_URDF).getroot()
    for link in root.findall("link"):
        for index, visual in enumerate(link.findall("visual")):
            mesh = visual.find("geometry/mesh")
            if mesh is None:
                continue
            name = link.get("name")
            filename = Path(mesh.get("filename"))
            if not (name.startswith("Link") and name[4:5].isdigit()) and "WristCam" not in filename.name:
                continue
            node = name if index == 0 else f"{name}:{index + 1}"
            expected = [0., 0., 0.] if 'WristCam' in filename.name else [216 / 255] * 3
            ids = np.flatnonzero(
                (model.geom_dataid == model.mesh(filename.stem).id)
                & (model.geom_bodyid == model.body(name).id)
                & (model.geom_group < 3)
            )
            assert len(ids) == 1
            np.testing.assert_allclose(model.geom_rgba[ids[0], :3], expected, atol=1e-6, err_msg=node)


def test_collision_meshes_use_authored_stl_instead_of_same_named_visual_obj():
    runtime = build_marvin_runtime()
    root = ET.parse(DEFAULT_URDF).getroot()
    models = [runtime.model, runtime.spec.recompile(
        runtime.model, mujoco.MjData(runtime.model)
    )[0]]
    for link in root.findall("link"):
        collision = link.find("collision/geometry/mesh")
        visual = link.find("visual/geometry/mesh")
        if collision is None or visual is None:
            continue
        path = Path(DEFAULT_URDF).parent / collision.get("filename")
        if path.suffix.lower() != ".stl":
            continue
        triangle_count = struct.unpack_from("<I", path.read_bytes(), 80)[0]
        for model in models:
            visual_mesh_id = model.mesh(Path(visual.get("filename")).stem).id
            visual_geoms = np.flatnonzero(
                (model.geom_dataid == visual_mesh_id) & (model.geom_group < 3)
            )
            body_id = model.geom_bodyid[visual_geoms[0]]
            contacts = np.flatnonzero(
                (model.geom_bodyid == body_id) & (model.geom_contype != 0)
                & (model.geom_type == mujoco.mjtGeom.mjGEOM_MESH)
            )
            # Fixed links can share a body; identify by the authored asset name.
            matching = [i for i in contacts if model.mesh(int(model.geom_dataid[i])).name in
                        (path.stem, path.stem + "__collision")]
            assert len(matching) == 1, link.get("name")
            geom_id = matching[0]
            mesh_id = model.geom_dataid[geom_id]
            assert model.mesh_facenum[mesh_id] == triangle_count, path.name
            assert mesh_id != visual_mesh_id, path.name
            assert model.geom_group[geom_id] == 3
            assert model.geom_contype[geom_id] == 1
            assert model.geom_conaffinity[geom_id] == 0
