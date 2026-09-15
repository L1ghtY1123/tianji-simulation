"""Keep the authored mesh surfaces and Web display colors in MuJoCo."""

import importlib
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from marvin.project_paths import resolve_tianji_base_root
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
    # The base housing still uses its authored contact box, not visual triangles.
    for side in ("L", "R"):
        body_id = runtime.model.body(f"Link7_{side}").id
        boxes = np.flatnonzero(
            (runtime.model.geom_bodyid == body_id)
            & (runtime.model.geom_type == mujoco.mjtGeom.mjGEOM_BOX)
        )
        assert len(boxes) == 1
        assert runtime.model.geom_contype[boxes[0]] == 1
        np.testing.assert_allclose(runtime.model.geom_size[boxes[0]], [.038, .046, .049])


def test_arm_and_camera_colors_match_public_web_geometry(monkeypatch):
    extension = resolve_tianji_base_root() / "extensions/models/marvin-model"
    monkeypatch.syspath_prepend(str(extension))
    scene_class = importlib.import_module("model_scene").MarvinUrdfScene
    scene = scene_class(Path(DEFAULT_URDF), lambda name: Path(DEFAULT_URDF).parent / name)
    blob = scene.geometry_blob()
    assert blob[:4] == b"MV3D"
    colors = {}
    offset = 8
    for _ in range(struct.unpack_from("<I", blob, 4)[0]):
        name_size = struct.unpack_from("<H", blob, offset)[0]
        offset += 2
        name = blob[offset:offset + name_size].decode()
        offset += name_size
        colors[name], vertices = struct.unpack_from("<II", blob, offset)
        offset += 8 + vertices * 12
        triangles = struct.unpack_from("<I", blob, offset)[0]
        offset += 4 + triangles * 12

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
            color = colors[node]
            expected = [(color >> shift & 255) / 255 for shift in (16, 8, 0)]
            ids = np.flatnonzero(
                (model.geom_dataid == model.mesh(filename.stem).id)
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
