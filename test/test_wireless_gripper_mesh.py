from pathlib import Path
import unittest
import xml.etree.ElementTree as ET


SIMULATION_ROOT = Path(__file__).resolve().parents[1]
URDF_PATH = SIMULATION_ROOT / "assets" / "marvin_urdf" / "marvin_with_grippers.urdf"
MESH_ROOT = SIMULATION_ROOT / "assets" / "marvin_urdf" / "rag100_050" / "meshes"
SOURCE_MESH = "gripRAG_Base.STL"
WIRELESS_MESH = "gripRAG_Base_wireless.STL"


def _mesh_name(link, kind):
    mesh = link.find(f"{kind}/geometry/mesh")
    if mesh is None:
        raise AssertionError(f"missing {kind} mesh")
    return Path(mesh.attrib["filename"]).name


class WirelessGripperMeshTests(unittest.TestCase):
    def test_mujoco_gripper_bases_use_wireless_mesh_everywhere(self):
        root = ET.parse(URDF_PATH).getroot()
        self.assertTrue((MESH_ROOT / SOURCE_MESH).is_file())
        self.assertTrue((MESH_ROOT / WIRELESS_MESH).is_file())

        for link_name in ("gripL_Base", "gripR_Base"):
            link = root.find(f"./link[@name='{link_name}']")
            self.assertIsNotNone(link)
            self.assertEqual(WIRELESS_MESH, _mesh_name(link, "visual"))
            self.assertEqual(WIRELESS_MESH, _mesh_name(link, "collision"))


if __name__ == "__main__":
    unittest.main()
