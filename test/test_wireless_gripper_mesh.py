from pathlib import Path
import unittest
import xml.etree.ElementTree as ET


SIMULATION_ROOT = Path(__file__).resolve().parents[1]
URDF_PATH = SIMULATION_ROOT / "assets" / "marvin_urdf" / "marvin_with_grippers.urdf"


def _mesh_name(link, kind):
    mesh = link.find(f"{kind}/geometry/mesh")
    if mesh is None:
        raise AssertionError(f"missing {kind} mesh")
    return Path(mesh.attrib["filename"]).name


class WirelessGripperMeshTests(unittest.TestCase):
    def test_mujoco_gripper_bases_use_wireless_mesh_everywhere(self):
        root = ET.parse(URDF_PATH).getroot()
        for side in ("L", "R"):
            link_name = f"grip{side}_Base"
            link = root.find(f"./link[@name='{link_name}']")
            self.assertIsNotNone(link)
            self.assertEqual(f"grip{side}_Base_no_cable.obj", _mesh_name(link, "visual"))
            self.assertIsNone(link.find("collision/geometry/mesh"))
            self.assertEqual("0.076 0.092 0.098", link.find("collision/geometry/box").get("size"))
            mesh = link.find("visual/geometry/mesh")
            self.assertTrue((URDF_PATH.parent / mesh.get("filename")).is_file())


if __name__ == "__main__":
    unittest.main()
