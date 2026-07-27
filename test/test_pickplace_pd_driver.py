# ========================================
# MODIFICATION START: keep pickplace demo compatible with torque arm actuators
# ========================================
import ast
from pathlib import Path
import unittest


REPO_ROOT = Path(__file__).resolve().parents[1]
SCRIPT_PATH = REPO_ROOT / "scripts" / "pickplace_demo.py"


def function_node(tree, name):
    return next(
        node
        for node in tree.body
        if isinstance(node, ast.FunctionDef) and node.name == name
    )


def called_names(node):
    return {
        call.func.id
        for call in ast.walk(node)
        if isinstance(call, ast.Call) and isinstance(call.func, ast.Name)
    }


class PickplacePdDriverTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tree = ast.parse(SCRIPT_PATH.read_text(encoding="utf-8"))

    def test_sim_steps_runs_the_standard_torque_pd(self):
        self.assertIn(
            "joint_pd_torque",
            called_names(function_node(self.tree, "sim_steps")),
        )

    def test_joint_and_cartesian_moves_update_pd_references(self):
        self.assertIn(
            "set_arm_reference",
            called_names(function_node(self.tree, "goto_joints")),
        )
        self.assertIn(
            "set_arm_reference",
            called_names(function_node(self.tree, "plan_to_fingertip")),
        )


if __name__ == "__main__":
    unittest.main()
# ========================================
# MODIFICATION END: keep pickplace demo compatible with torque arm actuators
# ========================================
