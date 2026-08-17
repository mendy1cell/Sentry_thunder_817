"""Contract tests for the exclusive LIO backend selector launch file."""

from __future__ import annotations

import ast
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
LAUNCH = REPO / "planning" / "hero2025_nav_bringup" / "launch" / "lio_bringup.launch.py"


class LioSelectorContractTests(unittest.TestCase):
    def setUp(self) -> None:
        self.source = LAUNCH.read_text()
        self.tree = ast.parse(self.source)

    def test_only_normalized_backend_launches_included(self) -> None:
        self.assertIn("hero_super_lio.launch.py", self.source)
        self.assertIn("hero_small_point_lio.launch.py", self.source)
        self.assertNotIn("Livox_mid360.py", self.source)
        self.assertNotIn("mid360_lm.launch.py", self.source)

    def test_backend_validation_present(self) -> None:
        self.assertIn("validate_backend", self.source)
        self.assertIn("super_lio", self.source)
        self.assertIn("small_point_lio", self.source)
        self.assertIn("disabled", self.source)
        self.assertIn("RuntimeError", self.source)

    def test_default_backend_is_disabled(self) -> None:
        self.assertIn("default_value='disabled'", self.source)

    def test_exactly_one_backend_per_condition(self) -> None:
        conditions = []
        for node in ast.walk(self.tree):
            if isinstance(node, ast.Call) and isinstance(node.func, ast.Name):
                if node.func.id == "IfCondition":
                    conditions.append(ast.unparse(node))
        self.assertEqual(len(conditions), 3)
        for condition in conditions:
            self.assertIn("backend", condition)

    def test_no_hardware_or_serial_actions(self) -> None:
        self.assertNotIn("hardware_bridge", self.source)
        self.assertNotIn("serial", self.source.lower())


if __name__ == "__main__":
    unittest.main()
