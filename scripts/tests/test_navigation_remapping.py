"""Contract tests for navigation_launch.py behavior_server remapping.

Guards the Nav2 safety invariant that the behavior_server's cmd_vel output is
routed through velocity_smoother in BOTH composition modes (composed and
non-composed), and that no node other than velocity_smoother publishes the
/control/nav_cmd_vel output topic.

The launch file is re-read from disk in setUp on every run, so assertions
always target the live file content rather than a cached parse. Point the
suite at an arbitrary copy of the launch file with the NAV_LAUNCH_PATH
environment variable (used by the mutation self-check).
"""

from __future__ import annotations

import ast
import os
import unittest
from pathlib import Path

from scripts.ws_paths import repo_root

REPO = repo_root()
DEFAULT_LAUNCH = (
    REPO / "navigation" / "hero2025_nav_bringup" / "launch" / "navigation_launch.py"
)
# Overridable so the mutation self-check can run the identical suite against a
# scratch copy of the launch file.
LAUNCH = Path(os.environ.get("NAV_LAUNCH_PATH", DEFAULT_LAUNCH))

BEHAVIOR_OUTPUT = "cmd_vel_controller"
CONTROL_OUTPUT = "/control/nav_cmd_vel"
SMOOTHER_INPUT = "cmd_vel_controller"
SMOOTHER_OUTPUT = "cmd_vel_smoothed"

BRANCHES = ("composed", "non_composed")


def normalize(topic: str) -> str:
    """Strip a leading slash so relative/absolute spellings compare equal.

    With an empty namespace, 'cmd_vel' and '/cmd_vel' resolve to the same
    topic, so the branch-parity check compares the normalized form.
    """
    return topic.lstrip("/")


def _literal(node: ast.AST | None) -> str | None:
    if isinstance(node, ast.Constant) and isinstance(node.value, str):
        return node.value
    return None


def _remap_pairs(node: ast.Call) -> list[tuple[str, str]]:
    pairs: list[tuple[str, str]] = []
    for keyword in node.keywords:
        if keyword.arg != "remappings":
            continue
        if not isinstance(keyword.value, ast.List):
            continue
        for element in keyword.value.elts:
            if not (isinstance(element, ast.Tuple) and len(element.elts) == 2):
                continue
            source = _literal(element.elts[0])
            target = _literal(element.elts[1])
            if source is not None and target is not None:
                pairs.append((source, target))
    return pairs


def _branch_of(call: ast.AST) -> str | None:
    if not isinstance(call, ast.Call):
        return None
    if isinstance(call.func, ast.Name):
        if call.func.id == "GroupAction":
            return "non_composed"
        if call.func.id == "LoadComposableNodes":
            return "composed"
    return None


def build_remap_table(
    source: str,
) -> dict[str, dict[str, list[tuple[str, str]]]]:
    """Map branch -> node name -> [(source topic, target topic), ...]."""
    tree = ast.parse(source)
    tables: dict[str, dict[str, list[tuple[str, str]]]] = {}
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call):
            continue
        branch = _branch_of(node)
        if branch is None:
            continue
        table = tables.setdefault(branch, {})
        for keyword in node.keywords:
            if keyword.arg not in ("actions", "composable_node_descriptions"):
                continue
            if not isinstance(keyword.value, ast.List):
                continue
            for element in keyword.value.elts:
                if not isinstance(element, ast.Call):
                    continue
                name = next(
                    (
                        _literal(kw.value)
                        for kw in element.keywords
                        if kw.arg == "name"
                    ),
                    None,
                )
                if name is None:
                    continue
                remaps = _remap_pairs(element)
                if remaps:
                    table.setdefault(name, []).extend(remaps)
    return tables


class NavigationRemappingContractTests(unittest.TestCase):
    def setUp(self) -> None:
        # Live read on every run - never trust a cached parse of the launch file.
        self.source = LAUNCH.read_text(encoding="utf-8")
        self.tables = build_remap_table(self.source)

    def test_both_branches_remap_behavior_output_to_cmd_vel_controller(self) -> None:
        for branch in BRANCHES:
            with self.subTest(branch=branch):
                remaps = self.tables[branch].get("behavior_server")
                self.assertIsNotNone(
                    remaps, f"{branch} branch must declare behavior_server"
                )
                pairs = {
                    normalize(source): normalize(target)
                    for source, target in (remaps or [])
                }
                self.assertEqual(
                    pairs.get(normalize("cmd_vel")),
                    normalize(BEHAVIOR_OUTPUT),
                    f"{branch} behavior_server must emit {BEHAVIOR_OUTPUT}",
                )

    def test_only_velocity_smoother_remaps_to_control_nav_cmd_vel(self) -> None:
        for branch in BRANCHES:
            with self.subTest(branch=branch):
                owners = [
                    node
                    for node, remaps in self.tables[branch].items()
                    for _, target in remaps
                    if normalize(target) == normalize(CONTROL_OUTPUT)
                ]
                self.assertEqual(
                    owners,
                    ["velocity_smoother"],
                    f"{branch} branch: only velocity_smoother may publish {CONTROL_OUTPUT}",
                )

    def test_behavior_remap_tables_identical_across_branches(self) -> None:
        composed = sorted(
            (normalize(source), normalize(target))
            for source, target in self.tables["composed"]["behavior_server"]
        )
        non_composed = sorted(
            (normalize(source), normalize(target))
            for source, target in self.tables["non_composed"]["behavior_server"]
        )
        self.assertEqual(composed, non_composed)

    def test_controller_and_smoother_remaps_unchanged(self) -> None:
        for branch in BRANCHES:
            with self.subTest(branch=branch):
                controller = dict(
                    (normalize(source), normalize(target))
                    for source, target in self.tables[branch]["controller_server"]
                )
                self.assertEqual(controller.get("cmd_vel"), normalize(SMOOTHER_INPUT))
                smoother = dict(
                    (normalize(source), normalize(target))
                    for source, target in self.tables[branch]["velocity_smoother"]
                )
                self.assertEqual(smoother.get("cmd_vel"), normalize(SMOOTHER_INPUT))
                self.assertEqual(
                    smoother.get(SMOOTHER_OUTPUT), normalize(CONTROL_OUTPUT)
                )


if __name__ == "__main__":
    unittest.main()
