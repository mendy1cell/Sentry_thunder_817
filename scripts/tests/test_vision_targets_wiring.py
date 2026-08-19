"""F2-fix contract test: the vision-target seam (B1) is plumbed end to end.

F2 blocker B1 (``.omo/evidence/final-F2-code-quality.md`` §B1): the node
defaults ``mask_id_enabled=true`` while ``vision_targets.launch.py`` passed
no perception parameters, so autoaim_tracker deterministically crashed at
startup on every vision-targets-enabled path and no gate observed it.

Guards the fix at launch-parse level:

1. ``vision_targets.launch.py`` declares ``mask_id_enabled`` (default
   'false' — the sentry27.yaml ``perception.mask_id_enabled: false`` fact),
   ``color_map_file`` and ``yaml_file`` (default ''), and passes all three
   to the autoaim_tracker node.
2. ``modes_launch.py`` and ``sentry_bringup.launch.py`` declare and forward
   the same arguments (pass-through defaults; enabling the mask requires
   profile-backed paths validated by scripts/robot_profile_validation.py).
3. ``smoke_sentry_bringup.py`` observes the previously-dead node: an
   expect-list liveness assertion on the integrated path plus a fail-closed
   probe asserting the loud FATAL when mask_id_enabled:=true has no paths.

Standard-library only (AST over the launch sources; no ROS imports).
"""

from __future__ import annotations

import ast
import unittest
from pathlib import Path

from scripts.ws_paths import repo_root

REPO = repo_root()
BRINGUP = REPO / "navigation" / "hero2025_nav_bringup" / "launch"
VISION_LAUNCH = BRINGUP / "vision_targets.launch.py"
MODES_LAUNCH = BRINGUP / "modes_launch.py"
TOP_LAUNCH = BRINGUP / "sentry_bringup.launch.py"
SMOKE = REPO / "scripts" / "smoke_sentry_bringup.py"

SEAM_ARGS = ("mask_id_enabled", "color_map_file", "yaml_file")
MASK_FATAL_FRAGMENT = "MaskID filtering is enabled"


def _launch_arguments(source: str) -> dict[str, str | None]:
    """Return {argument_name: default_value} for every DeclareLaunchArgument."""
    arguments: dict[str, str | None] = {}
    for node in ast.walk(ast.parse(source)):
        if not isinstance(node, ast.Call) or not isinstance(node.func, ast.Name):
            continue
        if node.func.id != "DeclareLaunchArgument" or not node.args:
            continue
        if not isinstance(node.args[0], ast.Constant):
            continue
        name = node.args[0].value
        if not isinstance(name, str):
            continue
        default = None
        for keyword in node.keywords:
            if keyword.arg == "default_value" and isinstance(
                    keyword.value, ast.Constant):
                value = keyword.value.value
                if isinstance(value, str):
                    default = value
        arguments[name] = default
    return arguments


def _include_argument_key_sets(source: str, include_basename: str) -> list[set[str]]:
    """Launch-argument key sets forwarded to each include of the basename."""
    key_sets: list[set[str]] = []
    for node in ast.walk(ast.parse(source)):
        if not isinstance(node, ast.Call) or not isinstance(node.func, ast.Name):
            continue
        if node.func.id != "IncludeLaunchDescription":
            continue
        references = any(
            isinstance(child, ast.Constant) and isinstance(child.value, str)
            and child.value.endswith(include_basename)
            for child in ast.walk(node)
        )
        if not references:
            continue
        for keyword in node.keywords:
            if keyword.arg != "launch_arguments":
                continue
            value = keyword.value
            if isinstance(value, ast.Call) and isinstance(value.func, ast.Attribute):
                value = value.func.value  # unwrap dict.items()
            if isinstance(value, ast.Dict):
                key_sets.append({
                    key.value for key in value.keys
                    if isinstance(key, ast.Constant) and isinstance(key.value, str)
                })
    return key_sets


def _node_parameter_keys(source: str, node_name: str) -> set[str]:
    """Parameter dict keys passed to the Node action named ``node_name``."""
    keys: set[str] = set()
    for node in ast.walk(ast.parse(source)):
        if not isinstance(node, ast.Call) or not isinstance(node.func, ast.Name):
            continue
        if node.func.id != "Node":
            continue
        if not any(
                keyword.arg == "name"
                and isinstance(keyword.value, ast.Constant)
                and keyword.value.value == node_name
                for keyword in node.keywords):
            continue
        for keyword in node.keywords:
            if keyword.arg != "parameters":
                continue
            value = keyword.value
            elements = value.elts if isinstance(value, (ast.List, ast.Tuple)) else [value]
            for element in elements:
                if isinstance(element, ast.Dict):
                    keys |= {
                        key.value for key in element.keys
                        if isinstance(key, ast.Constant) and isinstance(key.value, str)
                    }
    return keys


class VisionTargetsSeamWiringTests(unittest.TestCase):
    """The perception profile facts must reach the autoaim_tracker node."""

    def test_vision_targets_declares_profile_fact_defaults(self) -> None:
        arguments = _launch_arguments(VISION_LAUNCH.read_text(encoding="utf-8"))
        self.assertEqual(
            arguments.get("mask_id_enabled"),
            "false",
            "mask_id_enabled must default to the profile's declared false",
        )
        self.assertEqual(arguments.get("color_map_file"), "")
        self.assertEqual(arguments.get("yaml_file"), "")

    def test_autoaim_tracker_receives_seam_parameters(self) -> None:
        keys = _node_parameter_keys(
            VISION_LAUNCH.read_text(encoding="utf-8"), "autoaim_tracker")
        self.assertTrue(
            set(SEAM_ARGS) <= keys,
            f"autoaim_tracker parameters missing {set(SEAM_ARGS) - keys}",
        )

    def test_modes_launch_declares_and_forwards_seam_arguments(self) -> None:
        source = MODES_LAUNCH.read_text(encoding="utf-8")
        arguments = _launch_arguments(source)
        self.assertEqual(arguments.get("mask_id_enabled"), "false")
        self.assertEqual(arguments.get("color_map_file"), "")
        self.assertEqual(arguments.get("yaml_file"), "")
        key_sets = _include_argument_key_sets(source, "vision_targets.launch.py")
        self.assertTrue(
            key_sets and any(set(SEAM_ARGS) <= keys for keys in key_sets),
            "modes_launch must forward the seam arguments to vision_targets",
        )

    def test_sentry_bringup_declares_and_forwards_seam_arguments(self) -> None:
        source = TOP_LAUNCH.read_text(encoding="utf-8")
        arguments = _launch_arguments(source)
        for name in SEAM_ARGS:
            self.assertIn(
                name, arguments,
                f"sentry_bringup must declare pass-through {name}",
            )
        key_sets = _include_argument_key_sets(source, "modes_launch.py")
        self.assertTrue(
            key_sets and any(set(SEAM_ARGS) <= keys for keys in key_sets),
            "sentry_bringup must forward the seam arguments to modes_launch",
        )

    def test_smoke_observes_autoaim_tracker_liveness(self) -> None:
        source = SMOKE.read_text(encoding="utf-8")
        self.assertIn(
            '"/autoaim_tracker"',
            source,
            "the smoke must assert the fusion node is alive on a "
            "vision-targets-enabled path (F2 B1: dead node was invisible)",
        )

    def test_smoke_probes_mask_enabled_fail_closed(self) -> None:
        source = SMOKE.read_text(encoding="utf-8")
        self.assertIn(
            "mask_id_enabled:=true",
            source,
            "the smoke must exercise mask_id_enabled:=true without paths",
        )
        self.assertIn(MASK_FATAL_FRAGMENT, source)


if __name__ == "__main__":
    unittest.main()
