"""Task 9 contract test: unified top-level bringup modes and graph contracts.

Asserts the two-mode top-level surface (``sentry_bringup.launch.py``)
across the artifacts that must agree: the launch file (AST: composition
only, exactly two modes, safe no-selection default), the frozen spec
(``scripts/runtime_contract_spec.py`` TOP_LEVEL_* constants), the runtime
contract YAML (``config/contracts/sentry_bringup.yaml``), and the underlying
``MODE_SPECS`` ownership table (single MCU writer / referee / chassis
publisher per top-level mode).
"""

from __future__ import annotations

import ast
import unittest
from pathlib import Path

import yaml

from scripts.runtime_contract_spec import (
    MODE_SPECS,
    TOP_LEVEL_MODE_NAMES,
    TOP_LEVEL_MODE_SPECS,
)
from scripts.ws_paths import repo_root

REPO = repo_root()
BRINGUP = REPO / "navigation" / "hero2025_nav_bringup"
LAUNCH = BRINGUP / "launch" / "sentry_bringup.launch.py"
CONTRACT_YAML = BRINGUP / "config" / "contracts" / "sentry_bringup.yaml"
SMOKE = REPO / "scripts" / "smoke_sentry_bringup.py"
GATE_TEST = REPO / "scripts" / "tests" / "test_gate_fail_fast.py"


def _string_constants(node: ast.AST) -> set[str]:
    return {
        child.value
        for child in ast.walk(node)
        if isinstance(child, ast.Constant) and isinstance(child.value, str)
    }


class SentryBringupLaunchTests(unittest.TestCase):
    """The top-level launch is pure composition with a safe default."""

    def setUp(self) -> None:
        self.source = LAUNCH.read_text(encoding="utf-8")
        self.tree = ast.parse(self.source)

    def test_launch_exists_and_parses(self) -> None:
        self.assertTrue(LAUNCH.is_file())

    def test_exposes_exactly_two_modes(self) -> None:
        assignment = next(
            node
            for node in self.tree.body
            if isinstance(node, ast.Assign)
            and isinstance(node.targets[0], ast.Name)
            and node.targets[0].id == "TOP_LEVEL_MODES"
        )
        self.assertEqual(
            sorted(_string_constants(assignment.value)),
            ["integrated", "sim"],
        )
        self.assertEqual(TOP_LEVEL_MODE_NAMES, ("integrated", "sim"))

    def test_default_selection_is_zero_node_safe_state(self) -> None:
        # The mode argument defaults to the empty no-selection value: zero
        # nodes, no motion, no serial. Hardware NEVER activates by default.
        self.assertIn("default_value=''", self.source)
        self.assertIn("OpaqueFunction", self.source)
        self.assertIn("RuntimeError", self.source)

    def test_pure_composition_no_direct_nodes(self) -> None:
        # Serial ownership is delegated to the mode-scoped contracts inside
        # modes_launch.py; the top level must not add graph nodes of its own.
        for node in ast.walk(self.tree):
            if isinstance(node, ast.Call) and isinstance(node.func, ast.Name):
                self.assertNotEqual(
                    node.func.id,
                    "Node",
                    "sentry_bringup must compose, not declare nodes",
                )

    def test_no_dangling_launch_includes(self) -> None:
        referenced = {
            value
            for value in _string_constants(self.tree)
            if value.endswith((".launch.py", "_launch.py"))
        }
        self.assertTrue(referenced)
        for basename in referenced:
            self.assertTrue(
                (LAUNCH.parent / basename).is_file(),
                f"dangling include: {basename}",
            )

    def test_integrated_maps_to_hardware_smoke_or_bench(self) -> None:
        # No device_path -> hardware_smoke (validated profile required);
        # device_path given -> bench_loopback PTY semantics.
        self.assertIn("'bench_loopback' if '", self.source)
        self.assertIn("' else 'hardware_smoke'", self.source)

    def test_integrated_composes_vision_targets_and_decision(self) -> None:
        self.assertIn("'false' if '", self.source)  # vision_targets bench-off
        self.assertIn("'decision': 'true'", self.source)

    def test_vision_standalone_and_vision_source_are_gone(self) -> None:
        # The ROS vision stack was retired: AutoAim talks to hardware_bridge
        # over shm, so the launch has no vision mode / vision_source arg.
        self.assertNotIn("vision_standalone", self.source)
        self.assertNotIn("vision_source", self.source)
        self.assertNotIn("rm_serial_driver", self.source)

    def test_sim_rejects_physical_serial(self) -> None:
        self.assertIn("sim opens no physical serial", self.source)


class SentryBringupContractTests(unittest.TestCase):
    """Spec, YAML, and underlying MODE_SPECS agree on ownership."""

    def setUp(self) -> None:
        self.contract = yaml.safe_load(CONTRACT_YAML.read_text(encoding="utf-8"))

    def test_yaml_allowed_modes_and_safe_default(self) -> None:
        self.assertEqual(
            self.contract["allowed_modes"], list(TOP_LEVEL_MODE_NAMES)
        )
        default = self.contract["default_selection"]
        self.assertEqual(default["mode"], "")
        self.assertFalse(default["launches_nodes"])
        self.assertFalse(default["opens_serial"])

    def test_yaml_matches_spec_per_mode(self) -> None:
        for name, spec in TOP_LEVEL_MODE_SPECS.items():
            with self.subTest(mode=name):
                mode = self.contract["modes"][name]
                self.assertEqual(mode["composes"], spec.composes)
                self.assertEqual(mode["underlying_modes"], list(spec.underlying_modes))
                self.assertEqual(
                    mode["required_owners"], dict(spec.required_owners)
                )
                self.assertEqual(
                    mode["serial"], {"open_policy": spec.serial[0],
                                     "transport": spec.serial[1]}
                )
                self.assertEqual(
                    mode["fail_closed"], dict(spec.fail_closed)
                )

    def test_single_mcu_writer_matches_underlying_modes(self) -> None:
        for name, spec in TOP_LEVEL_MODE_SPECS.items():
            with self.subTest(mode=name):
                writer = dict(spec.required_owners)["mcu_writer"]
                for underlying in spec.underlying_modes:
                    self.assertEqual(
                        MODE_SPECS[underlying].owners[3],
                        writer,
                        f"{name} -> {underlying} disagrees on the MCU writer",
                    )

    def test_integrated_ownership_is_single_publisher_per_topic(self) -> None:
        owners = dict(TOP_LEVEL_MODE_SPECS["integrated"].required_owners)
        self.assertEqual(owners["mcu_writer"], "hardware_bridge")
        self.assertEqual(owners["chassis_command_publisher"], "fake_vel_transform")
        self.assertEqual(owners["referee_publisher"], "hardware_bridge")
        self.assertEqual(owners["carrot_pose_publisher"], "hero_mpc_controller")
        self.assertEqual(owners["rune_carrot_pose_publisher"], "decision_node")

    def test_sim_never_touches_the_bridge_serial(self) -> None:
        self.assertEqual(
            dict(TOP_LEVEL_MODE_SPECS["sim"].required_owners)["mcu_writer"], "none"
        )
        self.assertEqual(TOP_LEVEL_MODE_SPECS["sim"].serial, ("forbidden", "none"))
        self.assertNotIn("vision_standalone", TOP_LEVEL_MODE_SPECS)

    def test_integrated_profile_gate_is_fail_closed(self) -> None:
        fail_closed = dict(TOP_LEVEL_MODE_SPECS["integrated"].fail_closed)
        self.assertEqual(
            fail_closed["no_device_path_profile_gate"],
            "validated_profile_required_before_serial",
        )


class SentryBringupGateRegistrationTests(unittest.TestCase):
    def test_smoke_script_exists_and_resolves_workspace_paths(self) -> None:
        self.assertTrue(SMOKE.is_file())
        smoke_source = SMOKE.read_text(encoding="utf-8")
        self.assertIn("ws_paths", smoke_source)
        self.assertIn("sentry_bringup.launch.py", smoke_source)

    def test_smoke_registered_in_fail_fast_gate(self) -> None:
        gate_source = GATE_TEST.read_text(encoding="utf-8")
        self.assertIn("smoke_sentry_bringup.py", gate_source)

    def test_startup_documents_top_level_entry(self) -> None:
        startup = (REPO / "STARTUP.md").read_text(encoding="utf-8")
        self.assertIn("sentry_bringup.launch.py", startup)
        self.assertIn("integrated", startup)


if __name__ == "__main__":
    unittest.main()
