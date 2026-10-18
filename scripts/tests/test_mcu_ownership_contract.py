"""Task 4 contract test: mode-scoped single MCU ownership.

Asserts the per-mode MCU writer table across the three artifacts that must
agree: the frozen spec (scripts/runtime_contract_spec.py), the runtime
contract YAML (hero2025_nav_bringup/config/contracts/launch_modes.yaml), the
mode composition launch (modes_launch.py), and the rm_serial_driver source
gate. Exactly one MCU writer per serial mode, none otherwise; the standalone
driver path is opt-in only.
"""

from __future__ import annotations

import ast
import unittest
from pathlib import Path

import yaml

from scripts.runtime_contract_spec import MODE_NAMES, MODE_SPECS
from scripts.ws_paths import repo_root

REPO = repo_root()
CONTRACT_YAML = (
    REPO / "navigation" / "hero2025_nav_bringup" / "config" / "contracts"
    / "launch_modes.yaml"
)
MODES_LAUNCH = (
    REPO / "navigation" / "hero2025_nav_bringup" / "launch" / "modes_launch.py"
)
DRIVER_SOURCE = REPO / "vision" / "rm_serial_driver" / "src" / "rm_serial_driver.cpp"
BRIDGE_NODE = (
    REPO / "common" / "sentry_hardware_bridge" / "src" / "hardware_bridge_node.cpp"
)
BRIDGE_PARAMS = REPO / "vision" / "rm_vision_bringup" / "config" / "node_params.yaml"

EXPECTED_MCU_WRITER = {
    "super_lio": "none",
    "small_point_lio": "none",
    "replay": "none",
    "bench_loopback": "hardware_bridge",
    "hardware_smoke": "hardware_bridge",
    "vision_standalone": "rm_serial_driver",
    "disabled": "none",
}


class McuOwnershipContractTests(unittest.TestCase):
    def setUp(self) -> None:
        self.contract = yaml.safe_load(CONTRACT_YAML.read_text(encoding="utf-8"))
        self.launch_source = MODES_LAUNCH.read_text(encoding="utf-8")
        self.driver_source = DRIVER_SOURCE.read_text(encoding="utf-8")
        self.bridge_source = BRIDGE_NODE.read_text(encoding="utf-8")

    # --- spec <-> yaml agreement -------------------------------------------

    def test_vision_standalone_is_a_contract_mode(self) -> None:
        self.assertIn("vision_standalone", MODE_NAMES)
        self.assertIn("vision_standalone", self.contract["allowed_modes"])
        self.assertIn("vision_standalone", self.contract["modes"])

    def test_exactly_one_mcu_writer_per_mode(self) -> None:
        for mode, writer in EXPECTED_MCU_WRITER.items():
            with self.subTest(mode=mode):
                self.assertIn(mode, MODE_SPECS)
                spec = MODE_SPECS[mode]
                self.assertEqual(spec.owners[3], writer)
                self.assertEqual(
                    self.contract["modes"][mode]["required_owners"]["mcu_writer"],
                    writer,
                )

    def test_excluded_writers_are_forbidden_per_mode(self) -> None:
        cases = {
            "super_lio": {"rm_serial_driver -> mcu", "hardware_bridge -> mcu"},
            "small_point_lio": {"rm_serial_driver -> mcu", "hardware_bridge -> mcu"},
            "replay": {"rm_serial_driver -> mcu", "hardware_bridge -> mcu"},
            "bench_loopback": {"rm_serial_driver -> mcu"},
            "hardware_smoke": {"rm_serial_driver -> mcu"},
            "vision_standalone": {"hardware_bridge -> mcu"},
            "disabled": {"any -> mcu"},
        }
        for mode, forbidden in cases.items():
            with self.subTest(mode=mode):
                listed = set(self.contract["modes"][mode]["publishers"]["forbidden"])
                for entry in forbidden:
                    self.assertIn(entry, listed)

    def test_nav2_velocity_publisher_forbidden_from_chassis_and_mcu(self) -> None:
        forbidden = set(self.contract["modes"]["hardware_smoke"]["publishers"]["forbidden"])
        self.assertIn("velocity_smoother -> /control/chassis_cmd_vel", forbidden)
        self.assertIn("velocity_smoother -> mcu", forbidden)

    def test_standalone_mode_launches_only_the_driver(self) -> None:
        standalone = self.contract["modes"]["vision_standalone"]
        self.assertEqual(
            standalone["nodes"]["allowlist"], ["rm_serial_driver"]
        )
        self.assertEqual(standalone["nodes"]["required"], ["rm_serial_driver"])
        self.assertEqual(
            standalone["publishers"]["permitted"],
            [
                "rm_serial_driver -> /tracker/target",
                "rm_serial_driver -> /all_robot_hp",
                "rm_serial_driver -> /robot_status",
                "rm_serial_driver -> /game_status",
                "rm_serial_driver -> /tf",
                "rm_serial_driver -> /aiming_point",
                "rm_serial_driver -> /latency",
                "rm_serial_driver -> /tracker/rear_debug",
            ],
        )

    def test_bridge_owns_uplink_topics_in_integrated_modes(self) -> None:
        expected = [
            "hardware_bridge -> /vision_state",
            "hardware_bridge -> /gimbal_state",
            "hardware_bridge -> /tf",
            "hardware_bridge -> /aiming_point",
            "hardware_bridge -> /all_robot_hp",
            "hardware_bridge -> /robot_status",
            "hardware_bridge -> /game_status",
        ]
        for mode in ("bench_loopback", "hardware_smoke"):
            with self.subTest(mode=mode):
                permitted = set(
                    self.contract["modes"][mode]["publishers"]["permitted"]
                )
                for entry in expected:
                    self.assertIn(entry, permitted)

    # --- launch composition -------------------------------------------------

    def test_modes_launch_composes_vision_standalone(self) -> None:
        self.assertIn("'vision_standalone'", self.launch_source)
        self.assertNotIn(
            "'vision_standalone', 'super_lio'",
            self.launch_source.replace("]", ", 'super_lio'"),
        )

    def test_rm_serial_driver_node_gated_to_vision_standalone(self) -> None:
        tree = ast.parse(self.launch_source)
        driver_nodes = []
        for node in ast.walk(tree):
            if not isinstance(node, ast.Call) or not isinstance(node.func, ast.Name):
                continue
            if node.func.id != "Node":
                continue
            for keyword in node.keywords:
                if (
                    keyword.arg == "name"
                    and isinstance(keyword.value, ast.Constant)
                    and keyword.value.value == "rm_serial_driver"
                ):
                    driver_nodes.append(node)
        self.assertEqual(len(driver_nodes), 1, "one rm_serial_driver node expected")
        condition = driver_nodes[0]
        texts = []
        for keyword in condition.keywords:
            if keyword.arg == "condition":
                texts.append(ast.dump(keyword.value))
        self.assertTrue(texts, "rm_serial_driver node must be condition-gated")
        self.assertTrue(
            any("vision_standalone" in text for text in texts),
            "rm_serial_driver must be gated on mode == vision_standalone",
        )
        for keyword in condition.keywords:
            if keyword.arg == "parameters":
                self.assertIn(
                    "'use_physical_serial': True",
                    ast.unparse(keyword.value),
                )

    def test_hardware_bridge_still_only_in_bench_and_smoke(self) -> None:
        self.assertIn("['bench_loopback', 'hardware_smoke']", self.launch_source)

    def test_vision_standalone_requires_explicit_device(self) -> None:
        self.assertIn("vision_standalone requires an explicit device_path",
                      self.launch_source)

    # --- driver source gate --------------------------------------------------

    def test_driver_physical_serial_defaults_off(self) -> None:
        self.assertIn(
            'declare_parameter("use_physical_serial", false)',
            self.driver_source,
        )

    def test_driver_port_open_only_behind_gate(self) -> None:
        gate_index = self.driver_source.index("use_physical_serial")
        open_index = self.driver_source.index("port()->open()")
        init_index = self.driver_source.index("init_port(")
        self.assertLess(gate_index, init_index)
        self.assertLess(gate_index, open_index)

    def test_standalone_bringup_enables_physical_serial(self) -> None:
        params = yaml.safe_load(BRIDGE_PARAMS.read_text(encoding="utf-8"))
        serial = params["/serial_driver"]["ros__parameters"]
        self.assertIs(serial.get("use_physical_serial"), True)

    # --- topic parity between bridge and driver ------------------------------

    def test_bridge_republishes_driver_topic_names(self) -> None:
        for topic in (
            "/all_robot_hp",
            "/robot_status",
            "/game_status",
            "/aiming_point",
            "/tracker/target",
            "/rune_solver/cmd_gimbal",
            "/robot_control",
        ):
            with self.subTest(topic=topic):
                self.assertIn(topic, self.driver_source)
                self.assertIn(topic, self.bridge_source)


if __name__ == "__main__":
    unittest.main()
