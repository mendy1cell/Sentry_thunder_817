"""Task 4 contract test: mode-scoped single MCU ownership.

Asserts the per-mode MCU writer table across the artifacts that must agree:
the frozen spec (scripts/runtime_contract_spec.py), the runtime contract YAML
(hero2025_nav_bringup/config/contracts/launch_modes.yaml), the mode
composition launch (modes_launch.py) and the AutoAim shared-memory link.
hardware_bridge is the sole MCU serial owner; the ROS vision stack
(rm_serial_driver) is retired and AutoAim (vision/autoaim) reaches the MCU
only through the hardware_bridge shared-memory protocol.
"""

from __future__ import annotations

import ast
import json
import unittest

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
BRIDGE_NODE = (
    REPO / "common" / "sentry_hardware_bridge" / "src" / "hardware_bridge_node.cpp"
)
AUTOAIM = REPO / "vision" / "autoaim"
AUTOAIM_RUNTIME_CONFIG = AUTOAIM / "config" / "runtime_config.json"

EXPECTED_MCU_WRITER = {
    "super_lio": "none",
    "small_point_lio": "none",
    "replay": "none",
    "bench_loopback": "hardware_bridge",
    "hardware_smoke": "hardware_bridge",
    "disabled": "none",
}

# Serial-owning AutoAim plugins/sources: none may be in the shm_sentry list.
AUTOAIM_SERIAL_PLUGINS = ("ReceiveDecoder", "SendEncoder", "DecisionBridge")
# Files of the AutoAim shm send path that must never touch the chassis/serial.
AUTOAIM_SHM_SEND_FILES = (
    "src/app_plugin/send_encoder/src/ShmSendEncoder.cpp",
    "src/app_plugin/shm_link/src/send_core.cpp",
)


class McuOwnershipContractTests(unittest.TestCase):
    def setUp(self) -> None:
        self.contract = yaml.safe_load(CONTRACT_YAML.read_text(encoding="utf-8"))
        self.launch_source = MODES_LAUNCH.read_text(encoding="utf-8")
        self.bridge_source = BRIDGE_NODE.read_text(encoding="utf-8")

    # --- spec <-> yaml agreement -------------------------------------------

    def test_retired_vision_modes_are_gone(self) -> None:
        self.assertNotIn("vision_standalone", MODE_NAMES)
        self.assertNotIn("vision_standalone", self.contract["allowed_modes"])
        self.assertNotIn("vision_standalone", self.contract["modes"])
        self.assertNotIn("vision_standalone", self.launch_source)
        self.assertNotIn("rm_serial_driver", self.launch_source)
        self.assertNotIn("vision_source", self.launch_source)

    def test_exactly_one_mcu_writer_per_mode(self) -> None:
        self.assertEqual(set(EXPECTED_MCU_WRITER), set(MODE_NAMES))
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
        # AutoAim is never an MCU writer; it only talks to hardware_bridge over
        # shared memory, so "autoaim -> mcu" is forbidden everywhere there is
        # a graph, and hardware_bridge is forbidden where no serial opens.
        cases = {
            "super_lio": {"autoaim -> mcu", "hardware_bridge -> mcu"},
            "small_point_lio": {"autoaim -> mcu", "hardware_bridge -> mcu"},
            "replay": {"autoaim -> mcu", "hardware_bridge -> mcu"},
            "bench_loopback": {"autoaim -> mcu"},
            "hardware_smoke": {"autoaim -> mcu"},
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

    def test_bridge_owns_uplink_topics_in_integrated_modes(self) -> None:
        expected = [
            "hardware_bridge -> /vision_state",
            "hardware_bridge -> /gimbal_state",
            "hardware_bridge -> /tracker/target",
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

    def test_hardware_bridge_still_only_in_bench_and_smoke(self) -> None:
        self.assertIn("['bench_loopback', 'hardware_smoke']", self.launch_source)

    def _hardware_bridge_params(self) -> dict[str, ast.expr]:
        tree = ast.parse(self.launch_source)
        for node in ast.walk(tree):
            if not isinstance(node, ast.Call) or not isinstance(node.func, ast.Name):
                continue
            if node.func.id != "Node":
                continue
            kwargs = {kw.arg: kw.value for kw in node.keywords}
            name = kwargs.get("name")
            if isinstance(name, ast.Constant) and name.value == "hardware_bridge":
                params = kwargs["parameters"]
                self.assertIsInstance(params, ast.List)
                self.assertIsInstance(params.elts[0], ast.Dict)
                return {
                    k.value: v
                    for k, v in zip(params.elts[0].keys, params.elts[0].values)
                    if isinstance(k, ast.Constant)
                }
        self.fail("hardware_bridge node not found in modes_launch.py")

    def test_bridge_republishes_autoaim_target_unconditionally(self) -> None:
        params = self._hardware_bridge_params()
        value = params["shm_publish_selected_target_topic"]
        self.assertIsInstance(value, ast.Constant)
        self.assertEqual(value.value, "/tracker/target")

    # --- AutoAim reaches the MCU only through shared memory --------------------

    def test_autoaim_shm_profile_has_no_serial_plugin(self) -> None:
        config = json.loads(AUTOAIM_RUNTIME_CONFIG.read_text(encoding="utf-8"))
        self.assertEqual(config["loading_plugin_list"], "shm_sentry")
        names = {entry["name"] for entry in config["shm_sentry"]}
        self.assertIn("ShmReceiveDecoder", names)
        self.assertIn("ShmSendEncoder", names)
        for plugin in AUTOAIM_SERIAL_PLUGINS:
            self.assertNotIn(plugin, names)

    def test_autoaim_shm_send_path_never_touches_chassis_or_serial(self) -> None:
        forbidden = ("SerialPort", "encode_chassis", "encode_robot_control", "kChassisCmd")
        for rel in AUTOAIM_SHM_SEND_FILES:
            text = (AUTOAIM / rel).read_text(encoding="utf-8")
            for word in forbidden:
                with self.subTest(file=rel, word=word):
                    self.assertNotIn(word, text)

    def test_autoaim_uses_the_bridge_shm_header_as_single_source(self) -> None:
        header = (
            REPO / "common" / "sentry_hardware_bridge" / "include"
            / "sentry_hardware_bridge" / "shm_protocol.hpp"
        )
        self.assertTrue(header.is_file())
        self.assertFalse(
            list(AUTOAIM.rglob("shm_protocol.hpp")),
            "vision/autoaim must not keep its own copy of shm_protocol.hpp",
        )
        for rel in ("src/app_plugin/shm_link/include/shm_link/shm_map.hpp",):
            text = (AUTOAIM / rel).read_text(encoding="utf-8")
            self.assertIn("<sentry_hardware_bridge/shm_protocol.hpp>", text)

    def test_bridge_keeps_ros_vision_inputs(self) -> None:
        # The ROS-side /tracker/target and rune command inputs stay supported
        # by the bridge (used by tests and non-shm vision sources).
        for topic in ("/tracker/target", "/rune_solver/cmd_gimbal", "/robot_control"):
            with self.subTest(topic=topic):
                self.assertIn(topic, self.bridge_source)


if __name__ == "__main__":
    unittest.main()
