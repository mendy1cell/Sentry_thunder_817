"""Task 5 contract test: unified command naming and single-track referee data.

Asserts two convergences across the artifacts that must agree:

1. Command naming (plan phase B): the canonical command chain is
   ``/control/nav_cmd_vel -> /control/chassis_cmd_vel`` with ``/control/spin_cmd``
   folded in by fake_vel_transform and ``/robot_control`` carried on its own
   canonical topic. The vision consumer keeps its legacy source topic names
   (``/cmd_vel_chassis``, ``/cmd_spin``) but reaches the canonical topics ONLY
   through launch remaps recorded on the ``rm_serial_driver`` node in
   ``modes_launch.py`` - never through a source-topic rename. No ghost legacy
   command subscriber may remain unaccounted (every alias is declared in the
   ``command_naming`` block of ``control.yaml``).

2. Referee single-track (plan phase C): ``sentry_hardware_bridge`` is the sole
   publisher of the canonical rm_decision_interfaces referee topics
   (``/all_robot_hp``, ``/robot_status``, ``/game_status``) in integrated modes,
   while ``rm_serial_driver`` publishes them only in vision_standalone. A thin
   ``referee_adapter`` node in decision/bt converts those three messages into
   the frozen ``serial_interfaces/msg/Refree`` on ``refree_msg`` so the behavior
   tree's blackboard keys keep working unchanged.

The tests assert the frozen spec (scripts/runtime_contract_spec.py), the
contract YAML files (control.yaml, referee.yaml), the mode launch
(modes_launch.py), and the decision/bt adapter/consumer source all agree, plus
CLI-level rejection of a second referee publisher and a ghost legacy command
alias. Field-level adapter behavior is covered separately by
``test_referee_adapter_contract.py``.
"""

from __future__ import annotations

import ast
import unittest

import yaml

from scripts.runtime_contract_spec import (
    COMMAND_NAMING,
    LEGACY_COMMAND_ALIASES,
    REFEREE_ADAPTER,
    REFEREE_SOURCES,
    REFEREE_TOPICS,
)
from scripts.tests.runtime_contract_test_support import (
    ContractFixture,
    run_contract_cli,
)
from scripts.ws_paths import repo_root

REPO = repo_root()
CONTRACTS = REPO / "navigation" / "hero2025_nav_bringup" / "config" / "contracts"
CONTROL_YAML = CONTRACTS / "control.yaml"
REFEREE_YAML = CONTRACTS / "referee.yaml"
LAUNCH_MODES_YAML = CONTRACTS / "launch_modes.yaml"
MODES_LAUNCH = REPO / "navigation" / "hero2025_nav_bringup" / "launch" / "modes_launch.py"
DRIVER_SOURCE = REPO / "vision" / "rm_serial_driver" / "src" / "rm_serial_driver.cpp"
BT_DIR = REPO / "decision" / "bt"
BT_CMAKELISTS = BT_DIR / "CMakeLists.txt"
BT_PACKAGE_XML = BT_DIR / "package.xml"
ADAPTER_SOURCE = BT_DIR / "src" / "referee_adapter.cpp"
DECISION_LAUNCH = BT_DIR / "launch" / "decision_launch.py"
BRIDGE_NODE = REPO / "common" / "sentry_hardware_bridge" / "src" / "hardware_bridge_node.cpp"

LEGACY_COMMAND_TOPICS = ("/cmd_vel_chassis", "/cmd_spin", "/robot_control")
EXPECTED_ALIASES = [
    {"legacy": legacy, "canonical": canonical, "subscriber": subscriber}
    for legacy, canonical, subscriber in LEGACY_COMMAND_ALIASES
]


def _node_actions(source: str) -> list[dict]:
    tree = ast.parse(source)
    actions: list[dict] = []
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call) or not isinstance(node.func, ast.Name):
            continue
        if node.func.id != "Node":
            continue
        action: dict = {"remappings": []}
        for keyword in node.keywords:
            if keyword.arg == "name":
                action["name"] = keyword.value.value
            elif keyword.arg == "remappings":
                action["remappings"] = ast.literal_eval(keyword.value)
        actions.append(action)
    return actions


class RefereeCommandContractTests(unittest.TestCase):
    def setUp(self) -> None:
        self.control = yaml.safe_load(CONTROL_YAML.read_text(encoding="utf-8"))
        self.referee = yaml.safe_load(REFEREE_YAML.read_text(encoding="utf-8"))
        self.launch_source = MODES_LAUNCH.read_text(encoding="utf-8")
        self.driver_source = DRIVER_SOURCE.read_text(encoding="utf-8")
        self.bridge_source = BRIDGE_NODE.read_text(encoding="utf-8")

    # --- command naming: spec <-> control.yaml ------------------------------

    def test_command_naming_matches_spec(self) -> None:
        self.assertEqual(self.control["command_naming"], {
            **COMMAND_NAMING,
            "legacy_aliases": EXPECTED_ALIASES,
        })

    def test_spin_and_robot_control_topics_match_canonical_names(self) -> None:
        topics = self.control["topics"]
        self.assertEqual(topics["spin_command"]["name"],
                         COMMAND_NAMING["canonical_spin"])
        self.assertEqual(topics["spin_command"]["type"],
                         "example_interfaces/msg/Float32")
        self.assertEqual(topics["robot_control"]["name"],
                         COMMAND_NAMING["canonical_robot_control"])
        self.assertEqual(topics["robot_control"]["type"],
                         "rm_decision_interfaces/msg/RobotControl")

    def test_command_owners_cover_legacy_subscribers(self) -> None:
        owners = self.control["owners"]
        self.assertEqual(owners["spin_command_subscribers"], ["fake_vel_transform"])
        self.assertEqual(
            owners["robot_control_subscribers"], ["hardware_bridge", "rm_serial_driver"]
        )

    # --- command naming: launch remap seam -----------------------------------

    def test_driver_source_keeps_legacy_command_topic_names(self) -> None:
        for topic in LEGACY_COMMAND_TOPICS:
            with self.subTest(topic=topic):
                self.assertIn(topic, self.driver_source)

    def test_driver_node_remaps_legacy_command_topics(self) -> None:
        driver_nodes = [
            action
            for action in _node_actions(self.launch_source)
            if action.get("name") == "rm_serial_driver"
        ]
        self.assertEqual(len(driver_nodes), 1, "exactly one rm_serial_driver node expected")
        self.assertEqual(
            dict(driver_nodes[0]["remappings"]),
            {
                "/cmd_vel_chassis": COMMAND_NAMING["canonical_chassis"],
                "/cmd_spin": COMMAND_NAMING["canonical_spin"],
            },
        )

    def test_bridge_subscribes_canonical_command_topics(self) -> None:
        self.assertIn(COMMAND_NAMING["canonical_chassis"], self.bridge_source)
        self.assertIn(COMMAND_NAMING["canonical_robot_control"], self.bridge_source)

    # --- referee single-track: spec <-> referee.yaml --------------------------

    def test_referee_topics_match_spec(self) -> None:
        for name, (topic, msg_type, qos) in REFEREE_TOPICS.items():
            with self.subTest(topic=name):
                entry = self.referee["topics"][name]
                self.assertEqual(entry["name"], topic)
                self.assertEqual(entry["type"], msg_type)
                self.assertEqual(entry["qos"]["reliability"], qos[0])
                self.assertEqual(entry["qos"]["durability"], qos[1])
                self.assertEqual(entry["qos"]["history"], qos[2])
                self.assertEqual(entry["qos"]["depth"], qos[3])

    def test_referee_sources_match_spec(self) -> None:
        for mode, owners in REFEREE_SOURCES.items():
            with self.subTest(mode=mode):
                self.assertEqual(self.referee["sources"][mode], list(owners))

    def test_referee_adapter_contract_matches_spec(self) -> None:
        self.assertEqual(self.referee["adapter"], {
            "node": REFEREE_ADAPTER["node"],
            "inputs": list(REFEREE_ADAPTER["inputs"]),
            "output_topic": REFEREE_ADAPTER["output_topic"],
            "output_type": REFEREE_ADAPTER["output_type"],
            "consumer": REFEREE_ADAPTER["consumer"],
        })

    # --- referee adapter wiring in decision/bt --------------------------------

    def test_referee_adapter_source_exists_and_maps_topics(self) -> None:
        self.assertTrue(ADAPTER_SOURCE.is_file(), "referee_adapter.cpp must exist")
        source = ADAPTER_SOURCE.read_text(encoding="utf-8")
        for topic in REFEREE_ADAPTER["inputs"]:
            self.assertIn(topic, source)
        self.assertIn(REFEREE_ADAPTER["output_topic"], source)
        self.assertIn("serial_interfaces::msg::Refree", source)

    def test_referee_adapter_registered_in_cmake(self) -> None:
        cmake = BT_CMAKELISTS.read_text(encoding="utf-8")
        self.assertIn("referee_adapter", cmake)
        self.assertIn("rm_decision_interfaces", cmake)

    def test_bt_package_declares_rm_decision_dependency(self) -> None:
        self.assertIn("rm_decision_interfaces", BT_PACKAGE_XML.read_text(encoding="utf-8"))

    def test_decision_launch_composes_referee_adapter(self) -> None:
        self.assertIn("referee_adapter", DECISION_LAUNCH.read_text(encoding="utf-8"))

    def test_decision_node_consumes_refree_msg(self) -> None:
        updater = (BT_DIR / "include" / "thread_node.hpp").read_text(encoding="utf-8")
        self.assertIn("refree_msg", updater)

    def test_integrated_modes_exclude_second_referee_publisher(self) -> None:
        modes = yaml.safe_load(LAUNCH_MODES_YAML.read_text(encoding="utf-8"))["modes"]
        for mode in ("bench_loopback", "hardware_smoke"):
            with self.subTest(mode=mode):
                allowlist = modes[mode]["nodes"]["allowlist"]
                self.assertIn("hardware_bridge", allowlist)
                self.assertNotIn("rm_serial_driver", allowlist)
        self.assertIn(
            "rm_serial_driver", modes["vision_standalone"]["nodes"]["allowlist"]
        )

    # --- CLI failing-first rejections -----------------------------------------

    def test_rejects_second_referee_publisher_in_integrated(self) -> None:
        result = run_contract_cli(
            ContractFixture(
                mutation=(
                    "referee.yaml",
                    "sources.integrated",
                    ["hardware_bridge", "rm_serial_driver"],
                )
            )
        )
        self.assertNotEqual(result.returncode, 0, result.stdout)
        self.assertIn("referee.sources.integrated", result.stderr)

    def test_rejects_dropped_legacy_command_alias(self) -> None:
        result = run_contract_cli(
            ContractFixture(
                mutation=(
                    "control.yaml",
                    "command_naming.legacy_aliases",
                    [EXPECTED_ALIASES[-1]],
                )
            )
        )
        self.assertNotEqual(result.returncode, 0, result.stdout)
        self.assertIn("control.command_naming.legacy_aliases", result.stderr)

    def test_rejects_legacy_name_as_canonical_command_topic(self) -> None:
        result = run_contract_cli(
            ContractFixture(
                mutation=(
                    "control.yaml",
                    "command_naming.canonical_spin",
                    "/cmd_spin",
                )
            )
        )
        self.assertNotEqual(result.returncode, 0, result.stdout)
        self.assertIn("control.command_naming.canonical_spin", result.stderr)

    def test_rejects_missing_referee_contract(self) -> None:
        result = run_contract_cli(ContractFixture(missing="referee.yaml"))
        self.assertEqual(result.returncode, 2)
        self.assertIn("referee", result.stderr)

    def test_rejects_stale_referee_version_and_digest(self) -> None:
        result = run_contract_cli(
            ContractFixture(mutation=("referee.yaml", "contract_version", "0.9.0"))
        )
        self.assertNotEqual(result.returncode, 0, result.stdout)
        self.assertIn("referee.contract_version", result.stderr)
        self.assertIn(
            "launch_modes.contract_digests.referee.version", result.stderr
        )


if __name__ == "__main__":
    unittest.main()
