"""Frame-chain contract tests (integration plan task 6, E1).

Canonical chain: every localization-running mode publishes
``map -> odom -> base_link``. The selected LIO backend ALWAYS owns
``odom -> base_link`` (world_frame=odom), and exactly one node owns
``map -> odom``:
    relocalization:=none       -> bringup identity publisher (map_odom_identity)
    relocalization:=small_gicp -> small_gicp_relocalization
    relocalization:=shinji     -> shinji
    relocalization:=auto       -> small_gicp_relocalization (shinji seeds)

fake_vel_transform keeps its explicit odometry_frame/map_frame split: the
odometry frame is now constant ``odom`` (the backend output frame) and the
plan frame stays ``map``; ``map -> base_link`` remains resolvable through
identity ``map -> odom`` + ``odom -> base_link``.
"""

from __future__ import annotations

import ast
import unittest

import yaml

from scripts.ws_paths import repo_root

REPO = repo_root()
BRINGUP = REPO / "navigation" / "hero2025_nav_bringup"
MODES_LAUNCH = BRINGUP / "launch" / "modes_launch.py"
LIO_LAUNCH = BRINGUP / "launch" / "lio_bringup.launch.py"
VISION_TARGETS_LAUNCH = BRINGUP / "launch" / "vision_targets.launch.py"
LOCALIZATION_YAML = BRINGUP / "config" / "contracts" / "localization.yaml"
LAUNCH_MODES_YAML = BRINGUP / "config" / "contracts" / "launch_modes.yaml"

LIO_MODES = ("super_lio", "small_point_lio", "replay", "hardware_smoke")
BACKEND_NODE = {"super_lio": "super_lio", "small_point_lio": "small_point_lio",
                "replay": "super_lio", "hardware_smoke": "super_lio"}


def _source(path) -> str:
    return path.read_text(encoding="utf-8")


def _node_names(source: str) -> dict[str, dict[str, str | None]]:
    """Return {node_name: {package, executable, condition}} for Node actions."""
    tree = ast.parse(source)
    nodes: dict[str, dict[str, str | None]] = {}
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call) or not isinstance(node.func, ast.Name):
            continue
        if node.func.id != "Node":
            continue
        entry: dict[str, str | None] = {}
        name = None
        for keyword in node.keywords:
            if not isinstance(keyword.arg, str):
                continue
            value = None
            if isinstance(keyword.value, ast.Constant):
                value = keyword.value.value
            if keyword.arg == "name":
                name = value
            elif keyword.arg in ("package", "executable"):
                entry[keyword.arg] = value
        if name:
            nodes[name] = entry
    return nodes


class LocalizationFrameChainTests(unittest.TestCase):
    def setUp(self) -> None:
        self.localization = yaml.safe_load(_source(LOCALIZATION_YAML))
        self.launch_modes = yaml.safe_load(_source(LAUNCH_MODES_YAML))

    def test_backend_outputs_are_in_odom_frame(self) -> None:
        outputs = self.localization["outputs"]
        self.assertEqual(outputs["odometry"]["frame"], "odom")
        self.assertEqual(outputs["odometry"]["child_frame"], "base_link")
        self.assertEqual(outputs["cloud_registered"]["frame"], "odom")

    def test_backend_owns_dynamic_odom_to_base_edge(self) -> None:
        dynamic = self.localization["transforms"]["dynamic"]
        self.assertEqual(dynamic["parent"], "odom")
        self.assertEqual(dynamic["child"], "base_link")
        self.assertEqual(dynamic["owners"], ["selected_backend"])

    def test_map_to_odom_edge_ownership_recorded(self) -> None:
        map_to_odom = self.localization["transforms"]["map_to_odom"]
        self.assertEqual(map_to_odom["parent"], "map")
        self.assertEqual(map_to_odom["child"], "odom")
        self.assertEqual(
            set(map_to_odom["owners"]),
            {"map_odom_identity", "small_gicp_relocalization", "shinji"},
        )

    def test_every_mode_pins_odom_to_base_owner(self) -> None:
        modes = self.launch_modes["modes"]
        for mode in LIO_MODES:
            with self.subTest(mode=mode):
                self.assertEqual(
                    modes[mode]["required_owners"]["odom_to_base"],
                    BACKEND_NODE[mode],
                )
        self.assertEqual(
            modes["bench_loopback"]["required_owners"]["odom_to_base"], "none")
        self.assertEqual(
            modes["disabled"]["required_owners"]["odom_to_base"], "none")

    def test_relocalization_section_covers_none_identity_owner(self) -> None:
        relocalization = self.launch_modes["relocalization"]
        self.assertEqual(relocalization["backend_world_frame"], "odom")
        self.assertEqual(
            relocalization["map_to_odom_owners"]["none"],
            ["map_odom_identity"],
        )
        self.assertEqual(
            relocalization["map_to_odom_owners"]["small_gicp"],
            ["small_gicp_relocalization"],
        )
        self.assertEqual(
            relocalization["map_to_odom_owners"]["shinji"], ["shinji"])


class ModesLaunchFrameChainTests(unittest.TestCase):
    def setUp(self) -> None:
        self.source = _source(MODES_LAUNCH)

    def test_backend_world_frame_is_constant_odom(self) -> None:
        self.assertIn("'world_frame': 'odom'", self.source)
        self.assertNotIn("reloc_world_frame", self.source)

    def test_identity_map_odom_publisher_composed_for_none_relocalization(
            self) -> None:
        nodes = _node_names(self.source)
        self.assertIn("map_odom_identity", nodes)
        identity = nodes["map_odom_identity"]
        self.assertEqual(identity["package"], "tf2_ros")
        self.assertEqual(identity["executable"], "static_transform_publisher")
        # identity_condition is defined at module scope: relocalization 'none'
        # AND a localization-running mode.
        self.assertIn("identity_condition", self.source)
        self.assertIn("== 'none' and", self.source)
        for mode in LIO_MODES:
            self.assertIn(mode, self.source)

    def test_identity_publisher_arguments_are_exact_identity(self) -> None:
        tree = ast.parse(self.source)
        for node in ast.walk(tree):
            if not isinstance(node, ast.Call) or not isinstance(
                    node.func, ast.Name) or node.func.id != "Node":
                continue
            name = None
            arguments = None
            for keyword in node.keywords:
                if keyword.arg == "name" and isinstance(
                        keyword.value, ast.Constant):
                    name = keyword.value.value
                if keyword.arg == "arguments":
                    arguments = keyword.value
            if name == "map_odom_identity":
                rendered = ast.unparse(arguments)
                self.assertIn("'--frame-id', 'map'", rendered)
                self.assertIn("'--child-frame-id', 'odom'", rendered)
                self.assertIn("'--x', '0'", rendered)
                self.assertIn("'--qw', '1'", rendered)
                return
        self.fail("map_odom_identity node not found")

    def test_fake_vel_transform_odometry_frame_constant_odom(self) -> None:
        self.assertIn("'odometry_frame': 'odom'", self.source)
        self.assertIn("'map_frame': 'map'", self.source)

    def test_bench_reference_source_publishes_odom_frame(self) -> None:
        # bench_loopback has no LIO; its synthetic odometry must match the
        # constant odom frame fake_vel_transform validates against.
        self.assertGreaterEqual(
            self.source.count("'odom_frame': 'odom'"), 2,
            "both bench_reference_source instances must pin odom_frame:=odom")


class LioBringupFrameTests(unittest.TestCase):
    def test_world_frame_default_is_odom(self) -> None:
        source = _source(LIO_LAUNCH)
        self.assertIn("default_value='odom'", source)

    def test_backend_docstring_names_odom_to_base_edge(self) -> None:
        source = _source(LIO_LAUNCH)
        self.assertIn("odom->base_link", source)


class VisionTargetsCompositionTests(unittest.TestCase):
    def test_vision_targets_launch_file_exists(self) -> None:
        self.assertTrue(VISION_TARGETS_LAUNCH.is_file())

    def test_modes_launch_gates_vision_targets_off_by_default(self) -> None:
        source = _source(MODES_LAUNCH)
        tree = ast.parse(source)
        defaults: dict[str, str | None] = {}
        for node in ast.walk(tree):
            if (isinstance(node, ast.Call)
                    and isinstance(node.func, ast.Name)
                    and node.func.id == "DeclareLaunchArgument"
                    and node.args
                    and isinstance(node.args[0], ast.Constant)):
                for keyword in node.keywords:
                    if keyword.arg == "default_value" and isinstance(
                            keyword.value, ast.Constant):
                        defaults[node.args[0].value] = keyword.value.value
        self.assertEqual(defaults.get("vision_targets"), "false")

    def test_vision_targets_composes_adapter_and_fusion(self) -> None:
        source = _source(VISION_TARGETS_LAUNCH)
        for needle in (
            "package='target_adapter'",
            "executable='target_adapter_node'",
            "package='nav_cv_bridge'",
            "executable='autoaim_tracker_node'",
            "name='target_adapter'",
            "name='autoaim_tracker'",
        ):
            self.assertIn(needle, source)

    def test_vision_targets_requires_frame_chain_modes(self) -> None:
        source = _source(MODES_LAUNCH)
        self.assertIn("vision_targets", source)
        self.assertIn("requires a localization mode", source)

    def test_contract_allowlists_vision_target_nodes(self) -> None:
        contract = yaml.safe_load(_source(LAUNCH_MODES_YAML))
        for mode in LIO_MODES:
            with self.subTest(mode=mode):
                allowlist = contract["modes"][mode]["nodes"]["allowlist"]
                self.assertIn("target_adapter", allowlist)
                self.assertIn("autoaim_tracker", allowlist)
                permitted = contract["modes"][mode]["publishers"]["permitted"]
                self.assertIn("target_adapter -> /tracker/autoaim", permitted)
                self.assertIn("autoaim_tracker -> /global_targets", permitted)


if __name__ == "__main__":
    unittest.main()
