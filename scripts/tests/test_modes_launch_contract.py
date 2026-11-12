"""Contract tests for the HERO bringup mode composition launch."""

from __future__ import annotations

import ast
import unittest

import yaml

from scripts.ws_paths import repo_root

REPO = repo_root()
LAUNCH = REPO / "navigation" / "hero2025_nav_bringup" / "launch" / "modes_launch.py"
CONTRACT_YAML = (
    REPO / "navigation" / "hero2025_nav_bringup" / "config" / "contracts"
    / "launch_modes.yaml"
)


def _constant(node: ast.AST) -> str | None:
    if isinstance(node, ast.Constant) and isinstance(node.value, str):
        return node.value
    return None


def _expression_assignments(source: str) -> dict[str, ast.expr]:
    """Map module-level `name = <expr>` assignments (e.g. hardware_smoke_fixture)."""
    tree = ast.parse(source)
    assignments: dict[str, ast.expr] = {}
    for node in ast.walk(tree):
        if isinstance(node, ast.Assign) and len(node.targets) == 1:
            target = node.targets[0]
            if isinstance(target, ast.Name):
                assignments[target.id] = node.value
    return assignments


def _condition_text(node: ast.AST, assignments: dict[str, ast.expr]) -> str:
    """Reconstruct the PythonExpression string for an IfCondition condition.

    String literals are emitted verbatim and LaunchConfiguration('x') is
    rendered as the bare name 'x', so the result reads like the expression ROS
    evaluates at launch time (e.g. "'mode' == 'bench_loopback'").
    """
    if not isinstance(node, ast.Call) or not node.args:
        return ""
    inner = node.args[0]
    if isinstance(inner, ast.Name) and inner.id in assignments:
        inner = assignments[inner.id]
    if isinstance(inner, ast.Call) and inner.args:
        inner = inner.args[0]
    if not isinstance(inner, (ast.List, ast.Tuple)):
        return ""
    fragments: list[str] = []
    for element in inner.elts:
        value = _constant(element)
        if value is not None:
            fragments.append(value)
            continue
        if isinstance(element, ast.Name):
            fragments.append(element.id)
            continue
        if (
            isinstance(element, ast.Call)
            and isinstance(element.func, ast.Name)
            and element.func.id == "LaunchConfiguration"
            and element.args
        ):
            name = _constant(element.args[0])
            if name:
                fragments.append(name)
    return "".join(fragments)


def _node_actions(source: str) -> list[tuple[str, str | None, str | None, str]]:
    """Return (name, package, executable, condition_text) for every Node."""
    tree = ast.parse(source)
    assignments = _expression_assignments(source)
    actions: list[tuple[str, str | None, str | None, str]] = []
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call) or not isinstance(node.func, ast.Name):
            continue
        if node.func.id != "Node":
            continue
        name = package = executable = None
        condition = None
        for keyword in node.keywords:
            if keyword.arg == "name":
                name = _constant(keyword.value)
            elif keyword.arg == "package":
                package = _constant(keyword.value)
            elif keyword.arg == "executable":
                executable = _constant(keyword.value)
            elif keyword.arg == "condition":
                condition = keyword.value
        if name:
            actions.append((
                name, package, executable,
                _condition_text(condition, assignments) if condition is not None
                else "",
            ))
    return actions


def _launch_arguments(source: str) -> dict[str, str | None]:
    """Return {argument_name: default_value} for every DeclareLaunchArgument."""
    tree = ast.parse(source)
    arguments: dict[str, str | None] = {}
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call) or not isinstance(node.func, ast.Name):
            continue
        if node.func.id != "DeclareLaunchArgument":
            continue
        if not node.args:
            continue
        name = _constant(node.args[0])
        if not name:
            continue
        default = None
        for keyword in node.keywords:
            if keyword.arg == "default_value":
                default = _constant(keyword.value)
        arguments[name] = default
    return arguments


class ModesLaunchContractTests(unittest.TestCase):
    def setUp(self) -> None:
        self.source = LAUNCH.read_text()
        self.tree = ast.parse(self.source)

    def test_all_contract_modes_accepted(self) -> None:
        for mode in ("super_lio", "small_point_lio", "replay",
                     "bench_loopback", "hardware_smoke", "disabled"):
            self.assertIn(mode, self.source)

    def test_unknown_mode_rejected_before_activation(self) -> None:
        self.assertIn("unsupported mode", self.source)
        self.assertIn("OpaqueFunction", self.source)
        self.assertIn("RuntimeError", self.source)

    def test_default_mode_is_disabled(self) -> None:
        self.assertIn("default_value='disabled'", self.source)

    def test_serial_policy_per_mode(self) -> None:
        # hardware_bridge only in bench_loopback/hardware_smoke
        self.assertIn("['bench_loopback', 'hardware_smoke']", self.source)
        # bench requires an explicit PTY device_path; the retired ROS vision
        # stack (rm_serial_driver) must not come back as a second serial owner
        self.assertIn("explicit PTY slave device_path", self.source)
        self.assertNotIn("rm_serial_driver", self.source)

    def test_profile_driven_nodes(self) -> None:
        self.assertIn("profile_path", self.source)
        self.assertIn("robot_profiles", self.source)
        self.assertIn("sentry27.urdf", self.source)

    def test_standalone_lio_modes_publish_urdf_static_tf(self) -> None:
        actions = _node_actions(self.source)
        robot_state_publishers = [
            action for action in actions if action[0] == "robot_state_publisher"
        ]
        self.assertTrue(robot_state_publishers)
        condition = robot_state_publishers[0][3]
        self.assertIn("super_lio", condition)
        self.assertIn("small_point_lio", condition)

    def test_no_dangling_includes(self) -> None:
        self.assertNotIn("slam_launch.py", self.source)
        self.assertNotIn("localization_launch.py", self.source)

    def test_bench_nodes_packages_referenced(self) -> None:
        self.assertIn("sentry_bench_nodes", self.source)
        self.assertIn("test_command_source", self.source)
        self.assertIn("replay_source", self.source)

    def test_relocalization_values_and_default(self) -> None:
        self.assertIn("ALLOWED_RELOCALIZATION", self.source)
        self.assertIn("ALLOWED_RELOCALIZATION = ('none', 'small_gicp')", self.source)
        for value in ("shinji", "'auto'", "relocalization_supervisor"):
            self.assertNotIn(value, self.source)
        self.assertIn("default_value='none'", self.source)

    def test_relocalization_requires_prior_map(self) -> None:
        self.assertIn("prior_map is required", self.source)
        # ... except relocalization:=small_gicp self_map:=true (default false),
        # which runs without any prior map and excludes prior_map / map_bundle.
        self.assertIn("'self_map', default_value='false'", self.source)
        self.assertIn("self_map:=true requires relocalization:=small_gicp", self.source)
        self.assertIn("self_map:=true excludes a prior map", self.source)
        self.assertIn("'self_map': self_map", self.source)
        contract = yaml.safe_load(CONTRACT_YAML.read_text())
        self.assertIs(contract["relocalization"]["self_map_replaces_prior_map"], True)
        self.assertIs(contract["relocalization"]["prior_map_required"], True)

    def test_backend_world_frame_is_canonical_odom(self) -> None:
        # Task 6: backend world_frame is constant odom (owns odom->base_link)
        # in every mode; map->odom comes from the relocalization node or the
        # identity publisher under relocalization:=none.
        self.assertIn("'world_frame': 'odom'", self.source)
        self.assertNotIn("reloc_world_frame", self.source)
        self.assertIn("'odometry_frame': 'odom'", self.source)
        self.assertIn("map_odom_identity", self.source)

    def test_relocalization_nodes_composed(self) -> None:
        self.assertIn("small_gicp_relocalization", self.source)
        self.assertNotIn("shinji", self.source)
        self.assertNotIn("relocalization_supervisor", self.source)

    # --- bench fixture topology (task 4) ------------------------------------

    def test_bench_reference_source_node_in_graph(self) -> None:
        actions = _node_actions(self.source)
        bench_refs = [
            action for action in actions if action[0] == "bench_reference_source"
        ]
        self.assertTrue(
            bench_refs,
            "bench_reference_source node missing from the launch graph",
        )
        for _, package, executable, _ in bench_refs:
            self.assertEqual(package, "sentry_bench_nodes")
            self.assertEqual(executable, "bench_reference_source")
        # A bench_loopback-gated instance must exist (fixture always on there).
        self.assertTrue(
            any("bench_loopback" in condition for *_, condition in bench_refs),
            "bench_reference_source must be wired for bench_loopback",
        )

    def test_hardware_smoke_bench_fixture_gated(self) -> None:
        actions = _node_actions(self.source)
        smoke_fixture = [
            action
            for action in actions
            if action[0] in ("bench_reference_source", "test_command_source")
            and "hardware_smoke" in action[3]
            and "bench_fixture" in action[3]
        ]
        self.assertEqual(
            {action[0] for action in smoke_fixture},
            {"bench_reference_source", "test_command_source"},
            "hardware_smoke fixture must gate both test_command_source and bench_reference_source on bench_fixture",
        )
        # bench_loopback command source must stay fixture-flag-free.
        bench_cmd = [
            action
            for action in actions
            if action[0] == "test_command_source" and "bench_loopback" in action[3]
        ]
        self.assertTrue(
            bench_cmd,
            "test_command_source must remain wired for bench_loopback",
        )
        self.assertTrue(
            all("bench_fixture" not in action[3] for action in bench_cmd),
            "bench_loopback test_command_source must not depend on bench_fixture",
        )

    def test_bench_fixture_argument_defaults_off(self) -> None:
        arguments = _launch_arguments(self.source)
        self.assertEqual(
            arguments.get("bench_fixture"),
            "false",
            "bench_fixture launch argument must default to 'false' (hardware_smoke zeros-only default)",
        )

    def test_contract_yaml_lists_bench_fixture(self) -> None:
        contract = yaml.safe_load(CONTRACT_YAML.read_text(encoding="utf-8"))
        bench = contract["modes"]["bench_loopback"]
        self.assertIn("bench_reference_source", bench["nodes"]["allowlist"])
        self.assertIn("bench_reference_source", bench["nodes"]["required"])
        self.assertIn(
            "bench_reference_source -> /localization/odometry",
            bench["publishers"]["permitted"],
        )
        self.assertIn(
            "bench_reference_source -> /local_plan",
            bench["publishers"]["permitted"],
        )
        smoke = contract["modes"]["hardware_smoke"]
        self.assertIn("bench_reference_source", smoke["nodes"]["allowlist"])
        self.assertIn("test_command_source", smoke["nodes"]["allowlist"])
        self.assertIn(
            "bench_reference_source -> /localization/odometry",
            smoke["publishers"]["permitted"],
        )
        self.assertIn(
            "bench_reference_source -> /local_plan",
            smoke["publishers"]["permitted"],
        )
        self.assertIn(
            "test_command_source -> /control/nav_cmd_vel",
            smoke["publishers"]["permitted"],
        )

    def test_hardware_smoke_allowlists_nav2_nodes(self) -> None:
        contract = yaml.safe_load(CONTRACT_YAML.read_text(encoding="utf-8"))
        smoke = contract["modes"]["hardware_smoke"]
        allowlist = smoke["nodes"]["allowlist"]
        for node in (
            "controller_server", "smoother_server", "planner_server",
            "behavior_server", "bt_navigator", "waypoint_follower",
            "velocity_smoother", "lifecycle_manager_navigation",
            "map_server", "dog_map_node",
        ):
            self.assertIn(node, allowlist, f"hardware_smoke allowlist missing {node}")
        permitted = smoke["publishers"]["permitted"]
        for entry in (
            "dog_map_node -> /rog_map/inf_occ",
            "map_server -> /map",
            "velocity_smoother -> /control/nav_cmd_vel",
            "controller_server -> /cmd_vel_controller",
            "planner_server -> /plan",
            "smoother_server -> /smoother_server/minco_polynomial_trajectory",
        ):
            self.assertIn(entry, permitted, f"hardware_smoke permitted missing {entry}")


if __name__ == "__main__":
    unittest.main()
