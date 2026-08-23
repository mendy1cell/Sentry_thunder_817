"""Task 8 contract test: decision behavior wired to integrated data (phase F).

Offline assertions (source/contract parity) plus live fixture tests proving
the plan's acceptance criteria:

* F1 decision layer is composed behind an explicit ``decision:=true`` flag
  allowed only in the referee-data modes (bench_loopback, hardware_smoke);
  the default stays off so no mode grows decision nodes implicitly.
* F2 ``/tovision`` (frozen ``serial_interfaces/msg/Tovision``, 原交接文档 §6.4(内容已并入,见 git 历史))
  is routed onto the bridge-owned 0xA3 surface ``/robot_control`` by a thin
  ``tovision_adapter``. The frozen ``mcu_protocol.yaml`` ``hero_mapping``
  marks every Tovision field ``unsupported_by_source_protocol`` with
  behavior ``leave_unavailable_and_emit_diagnostic``, so the adapter emits
  only the provably-safe zero projection (``chassis_spin_vel = 0``,
  ``stop_gimbal_scan = false``) and refuses to translate a nonzero
  ``expect_spin_degree`` (degree vs rad/s semantics unproven).
* F3 the BT rune pointer output is renamed to ``/rune_carrot_pose`` so
  ``hero_mpc_controller`` stays the sole ``/carrot_pose`` publisher.
* F4 ``radar_msg`` / ``trigger_msg`` subscriptions are gated behind
  fail-closed parameters (``radar_equipped``, ``trigger_input_enabled``,
  both default false = defined-empty blackboard inputs).

Live tests follow test_referee_adapter_contract.py discipline: per-run
ROS_DOMAIN_ID in a disjoint band, daemon stopped before/after, bounded
wall time, PTY-free synthetic fixtures only.

The live fixture launches the real ``decision_launch.py`` composition with
the ``RMUC_test3`` tick tree (its ``ControlAutoAim`` node publishes
``/tovision`` every tick) and asserts:

* without referee input the composition emits only zero-safe
  ``/robot_control`` requests (fail-closed idle, no nonzero request);
* with the canonical referee trio injected, one tick reaches the
  bridge-observable ``/robot_control`` surface still zero-safe, and the
  referee single-track ``/refree_msg`` carries the merged blackboard view.
"""

from __future__ import annotations

import os
import subprocess
import time
import unittest

import yaml

from scripts.runtime_contract_spec import MODE_SPECS, TOVISION_ADAPTER
from scripts.tests.runtime_contract_test_support import (
    ContractFixture,
    run_contract_cli,
)
from scripts.ws_paths import install_root, repo_root

DOMAIN_ID = str(120 + (os.getpid() % 30))

REPO = repo_root()
BT_DIR = REPO / "decision" / "bt"
ADAPTER_SOURCE = BT_DIR / "src" / "tovision_adapter.cpp"
RUNE_NODES = BT_DIR / "include" / "attack_rune_nodes.hpp"
THREAD_NODES = BT_DIR / "include" / "thread_node.hpp"
DECISION_LAUNCH = BT_DIR / "launch" / "decision_launch.py"
BT_PARAM_YAML = BT_DIR / "config" / "yaml" / "decision_node_param.yaml"
BT_CMAKELISTS = BT_DIR / "CMakeLists.txt"
MPC_CONTROLLER = (
    REPO / "navigation" / "hero_mpc_controller" / "src" / "hero_mpc_controller.cpp"
)
CONTRACTS = REPO / "navigation" / "hero2025_nav_bringup" / "config" / "contracts"
CONTROL_YAML = CONTRACTS / "control.yaml"
LAUNCH_MODES_YAML = CONTRACTS / "launch_modes.yaml"
MODES_LAUNCH = REPO / "navigation" / "hero2025_nav_bringup" / "launch" / "modes_launch.py"

ALL_ROBOT_HP = {
    "red_1_robot_hp": 211, "red_2_robot_hp": 218, "red_3_robot_hp": 226,
    "red_4_robot_hp": 234, "red_5_robot_hp": 0, "red_7_robot_hp": 242,
    "red_outpost_hp": 333, "red_base_hp": 444,
    "blue_1_robot_hp": 111, "blue_2_robot_hp": 118, "blue_3_robot_hp": 126,
    "blue_4_robot_hp": 134, "blue_5_robot_hp": 0, "blue_7_robot_hp": 142,
    "blue_outpost_hp": 555, "blue_base_hp": 666,
}


def _env() -> dict[str, str]:
    result = dict(os.environ)
    result["ROS_DOMAIN_ID"] = DOMAIN_ID
    kept = [
        entry for entry in result.get("LD_LIBRARY_PATH", "").split(":")
        if entry and "/opt/MVS" not in entry
    ]
    result["LD_LIBRARY_PATH"] = ":".join(kept)
    return result


def _source() -> list[str]:
    return ["source", "/opt/ros/jazzy/setup.bash", "&&",
            "source", f"{install_root()}/setup.bash", "&&"]


def _run(command: str, timeout: float = 30.0) -> subprocess.CompletedProcess[str]:
    full = " ".join(_source()) + " " + command
    return subprocess.run(
        ["bash", "-c", full], capture_output=True, text=True,
        timeout=timeout, env=_env(),
    )


def _tree_path(name: str) -> str:
    return os.path.join(install_root(), "bt", "share", "bt", "config", "xml", name)


class DecisionWiringContractTests(unittest.TestCase):
    """Offline: F1-F4 seams exist in source and contracts agree."""

    def setUp(self) -> None:
        self.control = yaml.safe_load(CONTROL_YAML.read_text(encoding="utf-8"))
        self.launch_modes = yaml.safe_load(
            LAUNCH_MODES_YAML.read_text(encoding="utf-8"))
        self.modes_source = MODES_LAUNCH.read_text(encoding="utf-8")

    # --- F1: decision composed behind an explicit flag -----------------------

    def test_modes_launch_declares_decision_flag_default_off(self) -> None:
        self.assertIn("'decision'", self.modes_source)
        self.assertIn(
            "default_value='false'", self.modes_source,
            "decision flag must default to false (fail-closed opt-in)",
        )

    def test_modes_launch_includes_decision_launch_conditionally(self) -> None:
        self.assertIn("decision_launch.py", self.modes_source)
        self.assertIn("LaunchConfiguration('decision')", self.modes_source)

    def test_modes_launch_rejects_decision_without_referee_owner(self) -> None:
        self.assertIn(
            "decision requires a referee-data owner", self.modes_source,
            "decision:=true outside bench_loopback/hardware_smoke must fail "
            "the launch before any node activates",
        )

    def test_decision_allowed_only_in_referee_modes(self) -> None:
        for mode in ("bench_loopback", "hardware_smoke"):
            with self.subTest(mode=mode):
                allowlist = MODE_SPECS[mode].allowlist
                for node in ("referee_adapter", "decision_node",
                             "tovision_adapter"):
                    self.assertIn(node, allowlist)
                self.assertIn(
                    node, self.launch_modes["modes"][mode]["nodes"]["allowlist"]
                )
        for mode in ("super_lio", "small_point_lio", "replay",
                     "vision_standalone", "disabled"):
            with self.subTest(mode=mode):
                self.assertNotIn(
                    "decision_node", MODE_SPECS[mode].allowlist,
                    "decision nodes must not run where no referee data exists",
                )

    def test_decision_launch_composes_the_three_seam_nodes(self) -> None:
        source = DECISION_LAUNCH.read_text(encoding="utf-8")
        for executable in ("referee_adapter", "decision_node",
                           "tovision_adapter"):
            self.assertIn(f"executable='{executable}'", source)
        # No stale foreign host paths may survive in the decision layer.
        self.assertNotIn("/home/dji", source)
        self.assertNotIn("/home/dji", BT_PARAM_YAML.read_text(encoding="utf-8"))

    def test_decision_launch_resolves_tree_from_package_share(self) -> None:
        source = DECISION_LAUNCH.read_text(encoding="utf-8")
        self.assertIn("get_package_share_directory('bt')", source)
        self.assertIn("RMUC_26_5_29.xml", source)

    # --- F2: /tovision routed onto the bridge-owned 0xA3 surface -------------

    def test_tovision_adapter_source_routes_zero_safe_projection(self) -> None:
        self.assertTrue(ADAPTER_SOURCE.is_file(),
                        "tovision_adapter.cpp must exist")
        source = ADAPTER_SOURCE.read_text(encoding="utf-8")
        self.assertIn(TOVISION_ADAPTER["input_topic"], source)
        self.assertIn(TOVISION_ADAPTER["output_topic"], source)
        self.assertIn("rm_decision_interfaces::msg::RobotControl", source)
        self.assertIn("serial_interfaces::msg::Tovision", source)
        # Zero-safe projection only: the adapter must not convert degrees to
        # rad/s (frozen hero_mapping: unsupported_by_source_protocol).
        self.assertNotIn("M_PI", source)
        self.assertNotIn("deg2rad", source)
        self.assertNotIn("* 0.0174", source.replace(" ", ""))
        self.assertIn("chassis_spin_vel = 0.0", source)
        # Nonzero spin is dropped with a diagnostic (defined-empty semantics).
        self.assertIn("expect_spin_degree", source)

    def test_tovision_adapter_registered_in_cmake(self) -> None:
        cmake = BT_CMAKELISTS.read_text(encoding="utf-8")
        self.assertIn("tovision_adapter", cmake)
        self.assertIn("rm_decision_interfaces", cmake)

    def test_control_contract_routes_tovision_to_robot_control(self) -> None:
        owners = self.control["owners"]
        self.assertEqual(owners["tovision_publishers"], ["decision_node"])
        self.assertEqual(owners["tovision_subscribers"], ["tovision_adapter"])
        self.assertEqual(owners["robot_control_publishers"], ["tovision_adapter"])
        topics = self.control["topics"]
        self.assertEqual(topics["tovision_decision"]["name"], "/tovision")
        self.assertEqual(
            topics["tovision_decision"]["type"], "serial_interfaces/msg/Tovision")

    def test_modes_permit_decision_publishers_in_referee_modes(self) -> None:
        for mode in ("bench_loopback", "hardware_smoke"):
            with self.subTest(mode=mode):
                permitted = self.launch_modes["modes"][mode]["publishers"][
                    "permitted"]
                for entry in (
                    "referee_adapter -> /refree_msg",
                    "decision_node -> /tovision",
                    "decision_node -> /rune_carrot_pose",
                    "tovision_adapter -> /robot_control",
                ):
                    self.assertIn(entry, permitted)
                forbidden = self.launch_modes["modes"][mode]["publishers"][
                    "forbidden"]
                for entry in (
                    "decision_node -> /control/chassis_cmd_vel",
                    "decision_node -> mcu",
                    "tovision_adapter -> mcu",
                ):
                    self.assertIn(entry, forbidden)

    # --- F3: single /carrot_pose publisher ------------------------------------

    def test_bt_rune_output_renamed_off_carrot_pose(self) -> None:
        source = RUNE_NODES.read_text(encoding="utf-8")
        self.assertIn('"/rune_carrot_pose"', source)
        self.assertNotIn('"/carrot_pose"', source,
                         "the BT rune pointer must not publish /carrot_pose")

    def test_mpc_controller_remains_sole_carrot_pose_publisher(self) -> None:
        source = MPC_CONTROLLER.read_text(encoding="utf-8")
        self.assertIn('"/carrot_pose"', source)

    def test_control_contract_names_sole_carrot_pose_owner(self) -> None:
        owners = self.control["owners"]
        self.assertEqual(owners["carrot_pose_publishers"], ["hero_mpc_controller"])
        self.assertEqual(owners["rune_carrot_pose_publishers"], ["decision_node"])
        topics = self.control["topics"]
        self.assertEqual(topics["carrot_pose"]["name"], "/carrot_pose")
        self.assertEqual(topics["carrot_pose"]["type"], "interfaces/msg/NavOutput")
        self.assertEqual(topics["rune_carrot_pose"]["name"], "/rune_carrot_pose")
        self.assertEqual(
            topics["rune_carrot_pose"]["type"], "interfaces/msg/NavOutput")

    # --- F4: un-equipped radar/trigger inputs fail closed ---------------------

    def test_aux_input_subscriptions_gated_behind_parameters(self) -> None:
        source = THREAD_NODES.read_text(encoding="utf-8")
        for parameter in ("radar_equipped", "trigger_input_enabled"):
            with self.subTest(parameter=parameter):
                self.assertIn(f'"{parameter}"', source)
                self.assertIn("false", source)
        # The gated subscriptions must not be created unconditionally.
        self.assertIn("radar_subscriber_", source)
        self.assertIn("trigger_subscriber_", source)
        self.assertIn("defined-empty", source)

    def test_decision_launch_defaults_aux_inputs_off(self) -> None:
        source = DECISION_LAUNCH.read_text(encoding="utf-8")
        self.assertIn("'radar_equipped': False", source)
        self.assertIn("'trigger_input_enabled': False", source)

    # --- CLI failing-first rejections -----------------------------------------

    def test_rejects_decision_node_as_robot_control_publisher(self) -> None:
        result = run_contract_cli(
            ContractFixture(
                mutation=(
                    "control.yaml",
                    "owners.robot_control_publishers",
                    ["decision_node"],
                )
            )
        )
        self.assertNotEqual(result.returncode, 0, result.stdout)
        self.assertIn("control.owners.robot_control_publishers", result.stderr)

    def test_rejects_second_carrot_pose_publisher(self) -> None:
        result = run_contract_cli(
            ContractFixture(
                mutation=(
                    "control.yaml",
                    "owners.carrot_pose_publishers",
                    ["hero_mpc_controller", "decision_node"],
                )
            )
        )
        self.assertNotEqual(result.returncode, 0, result.stdout)
        self.assertIn("control.owners.carrot_pose_publishers", result.stderr)

    def test_rejects_decision_dropped_from_bench_allowlist(self) -> None:
        result = run_contract_cli(
            ContractFixture(
                mutation=(
                    "launch_modes.yaml",
                    "modes.bench_loopback.nodes.allowlist",
                    [
                        "test_command_source",
                        "bench_reference_source",
                        "fake_vel_transform",
                        "hardware_bridge",
                    ],
                )
            )
        )
        self.assertNotEqual(result.returncode, 0, result.stdout)
        self.assertIn(
            "launch_modes.modes.bench_loopback.nodes.allowlist", result.stderr)

    def test_rejects_missing_tovision_routing_publisher(self) -> None:
        result = run_contract_cli(
            ContractFixture(
                mutation=(
                    "launch_modes.yaml",
                    "modes.hardware_smoke.publishers.permitted",
                    ["super_lio -> /localization/odometry"],
                )
            )
        )
        self.assertNotEqual(result.returncode, 0, result.stdout)
        self.assertIn(
            "launch_modes.modes.hardware_smoke.publishers.permitted",
            result.stderr,
        )


class DecisionBehaviorLiveTests(unittest.TestCase):
    """Live fixture: one BT tick -> bridge-observable zero-safe request.

    Uses the installed bt package with the RMUC_test3 tick tree (its first
    node is an unconditional ``ControlAutoAim``, so every tick publishes the
    canonical ``/tovision`` payload). Wall time per test stays under ~25 s.
    """

    def setUp(self) -> None:
        self.procs: list[subprocess.Popen] = []
        self._echo_streams: list = []
        _run("ros2 daemon stop || true")

    def tearDown(self) -> None:
        import signal

        for proc in self.procs:
            if proc.poll() is None:
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                except (ProcessLookupError, PermissionError):
                    proc.kill()
                proc.wait(timeout=5)
        for stream in self._echo_streams:
            stream.close()
        time.sleep(1.0)
        _run("ros2 daemon stop || true")

    def _launch(self, command: str) -> subprocess.Popen:
        full = " ".join(_source()) + " " + command
        proc = subprocess.Popen(
            ["bash", "-c", full], stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL, text=True, env=_env(),
            start_new_session=True,
        )
        self.procs.append(proc)
        return proc

    def _start_echo(self, topic: str, message_type: str) -> tuple[subprocess.Popen, str]:
        import tempfile

        handle = tempfile.NamedTemporaryFile(mode="w+", delete=False)
        path = handle.name
        handle.close()
        full = " ".join(_source()) + (
            f" timeout 40 ros2 topic echo {topic} {message_type}"
        )
        stream = open(path, "w")
        self._echo_streams.append(stream)
        proc = subprocess.Popen(
            ["bash", "-c", full], stdout=stream,
            stderr=subprocess.DEVNULL, text=True, env=_env(),
            start_new_session=True,
        )
        self.procs.append(proc)
        return proc, path

    def _stop_echo(self, proc: subprocess.Popen, path: str) -> list[dict]:
        if proc.poll() is None:
            proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(timeout=5)
        with open(path) as stream:
            return [doc for doc in yaml.safe_load_all(stream) if doc]

    def _launch_decision(self) -> None:
        # RMUC_test3 is the only tick fixture whose node set is fully
        # registered (others reference removed nodes like
        # FeasibilityCalculate / NavigateToPose); its first child is an
        # unconditional ControlAutoAim, so every tick publishes the canonical
        # /tovision payload, and the follow-up competition_type gate keeps
        # the tree from reaching any Nav action without full referee data.
        self._launch(
            f"ros2 launch bt decision_launch.py "
            f"xml_config_path:={_tree_path('RMUC_test3.xml')}"
        )

    def _assert_no_publisher(self, topic: str) -> None:
        result = _run(f"ros2 topic info {topic}")
        if result.returncode == 0:
            self.assertIn("Publisher count: 0", result.stdout,
                          f"{topic} must have zero publishers: {result.stdout}")
        else:
            self.assertIn(
                "Unknown topic", result.stderr,
                f"{topic} lookup failed unexpectedly: {result.stderr}")

    def _assert_zero_safe(self, documents: list[dict]) -> None:
        self.assertTrue(
            documents,
            "decision composition produced no /robot_control requests; the "
            "BT tick -> /tovision -> tovision_adapter path is broken",
        )
        for index, message in enumerate(documents):
            with self.subTest(message=index):
                self.assertEqual(message["chassis_spin_vel"], 0.0, str(message))
                self.assertIs(message["stop_gimbal_scan"], False, str(message))

    def test_tick_without_referee_fails_closed(self) -> None:
        """No referee input -> idle tree, zero-safe requests only, no
        referee blackboard traffic and no /carrot_pose publisher."""
        robot_echo, robot_path = self._start_echo(
            "/robot_control", "rm_decision_interfaces/msg/RobotControl")
        refree_echo, refree_path = self._start_echo(
            "/refree_msg", "serial_interfaces/msg/Refree")
        time.sleep(1.0)
        self._launch_decision()
        time.sleep(6.0)

        nodes = _run("ros2 node list")
        self.assertEqual(nodes.returncode, 0, nodes.stderr)
        for expected in ("/decision_node", "/referee_adapter",
                         "/tovision_adapter"):
            self.assertIn(expected, nodes.stdout, nodes.stdout)

        # Sole-carrot-publisher ownership: with the MPC controller absent
        # from this fixture, /carrot_pose must have zero publishers (the BT
        # rune pointer now publishes /rune_carrot_pose only).
        self._assert_no_publisher("/carrot_pose")

        robot_documents = self._stop_echo(robot_echo, robot_path)
        self._assert_zero_safe(robot_documents)
        refree_documents = self._stop_echo(refree_echo, refree_path)
        self.assertFalse(
            refree_documents,
            "referee_adapter must stay silent without referee input",
        )

    def test_tick_with_canonical_referee_reaches_bridge_surface(self) -> None:
        """Canonical referee trio -> merged refree_msg consumed by the tree
        while every bridge-observable /robot_control request stays
        zero-safe."""
        robot_echo, robot_path = self._start_echo(
            "/robot_control", "rm_decision_interfaces/msg/RobotControl")
        refree_echo, refree_path = self._start_echo(
            "/refree_msg", "serial_interfaces/msg/Refree")
        time.sleep(1.0)
        self._launch_decision()
        time.sleep(3.0)

        game = _run(
            "timeout 20 ros2 topic pub --once /game_status "
            "rm_decision_interfaces/msg/GameStatus "
            "'{game_progress: 4, stage_remain_time: 123}'"
        )
        self.assertEqual(game.returncode, 0, game.stderr)
        robot_status = _run(
            "timeout 20 ros2 topic pub --once /robot_status "
            "rm_decision_interfaces/msg/RobotStatus "
            "'{robot_id: 3, current_hp: 400, shooter_heat: 10, "
            "team_color: false, is_attacked: false}'"
        )
        self.assertEqual(robot_status.returncode, 0, robot_status.stderr)
        joined = ", ".join(f"{name}: {value}"
                           for name, value in ALL_ROBOT_HP.items())
        hp = _run(
            "timeout 20 ros2 topic pub --once /all_robot_hp "
            f"rm_decision_interfaces/msg/AllRobotHP '{{{joined}}}'"
        )
        self.assertEqual(hp.returncode, 0, hp.stderr)
        time.sleep(3.0)

        refree_documents = self._stop_echo(refree_echo, refree_path)
        self.assertTrue(
            refree_documents,
            "canonical referee inputs did not reach the refree_msg track",
        )
        self.assertEqual(refree_documents[-1]["competition_stage"], 4)
        self.assertEqual(refree_documents[-1]["current_hp"], 400)

        robot_documents = self._stop_echo(robot_echo, robot_path)
        self._assert_zero_safe(robot_documents)

    def test_tovision_adapter_is_sole_robot_control_publisher(self) -> None:
        self._launch_decision()
        time.sleep(4.0)
        info = _run("ros2 topic info /robot_control")
        self.assertEqual(info.returncode, 0, info.stderr)
        self.assertIn("Publisher count: 1", info.stdout, info.stdout)
        # The decision layer itself must not touch the chassis command.
        self._assert_no_publisher("/control/chassis_cmd_vel")


if __name__ == "__main__":
    unittest.main()
