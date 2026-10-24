from __future__ import annotations

import subprocess
import sys
import unittest

from scripts.tests.runtime_contract_test_support import (
    VALIDATOR,
    ContractFixture,
    JsonValue,
    run_contract_cli,
)


MODES = ("super_lio", "small_point_lio", "replay", "bench_loopback", "hardware_smoke", "disabled")


class RuntimeContractCliTests(unittest.TestCase):
    def assert_rejected(
        self,
        mutation: tuple[str, str, JsonValue],
        field_paths: tuple[str, ...],
    ) -> None:
        result = run_contract_cli(ContractFixture(mutation=mutation))
        self.assertNotEqual(result.returncode, 0, result.stdout)
        self.assertNotIn("Runtime contract validation: PASS", result.stdout)
        for field_path in field_paths:
            self.assertIn(field_path, result.stderr)
        if not any("contract_digests" in field_path for field_path in field_paths):
            self.assertNotIn("contract_digests", result.stderr)

    def test_accepts_all_six_modes(self) -> None:
        for mode in MODES:
            with self.subTest(mode=mode):
                result = run_contract_cli(mode=mode)
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertIn("Runtime contract validation: PASS", result.stdout)

    def test_accepts_top_level_bringup_modes(self) -> None:
        for mode in ("integrated", "vision_standalone", "sim"):
            with self.subTest(mode=mode):
                result = run_contract_cli(mode=mode)
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertIn("Runtime contract validation: PASS", result.stdout)

    def test_rejects_unsafe_top_level_bringup_selections(self) -> None:
        cases: tuple[tuple[str, str, JsonValue, str], ...] = (
            ("sentry_bringup.yaml", "modes.sim.serial.open_policy", "required",
             "sentry_bringup.modes.sim.serial.open_policy"),
            ("sentry_bringup.yaml", "modes.sim.fail_closed.physical_serial", "allowed",
             "sentry_bringup.modes.sim.fail_closed.physical_serial"),
            ("sentry_bringup.yaml", "default_selection.launches_nodes", True,
             "sentry_bringup.default_selection.launches_nodes"),
            ("sentry_bringup.yaml", "default_selection.opens_serial", True,
             "sentry_bringup.default_selection.opens_serial"),
            ("sentry_bringup.yaml", "default_selection.mode", "integrated",
             "sentry_bringup.default_selection.mode"),
            ("sentry_bringup.yaml", "allowed_modes",
             ["integrated", "sim", "production"],
             "sentry_bringup.allowed_modes"),
            ("sentry_bringup.yaml", "modes.integrated.required_owners.mcu_writer",
             "rm_serial_driver",
             "sentry_bringup.modes.integrated.required_owners.mcu_writer"),
            ("sentry_bringup.yaml", "modes.integrated.underlying_modes",
             ["vision_standalone"],
             "sentry_bringup.modes.integrated.underlying_modes.vision_standalone"),
            ("sentry_bringup.yaml", "modes.integrated.fail_closed.no_device_path_profile_gate",
             "open_and_retry",
             "sentry_bringup.modes.integrated.fail_closed.no_device_path_profile_gate"),
            ("sentry_bringup.yaml", "modes.vision_standalone.fail_closed.bridge_serial",
             "allowed",
             "sentry_bringup.modes.vision_standalone.fail_closed.bridge_serial"),
            ("sentry_bringup.yaml", "modes.vision_standalone.required_owners.referee_publisher",
             "hardware_bridge",
             "sentry_bringup.modes.vision_standalone.required_owners.referee_publisher"),
            ("sentry_bringup.yaml", "entrypoint", "modes_launch.py",
             "sentry_bringup.entrypoint"),
        )
        for filename, path, value, field_path in cases:
            with self.subTest(path=path):
                self.assert_rejected((filename, path, value), (field_path,))

    def test_rejects_missing_sentry_bringup_contract(self) -> None:
        missing = run_contract_cli(ContractFixture(missing="sentry_bringup.yaml"))
        self.assertEqual(missing.returncode, 2)
        self.assertIn("sentry_bringup", missing.stderr)
        self.assertNotIn("Traceback", missing.stderr)

    def test_rejects_unknown_key_mode_backend_qos_and_type(self) -> None:
        cases: tuple[tuple[str, str, JsonValue, str], ...] = (
            ("localization.yaml", "unexpected", True, "localization.unexpected"),
            ("launch_modes.yaml", "modes.super_lio.backend", "other_lio", "launch_modes.modes.super_lio.backend"),
            ("localization.yaml", "outputs.odometry.qos.reliability", "sometimes", "localization.outputs.odometry.qos.reliability"),
            ("localization.yaml", "outputs.odometry.type", "geometry_msgs/msg/Pose", "localization.outputs.odometry.type"),
            ("localization.yaml", "outputs.odometry.extra", True, "localization.outputs.odometry.extra"),
            ("localization.yaml", "outputs.odometry.qos", "reliable", "localization.outputs.odometry.qos"),
        )
        for filename, path, value, field_path in cases:
            with self.subTest(path=path):
                self.assert_rejected((filename, path, value), (field_path,))

        result = run_contract_cli(mode="production")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("mode", result.stderr)

    def test_rejects_wrong_localization_topics_frames_and_depth(self) -> None:
        cases: tuple[tuple[str, JsonValue], ...] = (
            ("inputs.lidar.topic", "/legacy/lidar"),
            ("inputs.imu.topic", "/legacy/imu"),
            ("inputs.imu.type", "sensor_msgs/msg/PointCloud2"),
            ("outputs.odometry.topic", "/legacy/odometry"),
            ("outputs.odometry.frame", "map"),
            ("outputs.odometry.child_frame", "base_footprint"),
            ("outputs.odometry.qos.depth", 1),
            ("outputs.cloud_registered.qos.reliability", "reliable"),
            ("outputs.cloud_registered.qos.depth", 10),
            ("outputs.cloud_registered.frame", "lidar_link"),
        )
        for path, value in cases:
            with self.subTest(path=path):
                self.assert_rejected(
                    ("localization.yaml", path, value),
                    (f"localization.{path}",),
                )

    def test_rejects_wrong_frame_chain_edges(self) -> None:
        cases: tuple[tuple[str, JsonValue], ...] = (
            ("transforms.dynamic.parent", "map"),
            ("transforms.dynamic.child", "odom"),
            ("transforms.map_to_odom.parent", "odom"),
            ("transforms.map_to_odom.child", "base_link"),
            ("transforms.map_to_odom.owners", ["map_odom_identity", "bogus_owner"]),
        )
        for path, value in cases:
            with self.subTest(path=path):
                self.assert_rejected(
                    ("localization.yaml", path, value),
                    (f"localization.{path}",),
                )

    def test_rejects_unknown_map_to_odom_owner_for_none(self) -> None:
        self.assert_rejected(
            ("launch_modes.yaml", "relocalization.map_to_odom_owners.none",
             ["small_gicp_relocalization"]),
            ("launch_modes.relocalization.map_to_odom_owners.none",),
        )

    def test_rejects_duplicate_and_second_owners(self) -> None:
        self.assert_rejected(
            (
                "control.yaml",
                "owners.chassis_command_publishers",
                ["fake_vel_transform", "fake_vel_transform"],
            ),
            ("control.owners.chassis_command_publishers",),
        )
        for path, value in (
            ("owners.chassis_command_publishers", ["fake_vel_transform", "teleop_command_source"]),
            ("owners.chassis_command_subscribers", ["hardware_bridge", "nav2_controller"]),
            ("owners.mcu_writers", ["hardware_bridge", "nav2_controller"]),
        ):
            self.assert_rejected(("control.yaml", path, value), (f"control.{path}",))
        for mode, second_backend in (
            ("super_lio", "small_point_lio"),
            ("small_point_lio", "super_lio"),
        ):
            self.assert_rejected(
                (
                    "launch_modes.yaml",
                    f"modes.{mode}.nodes.required",
                    [mode, "robot_state_publisher", second_backend],
                ),
                (f"launch_modes.modes.{mode}.nodes.required",),
            )

    def test_rejects_backend_static_tf_and_direct_mcu_paths(self) -> None:
        for field in ("backend_static_tf_allowed", "identity_backend_static_tf_allowed"):
            self.assert_rejected(
                ("localization.yaml", f"transforms.{field}", True),
                (f"localization.transforms.{field}",),
            )
        for path, value in (
            ("transforms.dynamic.owners", ["selected_backend", "robot_state_publisher"]),
            ("transforms.static.owners", ["robot_state_publisher", "super_lio"]),
        ):
            self.assert_rejected(("localization.yaml", path, value), (f"localization.{path}",))
        self.assert_rejected(
            (
                "control.yaml",
                "forbidden_direct_paths",
                ["planner -> chassis", "lio_backend -> mcu"],
            ),
            ("control.forbidden_direct_paths",),
        )

    def test_rejects_control_pipeline_and_watchdog_bypasses(self) -> None:
        for path, value in (
            ("pipeline.transform", "teleop_command_source"),
            ("pipeline.bridge", "nav2_controller"),
            ("watchdog.zero_command_required", False),
        ):
            self.assert_rejected(("control.yaml", path, value), (f"control.{path}",))

    def test_rejects_unsafe_launch_mode_policies(self) -> None:
        cases: tuple[tuple[str, JsonValue], ...] = (
            ("modes.replay.serial.open_policy", "required"),
            ("modes.bench_loopback.serial.transport", "none"),
            ("modes.disabled.motion.policy", "profile_bounded"),
            ("modes.hardware_smoke.profile_requirement", "configured_profile"),
        )
        for path, value in cases:
            with self.subTest(path=path):
                self.assert_rejected(
                    ("launch_modes.yaml", path, value),
                    (f"launch_modes.{path}",),
                )

    def test_rejects_stale_cross_file_version_and_digest(self) -> None:
        self.assert_rejected(
            ("control.yaml", "contract_version", "0.9.0"),
            ("control.contract_version", "launch_modes.contract_digests.control.version"),
        )
        self.assert_rejected(
            (
                "launch_modes.yaml",
                "contract_digests.localization.sha256",
                "0" * 64,
            ),
            ("launch_modes.contract_digests.localization.sha256",),
        )

    def test_rejects_malformed_duplicate_keys_and_untrusted_owner_names(self) -> None:
        malformed = run_contract_cli(ContractFixture(malformed=("control.yaml", "schema_version: [unterminated")))
        self.assertNotEqual(malformed.returncode, 0)
        self.assertIn("control", malformed.stderr)
        self.assertNotIn("Traceback", malformed.stderr)

        duplicate = run_contract_cli(ContractFixture(malformed=("control.yaml", "schema_version: 1\nschema_version: 1\n")))
        self.assertNotEqual(duplicate.returncode, 0)
        self.assertIn("control.schema_version", duplicate.stderr)

        self.assert_rejected(
            ("control.yaml", "owners.mcu_writers", ["../../untrusted"]),
            ("control.owners.mcu_writers",),
        )

    def test_rejects_untrusted_file_shapes_without_tracebacks(self) -> None:
        for malformed in (
            ("localization.yaml", "[]\n"),
            ("control.yaml", "1: value\n"),
            ("launch_modes.yaml", "!!python/object/apply:os.system ['false']\n"),
        ):
            result = run_contract_cli(ContractFixture(malformed=malformed))
            self.assertEqual(result.returncode, 2)
            self.assertNotIn("Traceback", result.stderr)
        undecodable = run_contract_cli(ContractFixture(malformed_bytes=("control.yaml", b"\xff\xfe")))
        self.assertEqual(undecodable.returncode, 2)
        self.assertIn("control", undecodable.stderr)
        self.assertNotIn("Traceback", undecodable.stderr)
        missing = run_contract_cli(ContractFixture(missing="localization.yaml"))
        self.assertEqual(missing.returncode, 2)
        self.assertIn("localization", missing.stderr)

    def test_help_documents_contract_directory_and_mode(self) -> None:
        result = subprocess.run(
            [sys.executable, str(VALIDATOR), "--help"],
            capture_output=True,
            check=False,
            text=True,
            timeout=5,
        )
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("contracts_dir", result.stdout)
        self.assertIn("--mode", result.stdout)


if __name__ == "__main__":
    unittest.main()
