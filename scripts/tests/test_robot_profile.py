from __future__ import annotations

import unittest

from profile_test_support import complete_text, replace_once, run_profile


class RobotProfileCliTests(unittest.TestCase):
    def assert_rejected(self, profile: str, field_paths: tuple[str, ...]) -> None:
        result = run_profile(profile)
        self.assertNotEqual(result.returncode, 0, result.stdout)
        self.assertNotIn("Profile validation: PASS", result.stdout)
        for field_path in field_paths:
            self.assertIn(field_path, result.stderr)

    def test_accepts_complete_synthetic_profile(self) -> None:
        # Given / When
        result = run_profile(complete_text())

        # Then
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("Profile validation: PASS", result.stdout)

    def test_rejects_unconfigured_profile(self) -> None:
        # Given / When / Then
        self.assert_rejected(
            replace_once("configured: true", "configured: false"),
            ("configured",),
        )

    def test_reports_all_missing_required_fields(self) -> None:
        # Given
        profile = "schema_version: 1\nconfigured: true\n"

        # When / Then
        self.assert_rejected(
            profile,
            (
                "profile_version",
                "firmware.version.value",
                "serial.stable_symlink.value",
                "lidar.model.value",
                "time_sync.status.value",
                "chassis.watchdog_timeout.value",
            ),
        )

    def test_rejects_legacy_serial_device(self) -> None:
        # Given / When / Then
        self.assert_rejected(
            replace_once(
                'value: "/dev/serial/by-id/usb-Synthetic_MCU_TEST001-if00"',
                'value: "/dev/ttyACM0"',
            ),
            ("serial.stable_symlink.value",),
        )

    def test_rejects_wildcard_serial_device(self) -> None:
        # Given / When / Then
        self.assert_rejected(
            replace_once(
                'value: "/dev/serial/by-id/usb-Synthetic_MCU_TEST001-if00"',
                'value: "/dev/serial/by-id/usb-Synthetic_MCU_*"',
            ),
            ("serial.stable_symlink.value",),
        )

    def test_rejects_invalid_network_values(self) -> None:
        # Given
        profile = complete_text().replace('value: "198.51.100.20"', 'value: "999.1.2.3"', 1)
        profile = profile.replace("value: 56100", "value: 70000", 1)

        # When / Then
        self.assert_rejected(profile, ("lidar.ip.value", "lidar.ports.command.value"))

    def test_rejects_missing_firmware_and_clock_evidence(self) -> None:
        # Given
        profile = complete_text().replace(
            """evidence: &static_evidence
      path: "__EVIDENCE_PATH__"
      sha256: "__EVIDENCE_SHA256__"
      source_date: "__SOURCE_DATE__"
      evidence_kind: static_document""",
            "evidence: &static_evidence {}",
            1,
        )
        profile = profile.replace(
            'status: {value: "synchronized", source: time_service, evidence: *volatile_evidence}',
            'status: {value: "synchronized", source: time_service, evidence: null}',
            1,
        )

        # When / Then
        self.assert_rejected(profile, ("firmware.version.evidence", "time_sync.status.evidence"))

    def test_rejects_nonpositive_limits_and_watchdog(self) -> None:
        # Given
        profile = complete_text().replace("value: 1.5", "value: 0.0", 1)
        profile = profile.replace("value: 0.2", "value: -0.1", 1)

        # When / Then
        self.assert_rejected(
            profile,
            ("chassis.max_linear_speed.value", "chassis.watchdog_timeout.value"),
        )

    def test_rejects_malformed_and_nonfinite_transforms(self) -> None:
        # Given
        profile = complete_text().replace("- [1.0, 0.0, 0.0, 0.12]", "- [.nan]", 1)

        # When / Then
        self.assert_rejected(profile, ("transforms.lidar_to_base.matrix",))

    def test_rejects_identity_transform_without_measured_evidence(self) -> None:
        # Given
        profile = complete_text().replace(
            """    matrix:
      - [1.0, 0.0, 0.0, 0.12]
      - [0.0, 1.0, 0.0, 0.01]
      - [0.0, 0.0, 1.0, 0.22]
      - [0.0, 0.0, 0.0, 1.0]
    identity_measured: false""",
            """    matrix:
      - [1.0, 0.0, 0.0, 0.0]
      - [0.0, 1.0, 0.0, 0.0]
      - [0.0, 0.0, 1.0, 0.0]
      - [0.0, 0.0, 0.0, 1.0]
    identity_measured: false""",
            1,
        )

        # When / Then
        self.assert_rejected(profile, ("transforms.lidar_to_base.identity_measured",))

    def test_accepts_identity_transform_with_measured_evidence(self) -> None:
        # Given
        profile = complete_text().replace(
            """    matrix:
      - [1.0, 0.0, 0.0, 0.12]
      - [0.0, 1.0, 0.0, 0.01]
      - [0.0, 0.0, 1.0, 0.22]
      - [0.0, 0.0, 0.0, 1.0]
    identity_measured: false""",
            """    matrix:
      - [1.0, 0.0, 0.0, 0.0]
      - [0.0, 1.0, 0.0, 0.0]
      - [0.0, 0.0, 1.0, 0.0]
      - [0.0, 0.0, 0.0, 1.0]
    identity_measured: true""",
            1,
        )

        # When
        result = run_profile(profile)

        # Then
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_rejects_zero_transform(self) -> None:
        # Given
        profile = complete_text().replace(
            """    matrix:
      - [1.0, 0.0, 0.0, 0.12]
      - [0.0, 1.0, 0.0, 0.01]
      - [0.0, 0.0, 1.0, 0.22]
      - [0.0, 0.0, 0.0, 1.0]""",
            """    matrix:
      - [0.0, 0.0, 0.0, 0.0]
      - [0.0, 0.0, 0.0, 0.0]
      - [0.0, 0.0, 0.0, 0.0]
      - [0.0, 0.0, 0.0, 0.0]""",
            1,
        )

        # When / Then
        self.assert_rejected(profile, ("transforms.lidar_to_base.matrix",))

    def test_rejects_topic_and_frame_collisions(self) -> None:
        # Given
        profile = complete_text().replace(
            'name: "/sensors/imu"',
            'name: "/sensors/lidar"',
            1,
        )
        profile = profile.replace('imu: "imu_link"', 'imu: "lidar_link"', 1)

        # When / Then
        self.assert_rejected(profile, ("topics.imu.name", "frames.imu"))

    def test_rejects_noncanonical_normalized_topic(self) -> None:
        # Given / When / Then
        self.assert_rejected(
            replace_once(
                'name: "/localization/odometry"',
                'name: "/legacy/odometry"',
            ),
            ("topics.odometry.name",),
        )

    def test_rejects_transform_frame_mismatch(self) -> None:
        # Given / When / Then
        self.assert_rejected(
            replace_once('child: "lidar_link"', 'child: "legacy_lidar_frame"'),
            ("transforms.lidar_to_base.child",),
        )

    def test_rejects_unsupported_qos(self) -> None:
        # Given / When / Then
        self.assert_rejected(
            replace_once(
                """  lidar:
    name: "/sensors/lidar"
    type: "sensor_msgs/msg/PointCloud2"
    qos: {reliability: "best_effort", durability: "volatile", history: "keep_last", depth: 1}""",
                """  lidar:
    name: "/sensors/lidar"
    type: "sensor_msgs/msg/PointCloud2"
    qos: {reliability: "sometimes", durability: "volatile", history: "keep_last", depth: 1}""",
            ),
            ("topics.lidar.qos.reliability",),
        )

    def test_rejects_malformed_yaml_without_traceback(self) -> None:
        # Given / When
        result = run_profile("configured: [unterminated")

        # Then
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("profile", result.stderr)
        self.assertNotIn("Traceback", result.stderr)

    def test_rejects_missing_perception_block(self) -> None:
        # Given
        profile = complete_text().replace(
            "perception:\n"
            "  radar_equipped: false\n"
            "  mask_id_enabled: false\n"
            "  color_map_file: null\n"
            "  yaml_file: null",
            "",
            1,
        )

        # When / Then
        self.assert_rejected(profile, ("perception:",))

    def test_rejects_missing_radar_equipped(self) -> None:
        # Given / When / Then
        self.assert_rejected(
            complete_text().replace("  radar_equipped: false\n", "", 1),
            ("perception.radar_equipped",),
        )

    def test_rejects_non_bool_radar_equipped(self) -> None:
        # Given / When / Then
        self.assert_rejected(
            complete_text().replace(
                "  radar_equipped: false", '  radar_equipped: "false"', 1
            ),
            ("perception.radar_equipped",),
        )

    def test_rejects_missing_mask_id_enabled(self) -> None:
        # Given / When / Then
        self.assert_rejected(
            complete_text().replace("  mask_id_enabled: false\n", "", 1),
            ("perception.mask_id_enabled",),
        )

    def test_rejects_mask_enabled_without_color_map_paths(self) -> None:
        # Given
        profile = complete_text().replace(
            "  mask_id_enabled: false", "  mask_id_enabled: true", 1
        )

        # When / Then
        self.assert_rejected(
            profile,
            ("perception.color_map_file", "perception.yaml_file"),
        )

    def test_rejects_mask_enabled_with_unreadable_color_map(self) -> None:
        # Given
        profile = complete_text().replace(
            "  mask_id_enabled: false", "  mask_id_enabled: true", 1
        )
        profile = profile.replace(
            "  color_map_file: null",
            '  color_map_file: "/definitely/missing/map.png"',
            1,
        )
        profile = profile.replace(
            "  yaml_file: null",
            '  yaml_file: "/definitely/missing/map.yaml"',
            1,
        )

        # When / Then
        self.assert_rejected(
            profile,
            ("perception.color_map_file", "perception.yaml_file"),
        )

    def test_accepts_mask_enabled_with_readable_color_map(self) -> None:
        # Given: mask enabled and both paths resolve to an existing file.
        profile = complete_text().replace(
            "  mask_id_enabled: false", "  mask_id_enabled: true", 1
        )
        profile = profile.replace(
            "  color_map_file: null",
            '  color_map_file: "__EVIDENCE_PATH__"',
            1,
        )
        profile = profile.replace(
            "  yaml_file: null",
            '  yaml_file: "__EVIDENCE_PATH__"',
            1,
        )

        # When
        result = run_profile(profile)

        # Then
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("Profile validation: PASS", result.stdout)


if __name__ == "__main__":
    unittest.main()
