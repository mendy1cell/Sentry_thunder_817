"""Task 23 contract test: Sentry27 profile source-proven evidence.

The Sentry27 profile is enriched only with static facts that the actual-robot
source manifest (Task 22) proves. Every source-proven field points its evidence
at the checked-in manifest and pins the manifest SHA-256. Fields that require
live device enumeration, firmware binary introspection, a verified time-sync
service, or a measured camera extrinsic stay null, so the production validator
remains fail-closed while downstream offline work proceeds.

Standard-library + PyYAML only; reuses the existing validator, no new framework.
"""

from __future__ import annotations

import copy
import hashlib
import subprocess
import sys
import unittest
from pathlib import Path

import yaml

# scripts/tests/test_sentry27_profile_source_evidence.py -> repo root
_REPO_ROOT = Path(__file__).resolve().parents[2]
_PROFILE = (
    _REPO_ROOT / "planning" / "hero2025_nav_bringup" / "config"
    / "robot_profiles" / "sentry27.yaml"
)
_MANIFEST = _REPO_ROOT / "docs" / "hardware" / "actual-robot-source-manifest.json"
_VALIDATOR = _REPO_ROOT / "scripts" / "validate_robot_profile.py"

# Source-proven constants derived from the manifest's source files.
_PACKET_HPP_SHA = "e53e9c4911a03324c6083f4de1173a22995e987c7f8efe476824634c91a953e7"
_PROTOCOL_SCHEMA = f"packet-schema-{_PACKET_HPP_SHA[:16]}"
_MANIFEST_REL = "../../../../docs/hardware/actual-robot-source-manifest.json"
_BASE_TO_LIDAR_Z = 0.66
_LIDAR_TO_IMU = (-0.011, -0.02329, 0.04412)

# (dotted path to a field dict, proven "value") -- static source facts only.
_PROVEN_VALUES = (
    ("firmware.protocol_version", _PROTOCOL_SCHEMA),
    ("serial.vid", "0483"),
    ("serial.pid", "5740"),
    ("serial.baud_rate", 115200),
    ("serial.parity", "none"),
    ("serial.stop_bits", 1),
    ("lidar.model", "Livox MID360"),
    ("lidar.ip", "192.168.1.155"),
    ("lidar.host_ip", "192.168.1.50"),
    ("lidar.ports.command", 56100),
    ("lidar.ports.push", 56200),
    ("lidar.ports.point", 56300),
    ("lidar.ports.imu", 56400),
    ("lidar.ports.log", 56500),
    ("imu.accelerometer_units", "g"),
    ("imu.gyroscope_units", "rad/s"),
    ("imu.time_source", "livox_packet_timestamp"),
    ("chassis.max_linear_speed", 2.4),
    ("chassis.max_angular_speed", 2.8),
)

# dotted paths whose "value" must stay null (genuinely unresolved requirements).
_UNRESOLVED_VALUES = (
    "firmware.version",
    "serial.stable_symlink",
    "serial.serial_number",
    "serial.data_bits",
    "lidar.serial_number",
    "time_sync.method",
    "time_sync.status",
    "chassis.watchdog_timeout",
)

# Static navigation/config facts: proven from config files (nav2_params_real,
# measurement_params_real, super_lio livox extrinsic), NOT physical chassis tests
# or calibration runs. Source must be navigation_config with static_document evidence.
_NAVIGATION_CONFIG_FIELDS = (
    "transforms.lidar_to_base",
    "transforms.imu_to_base",
    "chassis.max_linear_speed",
    "chassis.max_angular_speed",
)


def _load_profile() -> dict:
    with _PROFILE.open(encoding="utf-8") as handle:
        return yaml.safe_load(handle)


def _manifest_sha() -> str:
    return hashlib.sha256(_MANIFEST.read_bytes()).hexdigest()


def _get(root: dict, dotted: str):
    current = root
    for part in dotted.split("."):
        current = current[part]
    return current


def _close(actual: float, expected: float) -> bool:
    return abs(actual - expected) < 1e-9


def _assert_contract(profile: dict) -> None:
    """Raise AssertionError unless ``profile`` matches source-proven evidence.

    Pure in-memory check over a (possibly mutated) profile dict, so mutation
    tests can deep-copy the loaded profile and re-run this contract.
    """
    assert profile["configured"] is False, "profile must remain configured:false"
    assert profile["profile_version"] == "1.1.0"
    for field, expected in _PROVEN_VALUES:
        actual = _get(profile, field)["value"]
        assert actual == expected, f"{field}: expected {expected!r}, got {actual!r}"
    for field in _UNRESOLVED_VALUES:
        actual = _get(profile, field)["value"]
        assert actual is None, f"{field}: must stay null, got {actual!r}"
    # base_link -> lidar_link: identity rotation, Z = +0.66 m.
    lidar_matrix = _get(profile, "transforms.lidar_to_base.matrix")
    assert lidar_matrix[0] == [1.0, 0.0, 0.0, 0.0]
    assert lidar_matrix[1] == [0.0, 1.0, 0.0, 0.0]
    assert lidar_matrix[2] == [0.0, 0.0, 1.0, _BASE_TO_LIDAR_Z]
    assert _get(profile, "transforms.lidar_to_base.identity_measured") is False
    # base_link -> imu_link: identity rotation; translation composes base->lidar
    # with the evidenced lidar->imu extrinsic (the driver's internal 180-degree
    # IMU data extrinsic is applied to published data, NOT to this TF).
    imu_matrix = _get(profile, "transforms.imu_to_base.matrix")
    assert _close(imu_matrix[0][3], _LIDAR_TO_IMU[0])
    assert _close(imu_matrix[1][3], _LIDAR_TO_IMU[1])
    assert _close(imu_matrix[2][3], _BASE_TO_LIDAR_Z + _LIDAR_TO_IMU[2])
    # front camera serial and extrinsic remain explicitly unresolved.
    assert profile["cameras"][0]["serial_number"]["value"] is None
    assert profile["transforms"]["cameras"][0]["matrix"] is None
    # Static navigation-config facts must be tagged honestly: navigation_config
    # source + static_document evidence, never physical chassis_test/calibration
    # labels (the evidence is the static source manifest, not a test or run).
    for field in _NAVIGATION_CONFIG_FIELDS:
        record = _get(profile, field)
        assert record["source"] == "navigation_config", f"{field}.source"
        assert record["evidence"]["evidence_kind"] == "static_document", f"{field}.kind"


def _assert_evidence_points_to_manifest(profile: dict) -> None:
    """Every source-proven field's evidence pins the checked-in manifest."""
    digest = _manifest_sha()
    fields = [f for f, _ in _PROVEN_VALUES]
    fields += ["transforms.lidar_to_base", "transforms.imu_to_base"]
    for field in fields:
        record = _get(profile, field)["evidence"]
        assert record["path"] == _MANIFEST_REL, f"{field}.evidence.path"
        assert record["sha256"] == digest, f"{field}.evidence.sha256"


class Sentry27ProfileSourceEvidenceTests(unittest.TestCase):
    """The profile carries exactly the static facts the source manifest proves."""

    def test_profile_satisfies_full_source_contract(self) -> None:
        # Given / When / Then: the committed profile satisfies every clause.
        _assert_contract(_load_profile())

    def test_profile_remains_unconfigured_with_bumped_version(self) -> None:
        profile = _load_profile()
        self.assertFalse(profile["configured"])
        self.assertEqual(profile["profile_version"], "1.1.0")

    def test_protocol_version_is_source_packet_schema_not_firmware_binary(self) -> None:
        # Given: the manifest pins packet.hpp by SHA-256
        # Then: protocol_version tags that source schema, not a firmware version
        self.assertEqual(
            _get(_load_profile(), "firmware.protocol_version")["value"],
            _PROTOCOL_SCHEMA,
        )

    def test_all_proven_values_match_source_exactly(self) -> None:
        profile = _load_profile()
        for field, expected in _PROVEN_VALUES:
            self.assertEqual(_get(profile, field)["value"], expected, field)

    def test_all_unresolved_requirements_remain_null(self) -> None:
        profile = _load_profile()
        for field in _UNRESOLVED_VALUES:
            self.assertIsNone(_get(profile, field)["value"], field)

    def test_imu_to_base_translation_composes_base_lidar_and_lidar_imu(self) -> None:
        # Given: base->lidar Z and evidenced lidar->imu extrinsic
        # Then: imu_to_base translation = base->lidar + lidar->imu (no 180-deg)
        imu_matrix = _get(_load_profile(), "transforms.imu_to_base.matrix")
        self.assertAlmostEqual(imu_matrix[0][3], _LIDAR_TO_IMU[0])
        self.assertAlmostEqual(imu_matrix[1][3], _LIDAR_TO_IMU[1])
        self.assertAlmostEqual(imu_matrix[2][3], _BASE_TO_LIDAR_Z + _LIDAR_TO_IMU[2])

    def test_front_camera_serial_and_extrinsic_are_unresolved(self) -> None:
        profile = _load_profile()
        self.assertEqual(profile["cameras"][0]["frame"], "camera_optical_frame")
        self.assertIsNone(profile["cameras"][0]["serial_number"]["value"])
        self.assertIsNone(profile["transforms"]["cameras"][0]["matrix"])

    def test_no_legacy_device_path_or_commented_camera_serial(self) -> None:
        text = _PROFILE.read_text(encoding="utf-8")
        self.assertNotIn("/dev/ttyACM0", text)
        self.assertNotIn("DA9047663", text)

    def test_all_proven_evidence_pins_the_checked_in_manifest(self) -> None:
        _assert_evidence_points_to_manifest(_load_profile())

    def test_production_validator_fails_closed_with_expected_blockers(self) -> None:
        # Given: the enriched but configured:false profile on its real path
        # When: the production validator runs (manifest evidence resolves)
        result = subprocess.run(
            [sys.executable, str(_VALIDATOR), str(_PROFILE)],
            capture_output=True,
            check=False,
            text=True,
            timeout=10,
        )
        # Then: it fails closed and names every genuine unresolved requirement
        self.assertNotEqual(result.returncode, 0, result.stdout)
        self.assertIn("Profile validation: FAIL", result.stderr)
        for blocker in (
            "configured: production validation requires true",
            "firmware.version.value",
            "serial.stable_symlink",
            "serial.data_bits",
            "lidar.serial_number",
            "time_sync.method",
            "time_sync.status",
            "chassis.watchdog_timeout",
            "cameras[0].serial_number",
            "transforms.cameras[0].matrix",
        ):
            self.assertIn(blocker, result.stderr, f"expected blocker: {blocker}")
        # And it does NOT report any source-proven field as missing/invalid.
        for filled in (
            "firmware.protocol_version",
            "serial.vid",
            "serial.pid",
            "serial.baud_rate",
            "serial.parity",
            "serial.stop_bits",
            "lidar.model",
            "lidar.ip.value",
            "lidar.host_ip.value",
            "lidar.ports",
            "imu.accelerometer_units",
            "imu.gyroscope_units",
            "imu.time_source",
            "transforms.lidar_to_base",
            "transforms.imu_to_base",
            "chassis.max_linear_speed",
            "chassis.max_angular_speed",
        ):
            self.assertNotIn(filled, result.stderr, f"filled field reported: {filled}")


class Sentry27ProfileSourceMutationTests(unittest.TestCase):
    """Adversarial fixtures: each mutation must break the source contract."""

    def _assert_mutation_rejected(self, mutate) -> None:
        profile = copy.deepcopy(_load_profile())
        mutate(profile)
        with self.assertRaises(AssertionError):
            _assert_contract(profile)

    def test_mutation_changing_lidar_ip_is_rejected(self) -> None:
        self._assert_mutation_rejected(
            lambda p: _get(p, "lidar.ip").__setitem__("value", "10.0.0.1")
        )

    def test_mutation_changing_baud_is_rejected(self) -> None:
        self._assert_mutation_rejected(
            lambda p: _get(p, "serial.baud_rate").__setitem__("value", 9600)
        )

    def test_mutation_changing_base_to_lidar_translation_is_rejected(self) -> None:
        def mutate(profile: dict) -> None:
            _get(profile, "transforms.lidar_to_base.matrix")[2][3] = 0.50
        self._assert_mutation_rejected(mutate)

    def test_mutation_breaking_imu_composition_is_rejected(self) -> None:
        # Simulate forgetting the lidar->imu Z offset (drop the composition).
        def mutate(profile: dict) -> None:
            _get(profile, "transforms.imu_to_base.matrix")[2][3] = _BASE_TO_LIDAR_Z
        self._assert_mutation_rejected(mutate)

    def test_mutation_changing_protocol_schema_hash_is_rejected(self) -> None:
        self._assert_mutation_rejected(
            lambda p: _get(p, "firmware.protocol_version").__setitem__(
                "value", "packet-schema-deadbeefdeadbeef"
            )
        )

    def test_mutation_filling_reserved_field_without_distinct_evidence_is_rejected(
        self,
    ) -> None:
        # data_bits is reserved (null): reusing the manifest evidence is not a
        # distinct source proving data bits, so the exact-value policy rejects it.
        def mutate(profile: dict) -> None:
            field = _get(profile, "serial.data_bits")
            field["value"] = 8
            field["source"] = "protocol_specification"
            field["evidence"] = copy.deepcopy(_get(profile, "serial.parity")["evidence"])
        self._assert_mutation_rejected(mutate)

    def test_mutation_reverting_to_physical_taxonomy_is_rejected(self) -> None:
        # Regression for the verifier evidence-taxonomy defect: static config
        # facts must not be re-tagged as physical chassis_test / calibration_run
        # with calibration_record evidence.
        def mutate(profile: dict) -> None:
            _get(profile, "chassis.max_linear_speed")["source"] = "chassis_test"
            _get(profile, "transforms.lidar_to_base")["source"] = "calibration_run"
            _get(profile, "transforms.imu_to_base")["evidence"]["evidence_kind"] = "calibration_record"
        self._assert_mutation_rejected(mutate)


if __name__ == "__main__":
    unittest.main()
