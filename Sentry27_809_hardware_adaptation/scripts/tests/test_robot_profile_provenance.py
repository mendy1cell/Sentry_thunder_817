from __future__ import annotations

import unittest

from profile_test_support import complete_text, replace_once, run_profile


class RobotProfileProvenanceTests(unittest.TestCase):
    def assert_rejected(self, profile: str, field_path: str) -> None:
        result = run_profile(profile)
        self.assertNotEqual(result.returncode, 0, result.stdout)
        self.assertNotIn("Profile validation: PASS", result.stdout)
        self.assertIn(field_path, result.stderr)

    def test_rejects_nonfinite_firmware_version(self) -> None:
        # Given / When / Then
        self.assert_rejected(
            replace_once('value: "fw-2.4.1"', "value: .nan"),
            "firmware.version.value",
        )

    def test_rejects_nonfinite_measurement(self) -> None:
        # Given / When / Then
        self.assert_rejected(
            replace_once('value: "1234"', "value: .inf"),
            "serial.vid.value",
        )

    def test_rejects_sentinel_firmware_version(self) -> None:
        # Given / When / Then
        self.assert_rejected(
            replace_once('value: "fw-2.4.1"', 'value: "unknown"'),
            "firmware.version.value",
        )

    def test_rejects_malformed_protocol_version(self) -> None:
        # Given / When / Then
        self.assert_rejected(
            replace_once('value: "protocol-v3"', 'value: "latest version!"'),
            "firmware.protocol_version.value",
        )

    def test_rejects_arbitrary_measurement_source(self) -> None:
        # Given / When / Then
        self.assert_rejected(
            replace_once(
                """    value: "fw-2.4.1"
    source: firmware_manifest
    evidence: &static_evidence""",
                """    value: "fw-2.4.1"
    source: "trust me, copied yesterday"
    evidence: &static_evidence""",
            ),
            "firmware.version.source",
        )

    def test_rejects_missing_evidence_file(self) -> None:
        # Given
        profile = complete_text().replace('__EVIDENCE_PATH__', "/definitely/missing/evidence.bin", 1)

        # When / Then
        self.assert_rejected(profile, "firmware.version.evidence.path")

    def test_rejects_tampered_evidence_digest(self) -> None:
        # Given
        profile = complete_text().replace("__EVIDENCE_SHA256__", "0" * 64, 1)

        # When / Then
        self.assert_rejected(profile, "firmware.version.evidence.sha256")

    def test_rejects_stale_volatile_evidence(self) -> None:
        # Given
        profile = complete_text().replace("__COLLECTED_AT__", "2000-01-01T00:00:00Z", 1)

        # When / Then
        self.assert_rejected(profile, "serial.stable_symlink.evidence.collected_at")

    def test_rejects_future_evidence(self) -> None:
        # Given
        profile = complete_text().replace("__COLLECTED_AT__", "2999-01-01T00:00:00Z", 1)

        # When / Then
        self.assert_rejected(profile, "serial.stable_symlink.evidence.collected_at")

    def test_rejects_static_document_older_than_policy(self) -> None:
        # Given
        profile = complete_text().replace("__SOURCE_DATE__", "2000-01-01T00:00:00Z", 1)

        # When / Then
        self.assert_rejected(profile, "firmware.version.evidence.source_date")


if __name__ == "__main__":
    unittest.main()
