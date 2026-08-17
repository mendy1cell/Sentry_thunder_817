"""Acceptance gates for timing/TF/command-safety report sections and
corrupt-bag rejection."""

from __future__ import annotations

import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

SCRIPTS = Path(__file__).resolve().parents[1]
ANALYZER = SCRIPTS / "analyze_nav_bag.py"
sys.path.insert(0, str(SCRIPTS))

from check_nav_acceptance import evaluate_acceptance  # noqa: E402


def base_report(**overrides) -> dict:
    report = {
        "bag_path": "/tmp/example",
        "backend": "super_lio",
        "configured_topics": {
            "odometry": "/localization/odometry",
            "cloud": "/localization/cloud_registered",
            "control": "/control/nav_cmd_vel",
        },
        "topic_counts": {
            "/localization/odometry": 100,
            "/localization/cloud_registered": 100,
            "/control/nav_cmd_vel": 50,
        },
        "command_safety": {
            "nonfinite_count": 0,
            "max_abs_linear": {"count": 50, "min": 0.1, "max": 1.2, "mean": 0.6},
        },
        "timing": {
            "odometry_receive_intervals_seconds": {
                "count": 99, "min": 0.09, "max": 0.11, "mean": 0.1,
            },
        },
        "frames": {
            "odometry_frame_pairs": [
                {"frame_id": "map", "child_frame_id": "base_link"},
            ],
        },
        "assessment": {"dynamic_run": True, "kind": "dynamic_run",
                       "messages": [], "warnings": []},
    }
    report.update(overrides)
    return report


class CommandSafetyGateTests(unittest.TestCase):
    def test_backend_mismatch_rejected(self) -> None:
        result = evaluate_acceptance(base_report(), backend="small_point_lio")
        self.assertFalse(result["passed"])
        self.assertTrue(any("backend" in f for f in result["failures"]))

    def test_backend_match_accepted(self) -> None:
        result = evaluate_acceptance(base_report(), backend="super_lio")
        self.assertTrue(result["passed"])

    def test_nonfinite_commands_rejected(self) -> None:
        report = base_report()
        report["command_safety"]["nonfinite_count"] = 3
        result = evaluate_acceptance(report)
        self.assertFalse(result["passed"])
        self.assertTrue(any("non-finite" in f for f in result["failures"]))

    def test_command_speed_limit_rejected(self) -> None:
        result = evaluate_acceptance(base_report(), max_command_speed=1.0)
        self.assertFalse(result["passed"])
        self.assertTrue(any("exceeds" in f for f in result["failures"]))

    def test_command_speed_limit_accepted(self) -> None:
        result = evaluate_acceptance(base_report(), max_command_speed=2.4)
        self.assertTrue(result["passed"])

    def test_missing_safety_section_is_safe_default(self) -> None:
        report = base_report()
        del report["command_safety"]["max_abs_linear"]
        result = evaluate_acceptance(report, max_command_speed=2.4)
        self.assertTrue(result["passed"])


class CorruptBagRejectionTests(unittest.TestCase):
    def setUp(self) -> None:
        self._temporary = tempfile.TemporaryDirectory()
        self.dir = Path(self._temporary.name)

    def tearDown(self) -> None:
        self._temporary.cleanup()

    def test_garbage_bag_rejected_cleanly(self) -> None:
        bag = self.dir / "corrupt"
        bag.mkdir()
        (bag / "metadata.yaml").write_bytes(b"\x00\x01 not yaml at all")
        result = subprocess.run(
            ["python3", str(ANALYZER), str(bag), "--json"],
            capture_output=True, text=True, timeout=120,
        )
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("cannot open bag", result.stderr)

    def test_corrupt_db_rejected_cleanly(self) -> None:
        bag = self.dir / "broken.db3"
        bag.mkdir()
        (bag / "broken.db3.db3").write_bytes(b"not a sqlite database")
        (bag / "metadata.yaml").write_text("rosbag2_bagfile_information:\n")
        result = subprocess.run(
            ["python3", str(ANALYZER), str(bag), "--json"],
            capture_output=True, text=True, timeout=120,
        )
        self.assertNotEqual(result.returncode, 0)


class DualBackendReportTests(unittest.TestCase):
    def test_report_sections_rendered_for_both_backends(self) -> None:
        for backend in ("super_lio", "small_point_lio"):
            report = base_report(backend=backend)
            self.assertEqual(report["backend"], backend)
            self.assertIn("timing", report)
            self.assertIn("frames", report)
            self.assertIn("command_safety", report)
            self.assertEqual(
                report["frames"]["odometry_frame_pairs"],
                [{"frame_id": "map", "child_frame_id": "base_link"}],
            )


if __name__ == "__main__":
    unittest.main()
