from __future__ import annotations

import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path


VERIFICATION_DIR = Path(__file__).resolve().parents[1]
CHECKER = VERIFICATION_DIR / "check_nav_acceptance.py"
ANALYZER = VERIFICATION_DIR / "analyze_nav_bag.py"
VERIFY_REPLAY = VERIFICATION_DIR / "verify_replay.sh"
VERIFY_ACCEPTANCE = VERIFICATION_DIR / "verify_acceptance.sh"
DEFAULT_TOPICS = (
    "/localization/odometry",
    "/localization/cloud_registered",
    "/control/nav_cmd_vel",
)


def run_command(*args: str, env: dict[str, str] | None = None) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        args,
        capture_output=True,
        check=False,
        env=env,
        text=True,
        timeout=5,
    )


class CheckerCliTests(unittest.TestCase):
    def test_passes_when_all_required_topics_have_messages(self) -> None:
        # Given
        with tempfile.TemporaryDirectory() as temp_dir:
            report_path = Path(temp_dir) / "nav_analysis.json"
            report_path.write_text(
                json.dumps(
                    {
                        "bag_path": "synthetic",
                        "topic_counts": {topic: 1 for topic in DEFAULT_TOPICS},
                        "assessment": {"dynamic_run": False, "warnings": []},
                    }
                ),
                encoding="utf-8",
            )

            # When
            result = run_command(
                sys.executable,
                str(CHECKER),
                str(report_path),
                *(argument for topic in DEFAULT_TOPICS for argument in ("--require-topic", topic)),
            )

        # Then
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("Acceptance: PASS", result.stdout)

    def test_fails_when_required_topic_is_missing(self) -> None:
        # Given
        with tempfile.TemporaryDirectory() as temp_dir:
            report_path = Path(temp_dir) / "nav_analysis.json"
            report_path.write_text(
                '{"bag_path":"synthetic","topic_counts":{},"assessment":{}}',
                encoding="utf-8",
            )

            # When
            result = run_command(
                sys.executable,
                str(CHECKER),
                str(report_path),
                "--require-topic",
                DEFAULT_TOPICS[0],
            )

        # Then
        self.assertEqual(result.returncode, 1)
        self.assertIn(f"Required topic missing from report: {DEFAULT_TOPICS[0]}", result.stdout)

    def test_reports_malformed_json_without_traceback(self) -> None:
        # Given
        with tempfile.TemporaryDirectory() as temp_dir:
            report_path = Path(temp_dir) / "nav_analysis.json"
            report_path.write_text("{malformed", encoding="utf-8")

            # When
            result = run_command(sys.executable, str(CHECKER), str(report_path))

        # Then
        self.assertEqual(result.returncode, 2)
        self.assertIn("Invalid JSON report", result.stderr)
        self.assertNotIn("Traceback", result.stderr)

    def test_reports_missing_file_without_traceback(self) -> None:
        # Given
        report_path = Path("/tmp/task-2-report-that-does-not-exist.json")

        # When
        result = run_command(sys.executable, str(CHECKER), str(report_path))

        # Then
        self.assertEqual(result.returncode, 2)
        self.assertIn("Report does not exist", result.stderr)
        self.assertNotIn("Traceback", result.stderr)


class ToolCliTests(unittest.TestCase):
    def test_analyzer_help_documents_normalized_topic_defaults(self) -> None:
        # Given / When
        result = run_command(sys.executable, str(ANALYZER), "--help")

        # Then
        self.assertEqual(result.returncode, 0, result.stderr)
        for option, topic in zip(
            ("--odometry-topic", "--cloud-topic", "--control-topic"),
            DEFAULT_TOPICS,
            strict=True,
        ):
            self.assertIn(option, result.stdout)
            self.assertIn(topic, result.stdout)

    def test_acceptance_help_documents_configurable_contract(self) -> None:
        # Given / When
        result = run_command("bash", str(VERIFY_ACCEPTANCE), "--help")

        # Then
        self.assertEqual(result.returncode, 0, result.stderr)
        for option in ("--report-dir", "--odometry-topic", "--cloud-topic", "--control-topic"):
            self.assertIn(option, result.stdout)

    def test_replay_forwards_custom_topics_and_report_directory(self) -> None:
        # Given
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            bag_path = root / "bag"
            report_dir = root / "reports with spaces"
            fake_bin = root / "bin"
            capture_path = root / "arguments.txt"
            bag_path.mkdir()
            fake_bin.mkdir()
            fake_python = fake_bin / "python3"
            fake_python.write_text(
                "#!/usr/bin/env bash\n"
                "printf '%s\\n' \"$*\" >> \"$CAPTURE_PATH\"\n"
                "if [[ \" $* \" == *\" --json \"* ]]; then\n"
                "  printf '%s\\n' '{\"bag_path\":\"synthetic\",\"topic_counts\":{},\"assessment\":{}}'\n"
                "else\n"
                "  printf '%s\\n' 'synthetic report'\n"
                "fi\n",
                encoding="utf-8",
            )
            fake_python.chmod(0o755)
            env = os.environ.copy()
            env["PATH"] = f"{fake_bin}:{env['PATH']}"
            env["CAPTURE_PATH"] = str(capture_path)

            # When
            result = run_command(
                "bash",
                str(VERIFY_REPLAY),
                str(bag_path),
                "--report-dir",
                str(report_dir),
                "--odometry-topic",
                "/custom/odom",
                "--cloud-topic",
                "/custom/cloud",
                "--control-topic",
                "/custom/control",
                env=env,
            )

            # Then
            captured = capture_path.read_text(encoding="utf-8") if capture_path.exists() else ""
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertTrue((report_dir / "nav_analysis.json").is_file())
            self.assertIn("--odometry-topic /custom/odom", captured)
            self.assertIn("--cloud-topic /custom/cloud", captured)
            self.assertIn("--control-topic /custom/control", captured)

    def test_replay_rejects_malformed_json_before_publishing_reports(self) -> None:
        # Given
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            bag_path = root / "bag"
            report_dir = root / "report"
            fake_bin = root / "bin"
            bag_path.mkdir()
            report_dir.mkdir()
            fake_bin.mkdir()
            final_json = report_dir / "nav_analysis.json"
            final_json.write_text('{"accepted":true}', encoding="utf-8")
            fake_python = fake_bin / "python3"
            fake_python.write_text(
                "#!/usr/bin/env bash\n"
                "if [[ \"$1\" == \"-m\" && \"$2\" == \"json.tool\" ]]; then\n"
                f"  exec \"{sys.executable}\" \"$@\"\n"
                "fi\n"
                "if [[ \" $* \" == *\" --json \"* ]]; then\n"
                "  printf '%s\\n' '{malformed'\n"
                "else\n"
                "  printf '%s\\n' 'synthetic report'\n"
                "fi\n",
                encoding="utf-8",
            )
            fake_python.chmod(0o755)
            env = os.environ.copy()
            env["PATH"] = f"{fake_bin}:{env['PATH']}"

            # When
            result = run_command(
                "bash",
                str(VERIFY_REPLAY),
                str(bag_path),
                "--report-dir",
                str(report_dir),
                env=env,
            )

            # Then
            self.assertNotEqual(result.returncode, 0)
            self.assertFalse(final_json.exists())
            self.assertFalse((report_dir / "nav_analysis.txt").exists())
            self.assertNotIn("Replay verification artifacts:", result.stdout)

    def test_missing_bag_removes_stale_machine_report(self) -> None:
        # Given
        with tempfile.TemporaryDirectory() as temp_dir:
            report_dir = Path(temp_dir) / "report"
            report_dir.mkdir()
            stale_report = report_dir / "nav_analysis.json"
            stale_report.write_text('{"accepted":true}', encoding="utf-8")

            # When
            result = run_command(
                "bash",
                str(VERIFY_ACCEPTANCE),
                "/tmp/task-2-bag-that-does-not-exist",
                "--report-dir",
                str(report_dir),
            )

            # Then
            self.assertNotEqual(result.returncode, 0)
            self.assertFalse(stale_report.exists())
            self.assertNotIn("Acceptance: PASS", result.stdout)


if __name__ == "__main__":
    unittest.main()
