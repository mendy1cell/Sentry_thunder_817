"""Contract tests for the deployment smoke and rollback documentation."""

from __future__ import annotations

import unittest

from scripts.ws_paths import repo_root

REPO = repo_root()
DEPLOY = REPO / "docs" / "deployment"


class DeploymentDocsContractTests(unittest.TestCase):
    def setUp(self) -> None:
        self.bringup = (DEPLOY / "sentry27-bringup.md").read_text()
        self.rollback = (DEPLOY / "rollback.md").read_text()

    def test_bringup_document_marks_blocked(self) -> None:
        self.assertIn("BLOCKED", self.bringup)
        self.assertIn("configured: false", self.bringup)

    def test_bringup_document_lists_exact_unresolved_set(self) -> None:
        for item in (
            "firmware.version",
            "serial.stable_symlink",
            "serial.data_bits",
            "chassis.watchdog_timeout",
            "time_sync.method",
            "time_sync.status",
            "cameras[0].serial_number",
        ):
            self.assertIn(item, self.bringup)

    def test_bringup_document_has_bounded_smoke_procedure(self) -> None:
        for step in (
            "wheels unloaded",
            "watchdog",
            "explicit stop",
            "one backend at a time",
            "final zero",
            "60 s max",
        ):
            self.assertIn(step, self.bringup)

    def test_rollback_document_has_reverse_revert_order(self) -> None:
        self.assertIn("reverse dependency order", self.rollback)
        self.assertIn("d96408c", self.rollback)
        self.assertIn("mode:=disabled", self.rollback)

    def test_rollback_document_names_safety_invariants(self) -> None:
        self.assertIn("sole MCU writer", self.rollback)
        self.assertIn("`/control/chassis_cmd_vel` publisher", self.rollback)
        self.assertIn("exact positive zero", self.rollback)

    def test_rollback_document_forbids_history_rewrite(self) -> None:
        self.assertIn("Never force-push", self.rollback)
        self.assertIn("read-only `origin`", self.rollback)

    def test_relocalization_document_covers_supported_paths(self) -> None:
        doc = (DEPLOY / "relocalization.md").read_text()
        for needle in ("small_gicp", "none", "prior_map", "/initialpose",
                       "Scan Context", "temporarily unavailable", "fail"):
            self.assertIn(needle, doc)
        self.assertIn("self_map:=true", doc)
        for removed in ("shinji", "relocalization:=auto", "supervisor"):
            self.assertNotIn(removed, doc.lower())


if __name__ == "__main__":
    unittest.main()
