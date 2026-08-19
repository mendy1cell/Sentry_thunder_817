"""Fail-fast contract for gate scripts on invalid workspace paths.

Every smoke gate and contract runner must reject an invalid workspace
root / install / launch / contracts override BEFORE launching any ROS
process: nonzero exit, an explicit diagnostic naming the missing path and
the env var that overrides it, and no opaque traceback. Before the
workspace-relative refactor these probes either ran the full ROS graph
against a stale path (timeout) or failed with opaque errors.
"""

from __future__ import annotations

import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from scripts.ws_paths import (
    ALL_OVERRIDE_VARS,
    ENV_BRINGUP_LAUNCH_DIR,
    ENV_CONTRACTS_DIR,
    ENV_WS_ROOT,
)
from scripts.tests.test_ws_path_resolution import scrubbed_environment

SCRIPTS_DIR = Path(__file__).resolve().parents[1]

SMOKE_SCRIPTS = (
    "smoke_super_lio_backend.py",
    "smoke_small_point_lio.py",
    "smoke_lio_selector.py",
    "smoke_shinji.py",
    "smoke_modes.py",
    "smoke_relocalization.py",
    "smoke_sentry_bringup.py",
)

INVALID_ROOT = "/nonexistent/sentry/ws"
INVALID_INSTALL = "/nonexistent/sentry/install"
INVALID_DIR = "/nonexistent/sentry/launch-dir"


class GateFailFastTests(unittest.TestCase):
    def run_gate(
        self, script: str, overrides: dict[str, str], timeout: float = 30.0
    ) -> tuple[int, str]:
        process = subprocess.Popen(
            [sys.executable, str(SCRIPTS_DIR / script)],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            env=scrubbed_environment(**overrides),
            start_new_session=True,
        )
        try:
            output, _ = process.communicate(timeout=timeout)
        except subprocess.TimeoutExpired:
            os.killpg(os.getpgid(process.pid), 9)
            output, _ = process.communicate()
            self.fail(
                f"{script} did not fail fast on an invalid workspace path "
                f"(killed after {timeout}s; output tail: {output[-300:]!r})"
            )
        return process.returncode, output

    def assert_rejected(self, script: str, overrides: dict[str, str]) -> None:
        code, output = self.run_gate(script, overrides)
        self.assertNotEqual(code, 0, f"{script}: expected nonzero exit, got 0")
        self.assertNotIn("Traceback", output, f"{script}: opaque crash instead of diagnostic")
        for needle in overrides:
            self.assertIn(needle, output, f"{script}: diagnostic must name {needle}")
        for value in overrides.values():
            self.assertIn(value, output, f"{script}: diagnostic must name {value}")

    def test_every_gate_rejects_invalid_ws_root(self) -> None:
        for script in (*SMOKE_SCRIPTS, "validate_runtime_contracts.py",
                       "runtime_contract_validation.py", "audit_plan_evidence.py"):
            with self.subTest(script=script):
                self.assert_rejected(script, {ENV_WS_ROOT: INVALID_ROOT})

    def test_matrix_install_probes_rejected(self) -> None:
        for script in ("smoke_modes.py", "smoke_relocalization.py", "smoke_sentry_bringup.py"):
            with self.subTest(script=script):
                self.assert_rejected(
                    script, {"SENTRY_MATRIX_INSTALL": INVALID_INSTALL}
                )

    def test_lio_install_probes_rejected(self) -> None:
        for script in ("smoke_super_lio_backend.py", "smoke_small_point_lio.py"):
            with self.subTest(script=script):
                self.assert_rejected(script, {"SENTRY_LIO_INSTALL": INVALID_INSTALL})

    def test_selector_install_probes_rejected(self) -> None:
        self.assert_rejected(
            "smoke_lio_selector.py", {"SENTRY_SUPER_LIO_INSTALL": INVALID_INSTALL}
        )
        self.assert_rejected(
            "smoke_lio_selector.py", {"SENTRY_SMALL_POINT_LIO_INSTALL": INVALID_INSTALL}
        )

    def test_shinji_install_probe_rejected(self) -> None:
        self.assert_rejected("smoke_shinji.py", {"SENTRY_SHINJI_INSTALL": INVALID_INSTALL})

    def test_launch_dir_probes_rejected(self) -> None:
        for script in ("smoke_modes.py", "smoke_lio_selector.py", "smoke_relocalization.py", "smoke_sentry_bringup.py"):
            with self.subTest(script=script):
                self.assert_rejected(script, {ENV_BRINGUP_LAUNCH_DIR: INVALID_DIR})

    def test_contracts_dir_probe_rejected(self) -> None:
        self.assert_rejected(
            "validate_runtime_contracts.py", {ENV_CONTRACTS_DIR: INVALID_DIR}
        )


class GateDefaultResolutionTests(unittest.TestCase):
    """Documented no-argument invocations resolve the workspace from any CWD."""

    def test_validate_runtime_contracts_defaults_green_from_foreign_cwd(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            result = subprocess.run(
                [sys.executable, str(SCRIPTS_DIR / "validate_runtime_contracts.py")],
                capture_output=True,
                text=True,
                timeout=60,
                cwd=directory,
                env=scrubbed_environment(),
            )
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            self.assertIn("PASS", result.stdout + result.stderr)

    def test_runtime_contract_validation_gate_is_real(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            result = subprocess.run(
                [sys.executable, str(SCRIPTS_DIR / "runtime_contract_validation.py")],
                capture_output=True,
                text=True,
                timeout=60,
                cwd=directory,
                env=scrubbed_environment(),
            )
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            self.assertIn("PASS", result.stdout + result.stderr)


if __name__ == "__main__":
    unittest.main()
