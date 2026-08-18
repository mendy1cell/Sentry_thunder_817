"""Workspace-root resolution contract for the shared path mechanism.

Proves ``scripts/ws_paths.py`` itself:

* defaults resolve the standing tree (root, install, launch, contracts);
* explicitly set overrides are validated strictly — a wrong value is an
  error naming the missing path and the env var, never a silent fallback
  to a sibling workspace.

Subprocess-level fail-fast behavior of the gate scripts is covered by
``test_gate_fail_fast.py``.
"""

from __future__ import annotations

import os
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from scripts.ws_paths import (
    ALL_OVERRIDE_VARS,
    DEFAULT_ROOT,
    ENV_BRINGUP_LAUNCH_DIR,
    ENV_CONTRACTS_DIR,
    ENV_WS_INSTALL,
    ENV_WS_ROOT,
    WorkspacePathError,
    bringup_launch_file,
    contracts_dir,
    install_root,
    repo_root,
)

INVALID_ROOT = "/nonexistent/sentry/ws"
INVALID_INSTALL = "/nonexistent/sentry/install"
INVALID_DIR = "/nonexistent/sentry/launch-dir"


def scrubbed_environment(**overrides: str) -> dict[str, str]:
    environment = dict(os.environ)
    for name in ALL_OVERRIDE_VARS:
        environment.pop(name, None)
    environment.update(overrides)
    return environment


class WorkspaceRootTests(unittest.TestCase):
    def test_root_defaults_to_scripts_parent(self) -> None:
        with mock.patch.dict(os.environ, scrubbed_environment(), clear=True):
            self.assertEqual(repo_root(), DEFAULT_ROOT)

    def test_root_env_override_accepted(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            with mock.patch.dict(
                os.environ, scrubbed_environment(**{ENV_WS_ROOT: directory}), clear=True
            ):
                self.assertEqual(repo_root(), Path(directory))

    def test_root_env_override_missing_dir_rejected(self) -> None:
        with mock.patch.dict(
            os.environ, scrubbed_environment(**{ENV_WS_ROOT: INVALID_ROOT}), clear=True
        ):
            with self.assertRaises(WorkspacePathError) as raised:
                repo_root()
            message = str(raised.exception)
            self.assertIn(ENV_WS_ROOT, message)
            self.assertIn(INVALID_ROOT, message)


class InstallRootTests(unittest.TestCase):
    def test_default_is_root_install(self) -> None:
        with mock.patch.dict(os.environ, scrubbed_environment(), clear=True):
            self.assertEqual(install_root(), DEFAULT_ROOT / "install")

    def test_slot_override_accepted_when_setup_bash_exists(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            Path(directory, "setup.bash").touch()
            with mock.patch.dict(
                os.environ,
                scrubbed_environment(
                    **{"SENTRY_SHINJI_INSTALL": directory, ENV_WS_INSTALL: INVALID_INSTALL}
                ),
                clear=True,
            ):
                self.assertEqual(install_root("SENTRY_SHINJI_INSTALL"), Path(directory))

    def test_slot_override_missing_install_rejected(self) -> None:
        with mock.patch.dict(
            os.environ,
            scrubbed_environment(**{"SENTRY_SHINJI_INSTALL": INVALID_INSTALL}),
            clear=True,
        ):
            with self.assertRaises(WorkspacePathError) as raised:
                install_root("SENTRY_SHINJI_INSTALL")
            message = str(raised.exception)
            self.assertIn("SENTRY_SHINJI_INSTALL", message)
            self.assertIn(INVALID_INSTALL, message)
            self.assertIn("setup.bash", message)

    def test_ws_install_missing_install_rejected(self) -> None:
        with mock.patch.dict(
            os.environ, scrubbed_environment(**{ENV_WS_INSTALL: INVALID_INSTALL}), clear=True
        ):
            with self.assertRaises(WorkspacePathError) as raised:
                install_root()
            self.assertIn(ENV_WS_INSTALL, str(raised.exception))
            self.assertIn(INVALID_INSTALL, str(raised.exception))

    def test_missing_default_install_rejected_with_override_hint(self) -> None:
        with tempfile.TemporaryDirectory() as empty_root:
            with mock.patch.dict(os.environ, scrubbed_environment(), clear=True):
                with mock.patch("scripts.ws_paths.repo_root", return_value=Path(empty_root)):
                    with self.assertRaises(WorkspacePathError) as raised:
                        install_root()
                    message = str(raised.exception)
                    self.assertIn(ENV_WS_INSTALL, message)
                    self.assertIn(str(Path(empty_root, "install", "setup.bash")), message)


class BringupLaunchFileTests(unittest.TestCase):
    def test_prefers_source_tree_when_present(self) -> None:
        with mock.patch.dict(os.environ, scrubbed_environment(), clear=True):
            resolved = bringup_launch_file("modes_launch.py")
            self.assertEqual(
                resolved,
                DEFAULT_ROOT
                / "navigation"
                / "hero2025_nav_bringup"
                / "launch"
                / "modes_launch.py",
            )

    def test_env_dir_is_strict_no_silent_fallback(self) -> None:
        with tempfile.TemporaryDirectory() as empty_dir:
            with mock.patch.dict(
                os.environ,
                scrubbed_environment(**{ENV_BRINGUP_LAUNCH_DIR: empty_dir}),
                clear=True,
            ):
                with self.assertRaises(WorkspacePathError) as raised:
                    bringup_launch_file("modes_launch.py")
                message = str(raised.exception)
                self.assertIn(ENV_BRINGUP_LAUNCH_DIR, message)
                self.assertIn(str(Path(empty_dir, "modes_launch.py")), message)

    def test_not_found_lists_candidates_and_override(self) -> None:
        with mock.patch.dict(os.environ, scrubbed_environment(), clear=True):
            with self.assertRaises(WorkspacePathError) as raised:
                bringup_launch_file("definitely_not_a_launch_file.py")
            message = str(raised.exception)
            self.assertIn(ENV_BRINGUP_LAUNCH_DIR, message)
            self.assertIn("hero2025_nav_bringup", message)

    def test_install_share_fallback_when_source_absent(self) -> None:
        with tempfile.TemporaryDirectory() as empty_root, tempfile.TemporaryDirectory() as install:
            share = Path(
                install,
                "hero2025_nav_bringup",
                "share",
                "hero2025_nav_bringup",
                "launch",
                "modes_launch.py",
            )
            share.parent.mkdir(parents=True)
            share.touch()
            with mock.patch.dict(os.environ, scrubbed_environment(), clear=True):
                with mock.patch("scripts.ws_paths.repo_root", return_value=Path(empty_root)):
                    self.assertEqual(
                        bringup_launch_file("modes_launch.py", [Path(install)]), share
                    )


class ContractsDirTests(unittest.TestCase):
    def test_prefers_source_tree_when_present(self) -> None:
        with mock.patch.dict(os.environ, scrubbed_environment(), clear=True):
            self.assertEqual(
                contracts_dir(),
                DEFAULT_ROOT
                / "navigation"
                / "hero2025_nav_bringup"
                / "config"
                / "contracts",
            )

    def test_env_dir_is_strict_no_silent_fallback(self) -> None:
        with mock.patch.dict(
            os.environ,
            scrubbed_environment(**{ENV_CONTRACTS_DIR: INVALID_DIR}),
            clear=True,
        ):
            with self.assertRaises(WorkspacePathError) as raised:
                contracts_dir()
            message = str(raised.exception)
            self.assertIn(ENV_CONTRACTS_DIR, message)
            self.assertIn(INVALID_DIR, message)

    def test_not_found_names_override_and_root(self) -> None:
        with tempfile.TemporaryDirectory() as empty_root:
            with mock.patch.dict(os.environ, scrubbed_environment(), clear=True):
                with mock.patch("scripts.ws_paths.repo_root", return_value=Path(empty_root)):
                    with self.assertRaises(WorkspacePathError) as raised:
                        contracts_dir()
                    message = str(raised.exception)
                    self.assertIn(ENV_CONTRACTS_DIR, message)
                    self.assertIn(ENV_WS_ROOT, message)


if __name__ == "__main__":
    unittest.main()
