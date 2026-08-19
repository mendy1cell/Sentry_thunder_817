"""Single workspace-root resolution for every Sentry gate, contract, and test runner.

All smoke gates, contract validators, and unittest support modules under
``scripts/`` resolve their workspace paths through THIS module so the harness
keeps working when the packages relocate into one unified colcon workspace
(integration plan task 3) and can never silently source a stale sibling
install.

Resolution contract (first rule that applies wins; nothing ever falls back to
a sibling workspace):

  root       ``SENTRY_WS_ROOT`` environment variable, else the directory that
             contains ``scripts/`` (correct today and after relocation as long
             as ``scripts/`` moves with the workspace).
  install    per-script slot variable (e.g. ``SENTRY_MATRIX_INSTALL``), else
             ``SENTRY_WS_INSTALL``, else ``<root>/install``.  Every install
             tree must contain ``setup.bash``.
  launch     ``SENTRY_HERO_BRINGUP_LAUNCH_DIR`` directory, else the source
              tree ``<root>/navigation/hero2025_nav_bringup/launch``, else the
              installed share tree of the resolved install(s).
  contracts  ``SENTRY_CONTRACTS_DIR`` directory, else the source tree
              ``<root>/navigation/hero2025_nav_bringup/config/contracts``, else
              the installed share tree of the resolved install(s).

An explicitly set environment variable is validated strictly: a wrong value is
an error, never a silent fallback.  Every failure raises ``WorkspacePathError``
naming the exact missing path and the variable that overrides it; gate scripts
turn that into exit code 2 with the same diagnostic before any ROS process is
launched.
"""

from __future__ import annotations

import os
from collections.abc import Sequence
from pathlib import Path

ENV_WS_ROOT = "SENTRY_WS_ROOT"
ENV_WS_INSTALL = "SENTRY_WS_INSTALL"
ENV_BRINGUP_LAUNCH_DIR = "SENTRY_HERO_BRINGUP_LAUNCH_DIR"
ENV_CONTRACTS_DIR = "SENTRY_CONTRACTS_DIR"
ENV_PLAN_SOURCE_ROOT = "SENTRY_PLAN_SOURCE_ROOT"

BRINGUP_PACKAGE = "hero2025_nav_bringup"
_SOURCE_BRINGUP = ("navigation", BRINGUP_PACKAGE)

DEFAULT_ROOT = Path(__file__).resolve().parents[1]

ALL_OVERRIDE_VARS = (
    ENV_WS_ROOT,
    ENV_WS_INSTALL,
    ENV_BRINGUP_LAUNCH_DIR,
    ENV_CONTRACTS_DIR,
    ENV_PLAN_SOURCE_ROOT,
    "SENTRY_MATRIX_INSTALL",
    "SENTRY_LIO_INSTALL",
    "SENTRY_BRINGUP_INSTALL",
    "SENTRY_SUPER_LIO_INSTALL",
    "SENTRY_SMALL_POINT_LIO_INSTALL",
    "SENTRY_SHINJI_INSTALL",
)


class WorkspacePathError(Exception):
    """A resolved workspace path does not exist; the message names it."""


def repo_root() -> Path:
    """Workspace root: ``SENTRY_WS_ROOT`` (strict) or the scripts/ parent."""
    override = os.environ.get(ENV_WS_ROOT)
    if override:
        root = Path(override)
        if not root.is_dir():
            raise WorkspacePathError(
                f"{ENV_WS_ROOT}={override}: not a directory; set it to the "
                f"workspace root or unset it to use {DEFAULT_ROOT}"
            )
        return root
    return DEFAULT_ROOT


def install_root(slot_env: str | None = None) -> Path:
    """One validated install tree: slot variable, ``SENTRY_WS_INSTALL``, or ``<root>/install``."""
    slot_names = [
        name
        for name in (slot_env, ENV_WS_INSTALL)
        if name and os.environ.get(name)
    ]
    if slot_names:
        name = slot_names[0]
        install = Path(os.environ[name])
        _require_setup_bash(install, name)
        return install
    default = repo_root() / "install"
    _require_setup_bash(default, None)
    return default


def _require_setup_bash(install: Path, env_name: str | None) -> None:
    setup = install / "setup.bash"
    if setup.is_file():
        return
    if env_name is not None:
        raise WorkspacePathError(
            f"{env_name}={install}: install tree missing ({setup} not found); "
            f"unset {env_name} or point it at a built colcon install tree"
        )
    raise WorkspacePathError(
        f"workspace install tree missing: {setup} not found; build the "
        f"workspace or set {ENV_WS_INSTALL} (workspace root override: "
        f"{ENV_WS_ROOT})"
    )


def _bringup_candidates(relative: Sequence[str], installs: Sequence[Path]) -> list[Path]:
    """Source-tree and installed-share candidates for a bringup path."""
    candidates = [repo_root().joinpath(*_SOURCE_BRINGUP, *relative)]
    for install in installs:
        for layout in (
            install / BRINGUP_PACKAGE / "share" / BRINGUP_PACKAGE,
            install / "share" / BRINGUP_PACKAGE,
        ):
            candidates.append(layout.joinpath(*relative))
    return candidates


def _first_existing(
    candidates: Sequence[Path], what: str, env_name: str, hint: str
) -> Path:
    for candidate in candidates:
        if candidate.exists():
            return candidate
    tried = ", ".join(str(candidate) for candidate in candidates)
    raise WorkspacePathError(
        f"{what} not found; tried: {tried}; set {env_name} {hint} "
        f"(workspace root override: {ENV_WS_ROOT})"
    )


def bringup_launch_file(filename: str, installs: Sequence[Path] = ()) -> Path:
    """Path of a ``hero2025_nav_bringup`` launch file (see module docstring)."""
    override = os.environ.get(ENV_BRINGUP_LAUNCH_DIR)
    if override:
        path = Path(override) / filename
        if not path.is_file():
            raise WorkspacePathError(
                f"{ENV_BRINGUP_LAUNCH_DIR}={override}: {path} not found; set "
                f"{ENV_BRINGUP_LAUNCH_DIR} to the directory containing "
                f"{filename}"
            )
        return path
    return _first_existing(
        _bringup_candidates(("launch", filename), installs),
        f"launch file {filename}",
        ENV_BRINGUP_LAUNCH_DIR,
        "to the directory containing it",
    )


def contracts_dir(installs: Sequence[Path] = ()) -> Path:
    """Directory holding the runtime contract YAML set (localization, control, referee, launch_modes, sentry_bringup)."""
    override = os.environ.get(ENV_CONTRACTS_DIR)
    if override:
        path = Path(override)
        if not path.is_dir():
            raise WorkspacePathError(
                f"{ENV_CONTRACTS_DIR}={override}: contracts directory not "
                f"found; set {ENV_CONTRACTS_DIR} to the directory holding "
                "localization.yaml, control.yaml, launch_modes.yaml, "
                "sentry_bringup.yaml"
            )
        return path
    return _first_existing(
        _bringup_candidates(("config", "contracts"), installs),
        "contracts directory",
        ENV_CONTRACTS_DIR,
        "to the contracts directory",
    )
