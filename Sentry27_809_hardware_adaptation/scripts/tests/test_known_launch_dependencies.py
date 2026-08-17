"""Task 21 contract test: every missing HERO bringup launch include is recorded.

``bringup_launch.py`` includes ``slam_launch.py`` and ``localization_launch.py``
from the package launch directory, but neither file exists in this worktree.
Until Task 16 replaces the localization chain, the absent files are a known
defect that must stay explicitly recorded in
``planning/hero2025_nav_bringup/config/known_launch_dependencies.json`` so a
silently re-introduced dangling include cannot slip through, and so the record
cannot go stale (claiming a missing file that now exists).

The test parses ``bringup_launch.py`` with the stdlib ``ast`` module (no ROS,
no launch execution), discovers referenced ``*.launch.py`` literals
structurally from ``os.path.join(<launch_dir>, ...)`` calls, and requires the
set of missing files to match the recorded known-missing set exactly.

Standard-library only: no ROS, no colcon, no third-party imports.
"""

from __future__ import annotations

import ast
import json
import unittest
from pathlib import Path
from typing import TypedDict

# scripts/tests/test_known_launch_dependencies.py -> repo root
_REPO_ROOT = Path(__file__).resolve().parents[2]
_BRINGUP_LAUNCH = (
    _REPO_ROOT
    / "planning"
    / "hero2025_nav_bringup"
    / "launch"
    / "bringup_launch.py"
)
_LAUNCH_DIR = _BRINGUP_LAUNCH.parent
_RECORD = (
    _REPO_ROOT
    / "planning"
    / "hero2025_nav_bringup"
    / "config"
    / "known_launch_dependencies.json"
)

_SCHEMA_VERSION = 1
_EXPECTED_STATUS = "known_missing"
_EXPECTED_OWNER = "Task 16"


class _RecordEntry(TypedDict):
    path: str
    status: str
    owner: str
    rationale: str
    removal_criterion: str


class _Record(TypedDict):
    schema_version: int
    known_missing: list[_RecordEntry]


def _launch_dir_variable(tree: ast.AST) -> str | None:
    """Name assigned ``os.path.join(<dir>, "launch")`` inside the module."""
    for node in ast.walk(tree):
        if not isinstance(node, ast.Assign) or len(node.targets) != 1:
            continue
        target, value = node.targets[0], node.value
        if not isinstance(target, ast.Name) or not isinstance(value, ast.Call):
            continue
        func = value.func
        if not isinstance(func, ast.Attribute) or func.attr != "join":
            continue
        if (
            len(value.args) == 2
            and isinstance(value.args[1], ast.Constant)
            and value.args[1].value == "launch"
        ):
            return target.id
    return None


def _referenced_launch_files(bringup_path: Path) -> set[str]:
    """Basenames of ``*.launch.py`` literals joined onto the launch dir."""
    tree = ast.parse(bringup_path.read_text(encoding="utf-8"), filename=str(bringup_path))
    launch_dir_var = _launch_dir_variable(tree)
    if launch_dir_var is None:
        raise AssertionError(
            f"{bringup_path.name} must assign a launch directory via "
            "os.path.join(<dir>, 'launch')"
        )
    referenced: set[str] = set()
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call) or not isinstance(node.func, ast.Attribute):
            continue
        if node.func.attr != "join" or len(node.args) != 2:
            continue
        base, name = node.args
        if (
            isinstance(base, ast.Name)
            and base.id == launch_dir_var
            and isinstance(name, ast.Constant)
            and isinstance(name.value, str)
            and name.value.endswith("_launch.py")
        ):
            referenced.add(name.value)
    return referenced


def _load_record(record_path: Path) -> _Record:
    """Parse the known-defect record; malformed JSON raises JSONDecodeError."""
    with record_path.open(encoding="utf-8") as handle:
        return json.load(handle)


def _record_entries(record: _Record) -> list[_RecordEntry]:
    return record["known_missing"]


def _expected_path(basename: str) -> str:
    """Repo-relative path of a launch file under the bringup launch dir."""
    return (_LAUNCH_DIR / basename).relative_to(_REPO_ROOT).as_posix()


class KnownLaunchDependenciesTests(unittest.TestCase):
    """Every missing bringup launch include must be recorded for Task 16."""

    def test_bringup_launch_parses_as_python_syntax(self) -> None:
        # Given / When: the source parses under the stdlib ast module
        # Then: no SyntaxError; the structural discovery below is meaningful
        _referenced_launch_files(_BRINGUP_LAUNCH)

    def test_referenced_launch_files_are_actually_missing(self) -> None:
        referenced = _referenced_launch_files(_BRINGUP_LAUNCH)
        self.assertGreaterEqual(
            len(referenced),
            3,
            "bringup must reference at least the slam, localization, and "
            f"navigation launch files; discovered {sorted(referenced)}",
        )
        for basename in referenced:
            if basename in ("slam_launch.py", "localization_launch.py"):
                self.assertFalse(
                    (_LAUNCH_DIR / basename).is_file(),
                    f"{basename} is recorded as missing but the file exists",
                )

    def test_record_json_is_well_formed(self) -> None:
        # Given: the record file exists and is valid JSON
        # When / Then: parsing succeeds and exposes the expected schema
        record = _load_record(_RECORD)
        self.assertEqual(record["schema_version"], _SCHEMA_VERSION)

    def test_every_missing_include_is_recorded_with_owner(self) -> None:
        # Given: the AST-discovered set of referenced launch files
        referenced = _referenced_launch_files(_BRINGUP_LAUNCH)
        missing = sorted(
            basename
            for basename in referenced
            if not (_LAUNCH_DIR / basename).is_file()
        )
        record = _load_record(_RECORD)
        recorded = {entry["path"] for entry in _record_entries(record)}

        # Then: each missing include has an exact-path record entry
        for basename in missing:
            expected = _expected_path(basename)
            self.assertIn(
                expected,
                recorded,
                f"unrecorded missing launch include: {expected}",
            )
            entries = [
                entry for entry in _record_entries(record) if entry["path"] == expected
            ]
            self.assertEqual(len(entries), 1, f"duplicate record entries for {expected}")
            entry = entries[0]
            self.assertEqual(entry["status"], _EXPECTED_STATUS, expected)
            self.assertEqual(entry["owner"], _EXPECTED_OWNER, expected)
            self.assertTrue(entry["rationale"].strip(), f"missing rationale for {expected}")
            self.assertTrue(
                entry["removal_criterion"].strip(),
                f"missing removal criterion for {expected}",
            )

    def test_no_unrecorded_missing_include(self) -> None:
        # Given: missing files from AST discovery and the record
        referenced = _referenced_launch_files(_BRINGUP_LAUNCH)
        missing = sorted(
            basename
            for basename in referenced
            if not (_LAUNCH_DIR / basename).is_file()
        )
        record = _load_record(_RECORD)
        recorded = {entry["path"] for entry in _record_entries(record)}
        expected_missing = {_expected_path(basename) for basename in missing}

        # Then: the recorded missing set equals the discovered missing set
        unrecorded = expected_missing - recorded
        self.assertFalse(
            unrecorded,
            f"unrecorded missing launch include: {sorted(unrecorded)}",
        )

    def test_no_stale_record_entry(self) -> None:
        # Given: record entries claiming a file is missing
        record = _load_record(_RECORD)
        for entry in _record_entries(record):
            if entry["status"] != _EXPECTED_STATUS:
                continue
            path = _REPO_ROOT / entry["path"]
            # Then: the claimed missing file must not exist (stale record)
            self.assertFalse(
                path.is_file(),
                f"stale record: {entry['path']} is recorded as known_missing "
                "but the file exists",
            )

    def test_no_record_entry_for_unreferenced_file(self) -> None:
        # Given: the AST-discovered set of referenced launch files
        referenced = _referenced_launch_files(_BRINGUP_LAUNCH)
        record = _load_record(_RECORD)
        # Then: every recorded known_missing entry is actually referenced
        # (guards against a vacuous discovery silently passing)
        for entry in _record_entries(record):
            if entry["status"] != _EXPECTED_STATUS:
                continue
            basename = Path(entry["path"]).name
            self.assertIn(
                basename,
                referenced,
                f"record entry {entry['path']} is not referenced by "
                f"{_BRINGUP_LAUNCH.name}",
            )

    def test_record_has_no_duplicate_entries(self) -> None:
        # Given: the record entries
        record = _load_record(_RECORD)
        paths = [entry["path"] for entry in _record_entries(record)]
        # Then: every path appears exactly once
        self.assertEqual(
            len(paths),
            len(set(paths)),
            f"duplicate record paths: {sorted(p for p in paths if paths.count(p) > 1)}",
        )


if __name__ == "__main__":
    unittest.main()
