"""Contract test: every launch include joined inside the bringup launch dir exists.

Every ``*.py`` launch file under ``navigation/hero2025_nav_bringup/launch/`` is
parsed with the stdlib ``ast`` module (no ROS, no launch execution). The scan
discovers ``<name>_launch.py`` / ``<name>.launch.py`` literals used as
arguments of ``os.path.join``-style ``.join(...)`` calls — the structural
pattern a same-package include uses (``os.path.join(bringup_pkg, 'launch',
'navigation_launch.py')``). Cross-package includes built with
``PathJoinSubstitution([FindPackageShare(...), ...])`` are intentionally out of
scope: their files live in other packages and are resolved by the launcher.

Any discovered include whose file is absent from the launch directory is a
dangling reference and must be recorded in
``navigation/hero2025_nav_bringup/config/known_launch_dependencies.json`` so a
silently re-introduced dangling include cannot slip through, and so the record
cannot go stale (claiming a missing file that now exists). The legacy
top-level entry that owned the original known-missing set (slam/localization
includes) was deleted in nav-stack-repair task 18; the record is now empty and
must stay exactly equal to the discovered missing set.

Standard-library only: no ROS, no colcon, no third-party imports.
"""

from __future__ import annotations

import ast
import json
import unittest
from pathlib import Path
from typing import TypedDict

from scripts.ws_paths import repo_root

_REPO_ROOT = repo_root()
_LAUNCH_DIR = (
    _REPO_ROOT / "navigation" / "hero2025_nav_bringup" / "launch"
)
_RECORD = (
    _REPO_ROOT
    / "navigation"
    / "hero2025_nav_bringup"
    / "config"
    / "known_launch_dependencies.json"
)

_SCHEMA_VERSION = 1
_EXPECTED_STATUS = "known_missing"


class _RecordEntry(TypedDict):
    path: str
    status: str
    owner: str
    rationale: str
    removal_criterion: str


class _Record(TypedDict):
    schema_version: int
    known_missing: list[_RecordEntry]


def _launch_sources() -> list[Path]:
    """Every python launch file in the bringup launch directory."""
    return sorted(path for path in _LAUNCH_DIR.glob("*.py") if path.is_file())


def _is_same_package_join(node: ast.Call) -> bool:
    """True when the join's base resolves inside the bringup package.

    ``os.path.join(bringup_pkg, 'launch', '<file>')`` (plain variable base)
    resolves inside the bringup package, so the file must exist in the local
    launch directory. ``os.path.join(get_package_share_directory('<other>'),
    'launch', '<file>')`` resolves inside ``<other>`` and is out of scope.
    """
    base = node.args[0] if node.args else None
    if isinstance(base, ast.Name):
        return True
    if (
        isinstance(base, ast.Call)
        and isinstance(base.func, ast.Name)
        and base.func.id == "get_package_share_directory"
    ):
        package = base.args[0] if base.args else None
        if isinstance(package, ast.Constant) and isinstance(package.value, str):
            return package.value == "hero2025_nav_bringup"
        return True  # non-literal package: cannot tell, keep in scope
    return False


def _referenced_launch_files(source: Path) -> set[str]:
    """Basenames of ``*launch.py`` literals inside ``.join(...)`` calls.

    Restricted to ``ast.Attribute`` calls named ``join`` (the ``os.path.join``
    shape) whose base resolves inside the bringup package.
    ``PathJoinSubstitution([...])`` is an ``ast.Name`` call and is skipped:
    those includes point at other packages.
    """
    tree = ast.parse(source.read_text(encoding="utf-8"), filename=str(source))
    referenced: set[str] = set()
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call) or not isinstance(node.func, ast.Attribute):
            continue
        if node.func.attr != "join" or not _is_same_package_join(node):
            continue
        for argument in node.args:
            if (
                isinstance(argument, ast.Constant)
                and isinstance(argument.value, str)
                and (argument.value.endswith("_launch.py") or argument.value.endswith(".launch.py"))
            ):
                referenced.add(argument.value)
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
    """Every dangling bringup launch include must be recorded."""

    def test_every_launch_source_parses_as_python_syntax(self) -> None:
        # Given / When: each launch file parses under the stdlib ast module
        # Then: no SyntaxError; the structural discovery below is meaningful
        sources = _launch_sources()
        self.assertGreater(len(sources), 0, "launch directory unexpectedly empty")
        for source in sources:
            _referenced_launch_files(source)

    def test_record_json_is_well_formed(self) -> None:
        # Given: the record file exists and is valid JSON
        # When / Then: parsing succeeds and exposes the expected schema
        record = _load_record(_RECORD)
        self.assertEqual(record["schema_version"], _SCHEMA_VERSION)

    def test_every_missing_include_is_recorded(self) -> None:
        # Given: the AST-discovered set of referenced launch files
        missing: set[str] = set()
        for source in _launch_sources():
            for basename in _referenced_launch_files(source):
                if not (_LAUNCH_DIR / basename).is_file():
                    missing.add(basename)
        record = _load_record(_RECORD)
        recorded = {entry["path"] for entry in _record_entries(record)}

        # Then: each missing include has an exact-path record entry
        for basename in sorted(missing):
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
            self.assertTrue(entry["rationale"].strip(), f"missing rationale for {expected}")
            self.assertTrue(
                entry["removal_criterion"].strip(),
                f"missing removal criterion for {expected}",
            )

    def test_no_unrecorded_missing_include(self) -> None:
        # Given: missing files from AST discovery and the record
        missing: set[str] = set()
        for source in _launch_sources():
            for basename in _referenced_launch_files(source):
                if not (_LAUNCH_DIR / basename).is_file():
                    missing.add(basename)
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
        referenced: set[str] = set()
        for source in _launch_sources():
            referenced |= _referenced_launch_files(source)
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
                f"record entry {entry['path']} is not referenced by any "
                "launch file in the bringup launch directory",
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
