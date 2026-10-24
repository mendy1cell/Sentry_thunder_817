#!/usr/bin/env python3
"""Validate the small_gicp_relocalization import against its hash manifest."""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import sys
from pathlib import Path
from typing import Final

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from scripts.ws_paths import repo_root

REPO_ROOT: Final = repo_root()
IMPORT_ROOT: Final = REPO_ROOT / "navigation" / "relocalization" / "small_gicp_relocalization"
MANIFEST_PATH: Final = IMPORT_ROOT / "import_manifest.json"
LIVE_ENV: Final = "SENTRY27_VERIFY_ROBOT_SOURCES"
SOURCE_COMMIT: Final = "f7997ba6f686869810d1fec0e13cf92ede226f88"
SOURCE_TREE: Final = Path(
    "/home/ben/VSG/sentry_526night (superlio)/rm_navigation_526/src/rm_localization/small_gicp_relocalization"
)
MANAGED_FILES: Final = ("import_manifest.json", "SOURCE.md", "README.md")


class ImportErrorReport(Exception):
    def __init__(self, detail: str) -> None:
        super().__init__(detail)
        self.detail = detail


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def load_manifest() -> dict:
    try:
        with MANIFEST_PATH.open(encoding="utf-8") as stream:
            manifest = json.load(stream)
    except (OSError, json.JSONDecodeError) as error:
        raise ImportErrorReport(f"manifest unreadable: {error}") from error
    if manifest.get("authoritative_commit") != SOURCE_COMMIT:
        raise ImportErrorReport("authoritative commit mismatch")
    return manifest


def errors(manifest: dict, root: Path = IMPORT_ROOT) -> list[str]:
    problems: list[str] = []
    expected = {entry["path"]: entry["sha256"] for entry in manifest["files"]}
    adaptation = manifest.get("adaptation", {}) or {}
    actual: dict[str, str] = {}
    for path in sorted(root.rglob("*")):
        if not path.is_file() or "__pycache__" in path.parts:
            continue
        relative = path.relative_to(root).as_posix()
        if relative in MANAGED_FILES:
            continue
        actual[relative] = sha256(path)
    for name, digest in sorted(expected.items()):
        if name not in actual:
            problems.append(f"missing from tree: {name}")
        elif actual[name] != digest and name not in adaptation:
            problems.append(f"digest mismatch: {name}")
    for name, digest in sorted(adaptation.items()):
        if name not in actual:
            problems.append(f"adapted file missing: {name}")
        elif actual[name] != digest:
            problems.append(f"adaptation digest mismatch: {name}")
    for name in sorted(set(actual) - set(expected) - set(adaptation)):
        problems.append(f"not in manifest: {name}")
    return problems


def live_errors(manifest: dict) -> list[str]:
    problems: list[str] = []
    adaptation = set(manifest.get("adaptation", {}))
    for entry in manifest["files"]:
        name = entry["path"]
        if name in adaptation:
            continue
        source = SOURCE_TREE / name
        if not source.is_file():
            problems.append(f"live source missing: {source}")
        elif sha256(source) != entry["sha256"]:
            problems.append(f"live source digest mismatch: {source}")
    return problems


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Validate small_gicp_relocalization import"
    )
    parser.add_argument("--live", action="store_true")
    args = parser.parse_args()
    try:
        manifest = load_manifest()
        problems = errors(manifest)
        if args.live or os.environ.get(LIVE_ENV) == "1":
            problems.extend(live_errors(manifest))
    except ImportErrorReport as error:
        print(f"relocalization import validation: FAIL: {error.detail}",
              file=sys.stderr)
        return 1
    if problems:
        for problem in problems:
            print(f"relocalization import validation: FAIL: {problem}",
                  file=sys.stderr)
        return 1
    print("relocalization import validation: PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
