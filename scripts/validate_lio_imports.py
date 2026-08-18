#!/usr/bin/env python3
"""Validate the Super-LIO source import against its pinned hash manifest.

Portable validation verifies every committed file matches the manifest and
that no excluded artifact is present. Live validation additionally re-hashes
the authoritative source trees when SENTRY27_VERIFY_ROBOT_SOURCES=1.
"""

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
IMPORT_ROOT: Final = REPO_ROOT / "navigation" / "super_lio"
MANIFEST_PATH: Final = IMPORT_ROOT / "import_manifest.json"
LIVE_ENV: Final = "SENTRY27_VERIFY_ROBOT_SOURCES"
AUTHORITATIVE_COMMIT: Final = "f7997ba6f686869810d1fec0e13cf92ede226f88"
EXCLUDED_SUFFIXES: Final = (".bag", ".bag.active", ".pcd", ".o", ".so", ".a", ".pyc")
EXCLUDED_DIRS: Final = ("build", "install", "log")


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
    check_manifest_header(manifest)
    return manifest


def check_manifest_header(manifest: dict) -> None:
    if manifest.get("import_manifest_version") != 1:
        raise ImportErrorReport("unsupported import_manifest_version")
    if manifest.get("authoritative_commit") != AUTHORITATIVE_COMMIT:
        raise ImportErrorReport("authoritative_commit mismatch")


def errors(manifest: dict, root: Path = IMPORT_ROOT) -> list[str]:
    check_manifest_header(manifest)
    problems: list[str] = []
    expected = {entry["path"]: entry["sha256"] for entry in manifest["files"]}
    adaptation = manifest.get("adaptation", {}) or {}
    actual: dict[str, str] = {}
    for path in sorted(root.rglob("*")):
        if not path.is_file():
            continue
        relative = path.relative_to(root)
        if any(part in EXCLUDED_DIRS for part in relative.parts):
            problems.append(f"excluded directory tracked: {relative.as_posix()}")
            continue
        if path.name.endswith(EXCLUDED_SUFFIXES):
            problems.append(f"excluded artifact tracked: {relative.as_posix()}")
            continue
        if relative.as_posix() in ("import_manifest.json", "SOURCE.md", "README.md"):
            continue
        actual[relative.as_posix()] = sha256(path)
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
    if len(manifest["files"]) != len(set(entry["path"] for entry in manifest["files"])):
        problems.append("duplicate path in manifest")
    return problems


def live_errors(manifest: dict) -> list[str]:
    problems: list[str] = []
    try:
        with (REPO_ROOT / "docs" / "hardware" / "actual-robot-source-manifest.json").open(
            encoding="utf-8"
        ) as stream:
            robot_manifest = json.load(stream)
    except (OSError, json.JSONDecodeError) as error:
        raise ImportErrorReport(f"robot manifest unreadable: {error}") from error
    sources = robot_manifest.get("sources", {})
    trees = [
        sources.get("actual", {}).get("path"),
        sources.get("authoritative", {}).get("path"),
    ]
    if sources.get("authoritative", {}).get("commit") != AUTHORITATIVE_COMMIT:
        raise ImportErrorReport("robot manifest commit mismatch")
    expected = {entry["path"]: entry["sha256"] for entry in manifest["files"]}
    for tree in trees:
        if not tree:
            problems.append("robot manifest missing source path")
            continue
        for name, digest in expected.items():
            source = Path(tree) / "rm_navigation_526" / "Super-LIO-ros2" / "src" / name
            if not source.is_file():
                problems.append(f"live source missing: {tree}/{name}")
            elif sha256(source) != digest:
                problems.append(f"live source digest mismatch: {tree}/{name}")
    return problems


def main() -> int:
    parser = argparse.ArgumentParser(description="Validate Super-LIO source import")
    parser.add_argument("--live", action="store_true", help="re-hash robot source trees")
    args = parser.parse_args()
    try:
        manifest = load_manifest()
        problems = errors(manifest)
        if args.live or os.environ.get(LIVE_ENV) == "1":
            problems.extend(live_errors(manifest))
    except ImportErrorReport as error:
        print(f"lio import validation: FAIL: {error.detail}", file=sys.stderr)
        return 1
    if problems:
        for problem in problems:
            print(f"lio import validation: FAIL: {problem}", file=sys.stderr)
        return 1
    print("lio import validation: PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
