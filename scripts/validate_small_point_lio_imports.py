#!/usr/bin/env python3
"""Validate the Small Point LIO extraction against its pinned hash manifest.

Portable validation verifies every committed file matches the manifest and
that no Rose-scope file or forbidden dependency is present. Live validation
additionally re-hashes the reference tree when SENTRY27_VERIFY_REFERENCE=1.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import sys
from pathlib import Path
from typing import Final

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from scripts.ws_paths import repo_root

REPO_ROOT: Final = repo_root()
IMPORT_ROOT: Final = REPO_ROOT / "perception" / "small_point_lio"
MANIFEST_PATH: Final = IMPORT_ROOT / "import_manifest.json"
LIVE_ENV: Final = "SENTRY27_VERIFY_REFERENCE"
REFERENCE_COMMIT: Final = "ad527217ccc0b065b63cf1d9645a26968994ea5c"
REFERENCE_SUBDIR: Final = Path("src/lm").parent
FORBIDDEN_PATHS: Final = (
    "src/map",
    "src/planner",
    "src/utils/pc_pub.hpp",
    "src/utils/atomic_vec.hpp",
    "3rdparty/backward-cpp",
    "config/rose_map.yaml",
    "config/rose_planner.yaml",
    "launch/rose_map.launch.py",
    "launch/rose_planner.launch.py",
)
FORBIDDEN_SOURCE_TOKENS: Final = (
    "small_gicp",
    "OsqpEigen",
    "osqp",
    "opencv2",
    "cv::",
    "src/map",
    "src/planner",
)
MANAGED_FILES: Final = (
    "import_manifest.json",
    "SOURCE.md",
    "README.md",
    "package.xml",
    "CMakeLists.txt",
)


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
    if manifest.get("reference_commit") != REFERENCE_COMMIT:
        raise ImportErrorReport("reference_commit mismatch")
    return manifest


def errors(manifest: dict, root: Path = IMPORT_ROOT) -> list[str]:
    problems: list[str] = []
    expected = {entry["path"]: entry["sha256"] for entry in manifest["files"]}
    adaptation = manifest.get("adaptation", {}) or {}
    actual: dict[str, str] = {}
    for path in sorted(root.rglob("*")):
        if not path.is_file():
            continue
        relative = path.relative_to(root).as_posix()
        if relative in MANAGED_FILES:
            continue
        if any(relative == f or relative.startswith(f + "/") for f in FORBIDDEN_PATHS):
            problems.append(f"forbidden Rose-scope file: {relative}")
            continue
        actual[relative] = sha256(path)
        try:
            text = path.read_text(encoding="utf-8")
        except UnicodeDecodeError:
            continue
        for token in FORBIDDEN_SOURCE_TOKENS:
            if token in text:
                problems.append(f"forbidden token '{token}' in {relative}")
                break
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


def live_errors(manifest: dict, reference_root: Path) -> list[str]:
    problems: list[str] = []
    expected = {entry["path"]: entry["sha256"] for entry in manifest["files"]}
    adaptation = set(manifest.get("adaptation", {}))
    for name, digest in sorted(expected.items()):
        if name in adaptation:
            continue
        source = reference_root / name
        if name.startswith("src/"):
            source = reference_root / name
        if name in ("config/mid360_lm.yaml", "LICENSE.txt"):
            source = reference_root / name
        if not source.is_file():
            problems.append(f"live source missing: {source}")
        elif sha256(source) != digest:
            problems.append(f"live source digest mismatch: {source}")
    return problems


def main() -> int:
    parser = argparse.ArgumentParser(description="Validate Small Point LIO extraction")
    parser.add_argument("--reference", default="/home/ben/VSG/参考/batch and small point lio plus")
    parser.add_argument("--live", action="store_true", help="re-hash the reference tree")
    args = parser.parse_args()
    live = args.live or os.environ.get(LIVE_ENV) == "1"
    reference = Path(args.reference)
    if live and not reference.is_dir():
        print(
            "small_point_lio extraction validation: SKIPPED "
            f"(reference tree missing: {reference})"
        )
        return 0
    try:
        manifest = load_manifest()
        problems = errors(manifest)
        if live:
            problems.extend(live_errors(manifest, reference))
    except ImportErrorReport as error:
        print(f"small_point_lio extraction validation: FAIL: {error.detail}", file=sys.stderr)
        return 1
    if problems:
        for problem in problems:
            print(f"small_point_lio extraction validation: FAIL: {problem}", file=sys.stderr)
        return 1
    print("small_point_lio extraction validation: PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
