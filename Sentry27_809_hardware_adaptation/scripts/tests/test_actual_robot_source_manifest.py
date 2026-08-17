"""Task 22 contract test: actual-robot source manifest schema and evidence.

The owner-provided directory ``sentry_526night (副本)`` is the actual robot
implementation: a no-Git filesystem snapshot of the code that runs on the car.
Its sibling ``sentry_526night (superlio)`` is the authoritative Git source at
commit ``f7997ba``. The owner asserts the two are equivalent, so static
implementation evidence may be drawn from either tree.

``docs/hardware/actual-robot-source-manifest.json`` pins the 15 hardware-facing
source files (config, drivers, launch, URDF, LIO params) by relative path and
SHA-256 so a later adaptation step (Task 23) consumes a hash-addressed, offline
contract instead of re-reading mutable sources.

The data-contract checks run on every machine (no source access required). The
live byte-equality checks only run when ``SENTRY27_VERIFY_ROBOT_SOURCES=1`` so
CI without the local sources stays portable.

Standard-library only: no ROS, no colcon, no third-party imports.
"""

from __future__ import annotations

import copy
import hashlib
import json
import os
import re
import unittest
from pathlib import Path
from typing import Any

# scripts/tests/test_actual_robot_source_manifest.py -> repo root
_REPO_ROOT = Path(__file__).resolve().parents[2]
_MANIFEST = _REPO_ROOT / "docs" / "hardware" / "actual-robot-source-manifest.json"

_SCHEMA_VERSION = 1
_SHA256_RE = re.compile(r"^[0-9a-f]{64}$")
_FORBIDDEN_SEGMENTS = ("build", "install", "log", "maps", "bags", "pcd")
_LIVE_ENV = "SENTRY27_VERIFY_ROBOT_SOURCES"
_AUTHORITATIVE_COMMIT = "f7997ba6f686869810d1fec0e13cf92ede226f88"


def _load(path: Path) -> dict[str, Any]:
    """Parse the manifest; malformed JSON raises JSONDecodeError."""
    with path.open(encoding="utf-8") as handle:
        return json.load(handle)


def _resolve_git_head(root: Path) -> str:
    """Resolve a Git checkout HEAD to its commit SHA via loose/packed refs."""
    git_dir = root / ".git"
    head_raw = (git_dir / "HEAD").read_text(encoding="utf-8").strip()
    if not head_raw.startswith("ref: "):
        return head_raw  # detached HEAD stores the SHA directly
    ref = head_raw[len("ref: "):].strip()
    loose = git_dir / ref
    if loose.is_file():
        return loose.read_text(encoding="utf-8").strip()
    packed = git_dir / "packed-refs"
    if packed.is_file():
        for line in packed.read_text(encoding="utf-8").splitlines():
            if line.startswith("#") or line.startswith("^"):
                continue
            parts = line.split(" ", 1)
            if len(parts) == 2 and parts[1].strip() == ref:
                return parts[0].strip()
    raise AssertionError(f"cannot resolve git ref {ref} under {root}")


def _assert_manifest_contracts(manifest: dict[str, Any]) -> None:
    """Raise AssertionError if the manifest violates any Task 22 contract.

    Pure data validation with no filesystem access, so it is reusable for
    mutated in-memory copies (the adversarial fixture tests below).
    """
    assert manifest.get("schema_version") == _SCHEMA_VERSION, "schema_version must be 1"
    collected = manifest.get("collected_at", "")
    assert isinstance(collected, str) and collected.endswith("Z"), (
        "collected_at must be an ISO-8601 UTC timestamp ending in 'Z'"
    )

    owner = manifest.get("owner_assertion", {})
    assert isinstance(owner, dict), "owner_assertion is required"
    for key in ("actual_robot_implementation", "acceptable_legacy_equivalence"):
        value = owner.get(key, "")
        assert isinstance(value, str) and value.strip(), (
            f"owner_assertion.{key} must be a non-empty string"
        )

    sources = manifest.get("sources", {})
    actual = sources.get("actual", {})
    assert actual.get("kind") == "no_git_snapshot", (
        "sources.actual.kind must be 'no_git_snapshot'"
    )
    assert isinstance(actual.get("path"), str) and actual["path"].strip(), (
        "sources.actual.path is required"
    )
    authoritative = sources.get("authoritative", {})
    assert authoritative.get("kind") == "git", "sources.authoritative.kind must be 'git'"
    assert isinstance(authoritative.get("path"), str) and authoritative["path"].strip(), (
        "sources.authoritative.path is required"
    )
    assert authoritative.get("commit") == _AUTHORITATIVE_COMMIT, (
        "sources.authoritative.commit must be pinned to f7997ba"
    )

    policy = manifest.get("policy", {})
    assert isinstance(policy, dict), "policy is required"
    for key in (
        "read_only_source",
        "source_files_only",
        "static_implementation_evidence",
        "not_live_device_enumeration",
    ):
        assert policy.get(key) is True, f"policy.{key} must be true"

    files = manifest.get("files", [])
    assert isinstance(files, list), "files must be a list"
    assert len(files) == 15, f"exactly 15 hardware source files required, found {len(files)}"

    seen: set[str] = set()
    for entry in files:
        rel = entry.get("path", "")
        assert isinstance(rel, str) and rel, "each file entry needs a path"
        assert not Path(rel).is_absolute(), f"path must be relative: {rel}"
        assert Path(rel).as_posix() == rel, f"path must be normalized posix: {rel}"
        assert ".." not in Path(rel).parts, f"path must not reference parents: {rel}"
        assert rel not in seen, f"duplicate file path: {rel}"
        seen.add(rel)
        for segment in Path(rel).parts:
            assert segment.lower() not in _FORBIDDEN_SEGMENTS, (
                f"forbidden path segment '{segment}': {rel}"
            )
        digest = entry.get("sha256", "")
        assert _SHA256_RE.match(digest), (
            f"sha256 must be 64 lowercase hex chars: {rel}"
        )
        evidence = entry.get("evidence", [])
        assert isinstance(evidence, list) and len(evidence) >= 1, (
            f"each file needs at least one evidence fact: {rel}"
        )
        for fact in evidence:
            assert isinstance(fact, str) and fact.strip(), (
                f"evidence facts must be non-empty strings: {rel}"
            )


class ActualRobotSourceManifestTests(unittest.TestCase):
    """The manifest pins the 15 actual-robot source files by hash."""

    def test_manifest_exists_and_is_well_formed_json(self) -> None:
        # Given / When: the manifest file exists and parses as JSON
        # Then: no FileNotFoundError, no JSONDecodeError
        _load(_MANIFEST)

    def test_manifest_satisfies_all_data_contracts(self) -> None:
        # Given: the committed manifest
        # When / Then: every schema, path, digest, and policy contract holds
        _assert_manifest_contracts(_load(_MANIFEST))

    def test_authoritative_commit_is_pinned_to_f7997ba(self) -> None:
        manifest = _load(_MANIFEST)
        self.assertEqual(
            manifest["sources"]["authoritative"]["commit"],
            _AUTHORITATIVE_COMMIT,
        )

    def test_rejects_corrupted_digest(self) -> None:
        # Given: a copy of the manifest with one digest replaced by uppercase
        # hex (violates the lowercase-hex contract, not just a wrong value)
        manifest = copy.deepcopy(_load(_MANIFEST))
        manifest["files"][0]["sha256"] = "F" * 64
        # When / Then: contract validation rejects the malformed digest
        with self.assertRaises(AssertionError):
            _assert_manifest_contracts(manifest)

    def test_rejects_build_segment_in_path(self) -> None:
        # Given: a copy of the manifest with a build/ prefix on one path
        manifest = copy.deepcopy(_load(_MANIFEST))
        manifest["files"][0]["path"] = "build/" + manifest["files"][0]["path"]
        # When / Then: contract validation rejects the build artifact path
        with self.assertRaises(AssertionError):
            _assert_manifest_contracts(manifest)

    def test_rejects_extra_file_entry(self) -> None:
        # Given: a copy of the manifest with a 16th file appended
        manifest = copy.deepcopy(_load(_MANIFEST))
        manifest["files"].append(copy.deepcopy(manifest["files"][0]))
        # When / Then: the exact-count contract rejects the addition
        with self.assertRaises(AssertionError):
            _assert_manifest_contracts(manifest)

    @unittest.skipUnless(
        os.environ.get(_LIVE_ENV) == "1",
        f"set {_LIVE_ENV}=1 to verify live source trees (needs local sources)",
    )
    def test_live_actual_is_not_git_and_authoritative_commit_is_pinned(self) -> None:
        manifest = _load(_MANIFEST)
        actual_root = Path(manifest["sources"]["actual"]["path"])
        authoritative_root = Path(manifest["sources"]["authoritative"]["path"])
        self.assertFalse(
            (actual_root / ".git").exists(),
            "actual source must be a no-Git snapshot, not a repository",
        )
        self.assertEqual(
            _resolve_git_head(authoritative_root),
            _AUTHORITATIVE_COMMIT,
            "authoritative checkout HEAD must match the pinned commit",
        )

    @unittest.skipUnless(
        os.environ.get(_LIVE_ENV) == "1",
        f"set {_LIVE_ENV}=1 to verify live source trees (needs local sources)",
    )
    def test_live_sources_byte_identical_and_match_manifest(self) -> None:
        manifest = _load(_MANIFEST)
        actual_root = Path(manifest["sources"]["actual"]["path"])
        authoritative_root = Path(manifest["sources"]["authoritative"]["path"])
        for entry in manifest["files"]:
            rel = entry["path"]
            actual_bytes = (actual_root / rel).read_bytes()
            authoritative_bytes = (authoritative_root / rel).read_bytes()
            self.assertEqual(
                actual_bytes,
                authoritative_bytes,
                f"actual and authoritative sources differ for {rel}",
            )
            self.assertEqual(
                hashlib.sha256(actual_bytes).hexdigest(),
                entry["sha256"],
                f"manifest digest does not match the live source for {rel}",
            )


if __name__ == "__main__":
    unittest.main()
