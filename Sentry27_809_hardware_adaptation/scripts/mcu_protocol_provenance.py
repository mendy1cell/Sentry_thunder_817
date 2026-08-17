"""Manifest-bound provenance validation for the MCU protocol."""

from __future__ import annotations

import hashlib
import os
import sys
from pathlib import Path, PurePosixPath
from typing import Final

from scripts.mcu_protocol_models import Authority, ProtocolValidationError
from scripts.mcu_protocol_yaml import (
    YamlMap,
    as_mapping,
    as_sequence,
    as_string,
    load_yaml,
    require,
)

MANIFEST_PATH: Final = "docs/hardware/actual-robot-source-manifest.json"
MANIFEST_SHA256: Final = (
    "05f61e269194a3d454cbf137b4fcdef7660740c7e5ae592cdd5b950e14a10ede"
)
AUTHORITATIVE_COMMIT: Final = "f7997ba6f686869810d1fec0e13cf92ede226f88"
LIVE_ENV: Final = "SENTRY27_VERIFY_ROBOT_SOURCES"
OWNER_ASSERTION: Final = (
    "sentry_526night (副本) (archived) is the actual deployed car implementation and is equivalent "
    "to the authoritative Git tree at f7997ba"
)
ABI_TREES: Final = (
    "/home/ben/VSG/sentry_526night (superlio)",
)
APPROVED_PATHS: Final = {
    "packet.hpp": "rm_vision_526/rm_serial_driver/include/rm_serial_driver/packet.hpp",
    "crc.cpp": "rm_vision_526/rm_serial_driver/src/crc.cpp",
    "rm_serial_driver.cpp": "rm_vision_526/rm_serial_driver/src/rm_serial_driver.cpp",
}


def _digest(path: Path) -> str:
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def _relative_path(path: str, location: str) -> None:
    candidate = PurePosixPath(path)
    if (
        candidate.is_absolute()
        or ".." in candidate.parts
        or candidate.as_posix() != path
    ):
        raise ProtocolValidationError(
            location, "must be a normalized repository-relative path"
        )


def _manifest_files(manifest: YamlMap) -> dict[str, str]:
    values = require(manifest, "files", "manifest")
    result: dict[str, str] = {}
    for value in as_sequence(values, "manifest.files"):
        record = as_mapping(value, "manifest.files[]")
        path = as_string(
            require(record, "path", "manifest.files[]"), "manifest.files[].path"
        )
        digest = as_string(
            require(record, "sha256", "manifest.files[]"), "manifest.files[].sha256"
        )
        result[path] = digest
    return result


def _live_roots(manifest: YamlMap) -> tuple[Path, Path]:
    sources = as_mapping(require(manifest, "sources", "manifest"), "manifest.sources")
    actual = as_mapping(
        require(sources, "actual", "manifest.sources"), "manifest.sources.actual"
    )
    authoritative = as_mapping(
        require(sources, "authoritative", "manifest.sources"),
        "manifest.sources.authoritative",
    )
    commit = as_string(
        require(authoritative, "commit", "manifest.sources.authoritative"),
        "manifest.sources.authoritative.commit",
    )
    if commit != AUTHORITATIVE_COMMIT:
        raise ProtocolValidationError(
            "manifest.sources.authoritative.commit", "unexpected commit"
        )
    return (
        Path(
            as_string(
                require(actual, "path", "manifest.sources.actual"),
                "manifest.sources.actual.path",
            )
        ),
        Path(
            as_string(
                require(authoritative, "path", "manifest.sources.authoritative"),
                "manifest.sources.authoritative.path",
            )
        ),
    )


def validate_provenance(authority: Authority, repo_root: Path) -> None:
    if authority.manifest != MANIFEST_PATH:
        raise ProtocolValidationError(
            "authority.manifest", f"must equal {MANIFEST_PATH}"
        )
    if authority.manifest_task != 22:
        raise ProtocolValidationError("authority.manifest_task", "must equal 22")
    if authority.authoritative_commit != AUTHORITATIVE_COMMIT:
        raise ProtocolValidationError(
            "authority.authoritative_commit", "must pin f7997ba"
        )
    if authority.owner_assertion != OWNER_ASSERTION:
        raise ProtocolValidationError(
            "authority.owner_assertion", "must match the owner-approved assertion"
        )
    probe = authority.abi_probe
    expected_probe = (
        ABI_TREES,
        "g++ -std=c++17 -Wall -Wextra -Werror",
        1,
        "least_significant_bit_first_within_flags_byte",
        True,
        False,
    )
    actual_probe = (
        probe.trees,
        probe.compiler,
        probe.host_bool_size,
        probe.bit_order,
        probe.identical_output,
        probe.source_edits,
    )
    if actual_probe != expected_probe:
        raise ProtocolValidationError(
            "authority.abi_probe", "must match the accepted host ABI evidence"
        )
    manifest_path = repo_root / authority.manifest
    if _digest(manifest_path) != MANIFEST_SHA256:
        raise ProtocolValidationError(
            "authority.manifest", "Task 22 manifest digest mismatch"
        )
    manifest = as_mapping(load_yaml(manifest_path), "manifest")
    manifest_files = _manifest_files(manifest)
    for source in authority.source_files:
        path_location = f"authority.source_files.{source.name}.path"
        _relative_path(source.path, path_location)
        expected_path = APPROVED_PATHS[source.name]
        if source.path != expected_path:
            raise ProtocolValidationError(path_location, f"must equal {expected_path}")
        manifest_digest = manifest_files.get(source.path)
        if source.sha256 != manifest_digest:
            raise ProtocolValidationError(
                f"authority.source_files.{source.name}.sha256",
                "must equal the checked-in Task 22 manifest digest",
            )
    if os.environ.get(LIVE_ENV) == "1":
        for root in _live_roots(manifest):
            if not root.is_dir():
                print(
                    f"MCU protocol live source SKIPPED (tree missing): {root}",
                    file=sys.stderr,
                )
                continue
            for source in authority.source_files:
                if _digest(root / source.path) != source.sha256:
                    raise ProtocolValidationError(
                        f"authority.source_files.{source.name}.sha256",
                        f"live source digest mismatch under {root}",
                    )
