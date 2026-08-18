#!/usr/bin/env python3
"""Validate package_matrix.yaml against the two colcon trees of this monorepo.

Checks (all must pass for exit 0):
  * Schema: every package has name, source_path, owner, status, build_probe,
    and a non-empty modes list unless deferred; deferred entries carry a
    defer_reason and empty modes; no package is both required and deferred.
  * Cross-check: every matrix package appears in `colcon list` output of its
    tree, except entries explicitly annotated with `colcon_discovery:` and a
    matching on-disk package.xml (nested packages invisible to colcon
    discovery). Conversely, every colcon-discovered package must be in the
    matrix.
  * Query mode: `--check-package NAME` exits 0 naming its modes for a
    required package, exits 1 with the recorded defer_reason for a deferred
    package, exits 1 for an unknown name.

stdlib + PyYAML only.
"""

from __future__ import annotations

import argparse
import os
import subprocess
import sys
import tempfile
from pathlib import Path

import yaml

REPO_ROOT = Path(__file__).resolve().parent.parent
TREES = {
    "rm_vision_ws": REPO_ROOT / "rm_vision_ws",
    "sentry27": REPO_ROOT / "Sentry27_809_hardware_adaptation",
}
VALID_MODES = {"integrated", "vision_standalone", "sim"}
VALID_STATUS = {"required", "deferred"}
VALID_OWNERS = {
    "vision-stack",
    "hardware-bridge",
    "navigation-and-tf",
    "decision-and-referee",
    "unified-bringup",
    "simulation",
}
VALID_PROBE_RESULTS = {"success", "failure", "skipped"}
COLCON_TIMEOUT_SECONDS = 120


def run_colcon_list(tree_path: Path) -> set[str]:
    """Return package names reported by `colcon list` inside tree_path.

    colcon list writes bookkeeping entries into <tree>/log/ by default; the
    trees' log/ directories are standing state this validator must not
    mutate, so logging is redirected to a throwaway directory.
    """
    with tempfile.TemporaryDirectory(prefix="task1-colcon-list-") as tmp_log:
        cmd = (
            f"source {os.environ.get('ROS_SETUP', '/opt/ros/jazzy/setup.bash')} "
            f"&& cd '{tree_path}' && colcon --log-base '{tmp_log}' list"
        )
        try:
            proc = subprocess.run(
                ["/bin/bash", "-c", cmd],
                capture_output=True,
                text=True,
                timeout=COLCON_TIMEOUT_SECONDS,
            )
        except subprocess.TimeoutExpired:
            raise SystemExit(f"ERROR: colcon list timed out in {tree_path}")
    if proc.returncode != 0:
        raise SystemExit(
            f"ERROR: colcon list failed in {tree_path}: {proc.stderr.strip()}"
        )
    return {line.split()[0] for line in proc.stdout.splitlines() if line.strip()}


def load_matrix(path: Path) -> dict:
    if not path.is_file():
        raise SystemExit(f"ERROR: matrix file not found: {path}")
    with path.open() as fh:
        data = yaml.safe_load(fh)
    if not isinstance(data, dict) or not isinstance(data.get("packages"), list):
        raise SystemExit("ERROR: matrix file must be a mapping with a 'packages' list")
    return data


def validate_schema(packages: list[dict]) -> list[str]:
    errors: list[str] = []
    seen: set[str] = set()
    for pkg in packages:
        name = pkg.get("name", "<missing-name>")
        if name in seen:
            errors.append(f"{name}: duplicate entry")
        seen.add(name)

        for field in ("name", "source_path", "owner", "status"):
            if not pkg.get(field):
                errors.append(f"{name}: missing required field '{field}'")

        if pkg.get("status") not in VALID_STATUS:
            errors.append(
                f"{name}: status {pkg.get('status')!r} not in {sorted(VALID_STATUS)}"
            )

        modes = pkg.get("modes", [])
        status = pkg.get("status")
        if status == "required":
            if not modes:
                errors.append(f"{name}: required package must list at least one mode")
        elif status == "deferred":
            if modes:
                errors.append(
                    f"{name}: deferred package must not claim modes {modes}"
                )
            if not pkg.get("defer_reason"):
                errors.append(f"{name}: deferred package must carry defer_reason")
        bad_modes = [m for m in modes if m not in VALID_MODES]
        if bad_modes:
            errors.append(f"{name}: invalid modes {bad_modes}, allowed {sorted(VALID_MODES)}")

        if pkg.get("owner") not in VALID_OWNERS:
            errors.append(f"{name}: owner {pkg.get('owner')!r} not in {sorted(VALID_OWNERS)}")

        probe = pkg.get("build_probe")
        if not isinstance(probe, dict) or probe.get("result") not in VALID_PROBE_RESULTS:
            errors.append(
                f"{name}: build_probe.result must be one of {sorted(VALID_PROBE_RESULTS)}"
            )
        elif probe.get("result") != "success" and not probe.get("error_ref"):
            errors.append(
                f"{name}: build_probe.result={probe['result']} requires error_ref"
            )
    return errors


def validate_cross_check(packages: list[dict], colcon_names: dict[str, set[str]]) -> list[str]:
    errors: list[str] = []
    matrix_names: set[str] = set()
    for pkg in packages:
        name = pkg.get("name")
        matrix_names.add(name)
        tree = pkg.get("tree")
        if tree not in colcon_names:
            errors.append(f"{name}: unknown tree {tree!r}")
            continue
        if name in colcon_names[tree]:
            continue
        discovery = pkg.get("colcon_discovery")
        src = REPO_ROOT / pkg.get("source_path", "")
        if discovery:
            if not (src / "package.xml").is_file():
                errors.append(
                    f"{name}: colcon_discovery annotation but no package.xml at {src}"
                )
        else:
            errors.append(f"{name}: not present in `colcon list` output of tree '{tree}'")

    discovered = set().union(*colcon_names.values())
    missing = discovered - matrix_names
    for name in sorted(missing):
        errors.append(f"{name}: discovered by colcon but absent from matrix")
    return errors


def check_package(matrix: dict, name: str) -> int:
    for pkg in matrix["packages"]:
        if pkg.get("name") == name:
            if pkg.get("status") == "required":
                print(f"{name}: required, modes={pkg.get('modes')}")
                return 0
            print(
                f"{name}: EXCLUDED (deferred) — {pkg.get('defer_reason', '<no reason recorded>')}"
            )
            return 1
    print(f"{name}: EXCLUDED (not present in package matrix)")
    return 1


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--matrix",
        default=str(REPO_ROOT / "package_matrix.yaml"),
        help="path to package_matrix.yaml",
    )
    parser.add_argument(
        "--check-package",
        metavar="NAME",
        help="report modes (exit 0) or exclusion reason (exit 1) for one package",
    )
    args = parser.parse_args()

    matrix = load_matrix(Path(args.matrix))

    if args.check_package:
        return check_package(matrix, args.check_package)

    colcon_names = {tree: run_colcon_list(path) for tree, path in TREES.items()}

    errors = validate_schema(matrix["packages"])
    errors += validate_cross_check(matrix["packages"], colcon_names)

    if errors:
        print(f"FAIL: {len(errors)} matrix validation error(s):")
        for err in errors:
            print(f"  - {err}")
        return 1

    required = [p for p in matrix["packages"] if p.get("status") == "required"]
    deferred = [p for p in matrix["packages"] if p.get("status") == "deferred"]
    print(
        f"OK: {len(matrix['packages'])} packages validated "
        f"({len(required)} required, {len(deferred)} deferred); "
        f"colcon discovery cross-check passed for both trees."
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
