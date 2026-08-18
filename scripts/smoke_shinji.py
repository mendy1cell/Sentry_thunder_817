#!/usr/bin/env python3
"""Runtime gate for the shinji global localization node.

Generates a tiny synthetic prior map (three PCDs), launches the normalized
hero launch, and asserts the graph contract: node up, /localization/
cloud_registered subscription, /localization/relocalize service, /shinji/
result publisher, and fail-closed rejection without a map directory.
Alignment convergence requires real scans and is NOT asserted here.

The install tree resolves via SENTRY_SHINJI_INSTALL, SENTRY_WS_INSTALL, or
<SENTRY_WS_ROOT or the scripts/ parent>/install (scripts/ws_paths.py); an
invalid path exits 2 with a diagnostic naming it.
"""

from __future__ import annotations

import os
import shutil
import subprocess
import sys
import tempfile
import time

from ws_paths import WorkspacePathError, install_root

try:
    INSTALL = install_root("SENTRY_SHINJI_INSTALL")
    SOURCE = ["source", "/opt/ros/jazzy/setup.bash", "&&",
              "source", f"{INSTALL}/setup.bash", "&&"]
except WorkspacePathError as error:
    print(f"shinji gate: FAIL: {error}", file=sys.stderr)
    raise SystemExit(2) from None


def env() -> dict[str, str]:
    result = dict(os.environ)
    kept = [entry for entry in result.get("LD_LIBRARY_PATH", "").split(":")
            if entry and "/opt/MVS" not in entry]
    result["LD_LIBRARY_PATH"] = ":".join(kept)
    return result


def sh(cmd: str, timeout: int = 60) -> tuple[int, str]:
    result = subprocess.run(
        ["bash", "-c", " ".join(SOURCE) + " " + cmd],
        capture_output=True, text=True, timeout=timeout, env=env(),
    )
    return result.returncode, result.stdout + result.stderr


def wait_for(predicate, timeout: float) -> bool:
    deadline = time.time() + timeout
    while time.time() < deadline:
        if predicate():
            return True
        time.sleep(0.5)
    return False


def write_pcd(path: str, points: list[tuple[float, float, float]]) -> None:
    header = (
        "# .PCD v0.7 - Point Cloud Data file format\n"
        "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
        f"WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
        "POINTS %d\nDATA ascii\n" % len(points)
    )
    body = "".join(f"{x} {y} {z}\n" for x, y, z in points)
    with open(path, "w") as stream:
        stream.write(header + body)


def synthetic_maps() -> str:
    directory = tempfile.mkdtemp(prefix="shinji_map_")
    corridor = [(float(x) / 10.0, float(y) / 10.0, 0.0)
                for x in range(0, 121)
                for y in (0, 100)
                for _ in (0,)] + [
        (float(x) / 10.0, float(y) / 10.0, 0.0)
        for x in (0, 120)
        for y in range(0, 101)]
    for name in ("globalmap_origin.pcd", "globalmap_filtered.pcd",
                 "globalmap_features.pcd"):
        write_pcd(os.path.join(directory, name), corridor)
    return directory


def run_node(map_dir: str) -> list[str]:
    problems: list[str] = []
    launch = subprocess.Popen(
        ["bash", "-c", " ".join(SOURCE) + " "
         f"ros2 launch shinji hero_shinji.launch.py globalmap_directory:={map_dir}"],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, env=env(),
        start_new_session=True,
    )
    try:
        def node_up() -> bool:
            code, out = sh("ros2 node list")
            return code == 0 and "/shinji" in out

        if not wait_for(node_up, 30):
            problems.append("shinji node did not appear")
            return problems
        code, topics = sh("ros2 topic list")
        if "/localization/cloud_registered" not in topics:
            problems.append("missing /localization/cloud_registered subscription")
        if "/shinji/result" not in topics:
            problems.append("missing /shinji/result publisher")
        code, services = sh("ros2 service list")
        if "/localization/relocalize" not in services:
            problems.append("missing /localization/relocalize service")
    finally:
        try:
            os.killpg(os.getpgid(launch.pid), 15)
        except ProcessLookupError:
            pass
        try:
            launch.wait(timeout=10)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(os.getpgid(launch.pid), 9)
            except ProcessLookupError:
                pass
            launch.kill()
    sh("ros2 daemon stop || true")
    time.sleep(2.0)
    return problems


def main() -> int:
    problems: list[str] = []
    map_dir = synthetic_maps()
    try:
        problems += run_node(map_dir)
    finally:
        shutil.rmtree(map_dir, ignore_errors=True)

    result = subprocess.run(
        ["bash", "-c", " ".join(SOURCE) + " "
         "timeout 20 ros2 launch shinji hero_shinji.launch.py"],
        capture_output=True, text=True, timeout=60, env=env(),
    )
    combined = result.stdout + result.stderr
    if result.returncode == 0:
        problems.append("missing map directory did not fail the launch")
    if "globalmap_directory is required" not in combined:
        problems.append("missing map directory error message absent")

    if problems:
        for problem in problems:
            print(f"shinji gate: FAIL: {problem}", file=sys.stderr)
        return 1
    print("shinji gate: PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
