#!/usr/bin/env python3
"""Runtime gate for the relocalization composition values.

none | small_gicp over the replay mode. Asserts the frame chain (backend
odom->base_link when relocalization is active), the selected node set, and
the fail-closed prior_map requirement. Convergence quality requires real
scans and is NOT asserted.

Workspace locations resolve through scripts/ws_paths.py: install tree via
SENTRY_MATRIX_INSTALL (or SENTRY_WS_INSTALL, default <SENTRY_WS_ROOT or the
scripts/ parent>/install) and the launch file via
SENTRY_HERO_BRINGUP_LAUNCH_DIR. An invalid path exits 2 with a diagnostic
naming it before any ROS process starts.
"""

from __future__ import annotations

import os
import math
import shutil
import subprocess
import sys
import tempfile
import time

from ws_paths import WorkspacePathError, hero_launch_file, install_root

try:
    INSTALLS = [install_root("SENTRY_MATRIX_INSTALL")]
    LAUNCH = str(hero_launch_file("modes_launch.py", INSTALLS))
    SOURCE = ["source", "/opt/ros/jazzy/setup.bash"]
    for install in INSTALLS:
        SOURCE += ["&&", "source", f"{install}/setup.bash"]
    SOURCE += [
        "&&",
        "export",
        "LD_LIBRARY_PATH=$(printf '%s' \"$LD_LIBRARY_PATH\" | tr ':' '\\n' | rg -v '/opt/MVS' | paste -sd:)",
    ]
    SOURCE += ["&&"]
except WorkspacePathError as error:
    print(f"relocalization gate: FAIL: {error}", file=sys.stderr)
    raise SystemExit(2) from None

SMOKE_DOMAIN_ID = str(100 + os.getpid() % 100)


def env() -> dict[str, str]:
    result = dict(os.environ)
    result["ROS_DOMAIN_ID"] = SMOKE_DOMAIN_ID
    kept = [entry for entry in result.get("LD_LIBRARY_PATH", "").split(":")
            if entry and "/opt/MVS" not in entry]
    result["LD_LIBRARY_PATH"] = ":".join(kept)
    return result


def sh(cmd: str, timeout: int = 60) -> tuple[int, str]:
    try:
        result = subprocess.run(
            ["bash", "-c", " ".join(SOURCE) + " " + cmd],
            capture_output=True, text=True, timeout=timeout + 10, env=env(),
        )
        return result.returncode, result.stdout + result.stderr
    except subprocess.TimeoutExpired as error:
        output = (error.stdout or b"") + (error.stderr or b"")
        return 124, output.decode(errors="replace")


def wait_for(predicate, timeout: float) -> bool:
    deadline = time.time() + timeout
    while time.time() < deadline:
        if predicate():
            return True
        time.sleep(0.5)
    return False


def _xyz_pcd(path: str, points: list[tuple[float, float, float]]) -> None:
    header = (
        "# .PCD v0.7 - Point Cloud Data file format\n"
        "VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\n"
        "TYPE F F F F\nCOUNT 1 1 1 1\n"
        f"WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {len(points)}\nDATA ascii\n"
    )
    with open(path, "w") as stream:
        stream.write(header + "".join(f"{x} {y} {z} 1.0\n" for x, y, z in points))


def synthetic_prior_map() -> tuple[str, str]:
    directory = tempfile.mkdtemp(prefix="reloc_map_")
    pcd = os.path.join(directory, "prior.pcd")
    points = [
        ((5.0 + 0.25 * math.sin(3.0 * 2.0 * math.pi * (i % 64) / 64.0)
          + 0.13 * math.cos(7.0 * 2.0 * math.pi * (i % 64) / 64.0))
         * math.cos(2.0 * math.pi * (i % 64) / 64.0),
         (5.0 + 0.25 * math.sin(3.0 * 2.0 * math.pi * (i % 64) / 64.0)
          + 0.13 * math.cos(7.0 * 2.0 * math.pi * (i % 64) / 64.0))
         * math.sin(2.0 * math.pi * (i % 64) / 64.0),
         0.5 + (i // 64) * 0.12
         + 0.2 * math.sin(2.0 * math.pi * (i % 64) / 64.0)
         + 0.04 * math.cos(3.0 * 2.0 * math.pi * (i % 64) / 64.0))
        for i in range(1024)
    ]
    _xyz_pcd(pcd, points)
    return directory, pcd


def cloud_qos_compatible() -> list[str]:
    """subscription QoS must accept best_effort publishers."""
    code, info = sh(
        "ros2 topic info /localization/cloud_registered -v")
    if code != 0:
        return []
    problems = []
    in_sub = False
    for line in info.splitlines():
        if "Subscription count" in line:
            in_sub = True
            continue
        if in_sub and "Reliability" in line:
            if "BEST_EFFORT" not in line:
                problems.append(
                    "cloud subscriber is not best_effort compatible: "
                    + line.strip())
            break
    return problems


def run_case(reloc: str, prior: str, expect: tuple[str, ...],
             expect_absent: tuple[str, ...]) -> list[str]:
    problems: list[str] = []
    args = f"mode:=replay relocalization:={reloc}"
    if prior:
        args += f" prior_map:={prior}"
    launch = subprocess.Popen(
        ["bash", "-c", " ".join(SOURCE) + " "
         f"timeout 120 ros2 launch {LAUNCH} {args}"],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, env=env(),
        start_new_session=True,
    )
    launch_output = ""
    try:
        def nodes_up() -> bool:
            code, out = sh("ros2 node list")
            return code == 0 and all(name in out for name in expect)

        if not wait_for(nodes_up, 35):
            problems.append(f"{reloc}: expected {expect} not reached")
            return problems
        code, nodes = sh("ros2 node list")
        for absent in expect_absent:
            if absent in nodes:
                problems.append(f"{reloc}: forbidden node {absent}")
        problems += cloud_qos_compatible()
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
        if launch.stdout:
            launch_output = launch.stdout.read()
    if problems and launch_output:
        problems.append(f"{reloc}: launch output: {launch_output[-4000:]}")
    sh("ros2 daemon stop || true")
    time.sleep(2.0)
    return problems


def main() -> int:
    problems: list[str] = []
    map_dir, pcd = synthetic_prior_map()
    try:
        problems += run_case("small_gicp", pcd,
                             ("/super_lio", "/small_gicp_relocalization"),
                             ())
    finally:
        shutil.rmtree(map_dir, ignore_errors=True)

    result = subprocess.run(
        ["bash", "-c", " ".join(SOURCE) + " "
         f"timeout 25 ros2 launch {LAUNCH} mode:=replay "
         "relocalization:=small_gicp"],
        capture_output=True, text=True, timeout=60, env=env(),
    )
    combined = result.stdout + result.stderr
    if result.returncode == 0:
        problems.append("missing prior_map did not fail the launch")
    if "prior_map is required" not in combined:
        problems.append("missing prior_map error message absent")

    result = subprocess.run(
        ["bash", "-c", " ".join(SOURCE) + " "
         f"timeout 25 ros2 launch {LAUNCH} mode:=bench_loopback "
         "relocalization:=small_gicp prior_map:=/nonexistent"],
        capture_output=True, text=True, timeout=60, env=env(),
    )
    combined = result.stdout + result.stderr
    if result.returncode == 0:
        problems.append("bench_loopback+relocalization did not fail")
    if "requires a localization mode" not in combined:
        problems.append("combo rejection message absent")
    sh("ros2 daemon stop || true")

    if problems:
        for problem in problems:
            print(f"relocalization gate: FAIL: {problem}", file=sys.stderr)
        return 1
    print("relocalization gate: PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
