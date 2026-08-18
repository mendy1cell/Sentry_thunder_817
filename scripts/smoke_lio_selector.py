#!/usr/bin/env python3
"""Runtime gate for the exclusive LIO backend selector.

Requires sourced ROS Jazzy plus installed super_lio and small_point_lio
(SENTRY_SUPER_LIO_INSTALL / SENTRY_SMALL_POINT_LIO_INSTALL slots,
SENTRY_WS_INSTALL, or <SENTRY_WS_ROOT or the scripts/ parent>/install; the
selector launch file resolves via SENTRY_HERO_BRINGUP_LAUNCH_DIR — all
resolved by scripts/ws_paths.py). Verifies every lio_backend value: exactly
one backend node and one /localization/odometry publisher for each enabled
backend, nothing for disabled, and a nonzero exit before node activation for
unknown values.
"""

from __future__ import annotations

import os
import subprocess
import sys
import time

from ws_paths import WorkspacePathError, bringup_launch_file, install_root

try:
    SUPER_INSTALL = install_root("SENTRY_SUPER_LIO_INSTALL")
    SPL_INSTALL = install_root("SENTRY_SMALL_POINT_LIO_INSTALL")
    LAUNCH = str(bringup_launch_file(
        "lio_bringup.launch.py", [SUPER_INSTALL, SPL_INSTALL]))
    SOURCE = [
        "source", "/opt/ros/jazzy/setup.bash", "&&",
        "source", f"{SUPER_INSTALL}/setup.bash", "&&",
        "source", f"{SPL_INSTALL}/setup.bash", "&&",
    ]
except WorkspacePathError as error:
    print(f"lio selector gate: FAIL: {error}", file=sys.stderr)
    raise SystemExit(2) from None


def env() -> dict[str, str]:
    result = dict(os.environ)
    kept = [
        entry for entry in result.get("LD_LIBRARY_PATH", "").split(":")
        if entry and "/opt/MVS" not in entry
    ]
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


def run_backend(backend: str) -> list[str]:
    problems: list[str] = []
    launch = subprocess.Popen(
        ["bash", "-c", " ".join(SOURCE) + " "
         f"ros2 launch {LAUNCH} lio_backend:={backend}"],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=env(),
        start_new_session=True,
    )
    expected_node = {
        "super_lio": "/super_lio",
        "small_point_lio": "/small_point_lio",
        "disabled": None,
    }[backend]
    try:
        if expected_node is None:
            time.sleep(5.0)
            code, nodes = sh("ros2 node list")
            if "/super_lio" in nodes or "/small_point_lio" in nodes:
                problems.append(f"{backend}: a backend node launched")
            return problems

        def node_up() -> bool:
            code, out = sh("ros2 node list")
            return code == 0 and expected_node in out

        if not wait_for(node_up, 30):
            out = launch.stdout.read() if launch.stdout else ""
            problems.append(f"{backend}: node did not appear: {out[-300:]}")
            return problems
        code, nodes = sh("ros2 node list")
        other = "/small_point_lio" if backend == "super_lio" else "/super_lio"
        if other in nodes:
            problems.append(f"{backend}: second backend {other} also running")
        code, info = sh("ros2 topic info /localization/odometry")
        if "Publisher count: 1" not in info:
            problems.append(f"{backend}: expected exactly one odometry publisher: {info.strip()}")
        code, cloud = sh("ros2 topic info /localization/cloud_registered")
        if "Publisher count: 1" not in cloud:
            problems.append(f"{backend}: expected exactly one cloud publisher: {cloud.strip()}")
        code, hw = sh("ros2 node list")
        if "hardware_bridge" in hw:
            problems.append(f"{backend}: selector must not launch hardware_bridge")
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
    deadline = time.time() + 10
    while time.time() < deadline:
        code, nodes = sh("ros2 node list")
        if code == 0 and "/super_lio" not in nodes and "/small_point_lio" not in nodes:
            break
        time.sleep(0.5)
    else:
        problems.append(f"{backend}: backend node still running after shutdown")
    sh("ros2 daemon stop || true")
    time.sleep(2.0)
    return problems


def run_unknown() -> list[str]:
    problems: list[str] = []
    result = subprocess.run(
        ["bash", "-c", " ".join(SOURCE) + " "
         f"timeout 25 ros2 launch {LAUNCH} lio_backend:=both"],
        capture_output=True, text=True, timeout=60, env=env(),
    )
    combined = result.stdout + result.stderr
    if result.returncode == 0:
        problems.append("unknown backend exited zero")
    if "unsupported lio_backend" not in combined:
        problems.append("unknown backend did not report the validation error")
    code, nodes = sh("ros2 node list")
    if "/super_lio" in nodes or "/small_point_lio" in nodes:
        problems.append("unknown backend activated a node")
    return problems


def main() -> int:
    problems: list[str] = []
    for backend in ("super_lio", "small_point_lio", "disabled"):
        problems += run_backend(backend)
    problems += run_unknown()
    if problems:
        for problem in problems:
            print(f"lio selector: FAIL: {problem}", file=sys.stderr)
        return 1
    print("lio selector: PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
