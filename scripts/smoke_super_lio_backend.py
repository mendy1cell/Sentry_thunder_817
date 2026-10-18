#!/usr/bin/env python3
"""Runtime smoke for the Super-LIO normalized backend (launch-level).

Requires a sourced ROS Jazzy environment and the built super_lio install
(SENTRY_LIO_INSTALL, SENTRY_WS_INSTALL, or <SENTRY_WS_ROOT or the scripts/
parent>/install — resolved by scripts/ws_paths.py). Verifies:
node starts, normalized output remaps and services exist, disabled backend
launches nothing, and the livox input path is compiled by default
(explicit -DSENTRY_LIVOX_DRIVER=OFF builds still fail closed).
"""

from __future__ import annotations

import os
import subprocess
import sys
import time

from ws_paths import WorkspacePathError, install_root

try:
    INSTALL = install_root("SENTRY_LIO_INSTALL")
    SOURCE = ["source", "/opt/ros/jazzy/setup.bash", "&&", "source", f"{INSTALL}/setup.bash", "&&"]
except WorkspacePathError as error:
    print(f"super_lio smoke: FAIL: {error}", file=sys.stderr)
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


def main() -> int:
    launch = subprocess.Popen(
        ["bash", "-c", " ".join(SOURCE) + " "
         "ros2 launch super_lio hero_super_lio.launch.py backend:=enabled"],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=env(),
        start_new_session=True,
    )
    problems: list[str] = []
    try:
        def node_up() -> bool:
            code, out = sh("ros2 node list")
            return code == 0 and "/super_lio" in out

        if not wait_for(node_up, 30):
            problems.append("node did not appear")
        else:
            code, topics = sh("ros2 topic list -t")
            for topic in ("/localization/odometry", "/localization/cloud_registered"):
                if topic not in topics:
                    problems.append(f"missing remapped topic {topic}")
            if "/sensors/lidar" not in topics or "/sensors/imu" not in topics:
                problems.append("missing normalized sensor subscriptions")
            code, services = sh("ros2 service list")
            for service in ("/localization/save_map", "/localization/reset"):
                if service not in services:
                    problems.append(f"missing service {service}")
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
        if code == 0 and "/super_lio" not in nodes:
            break
        time.sleep(0.5)
    else:
        problems.append("enabled node still running after shutdown")
    sh("ros2 daemon stop || true")

    code, out = sh(
        "timeout 20 ros2 launch super_lio hero_super_lio.launch.py backend:=disabled"
    )
    if code != 0 or "no sensor input opened" not in out:
        problems.append("disabled mode did not log and exit cleanly")
    code, after = sh("ros2 node list")
    if "/super_lio" in after:
        problems.append("disabled mode left a node running")

    # The default build now compiles the livox input path (SENTRY_LIVOX_DRIVER
    # defaults ON), so a LIVOX lidar_type request must NOT hit the fail-closed
    # branch: the node subscribes to the livox CustomMsg topic and stays alive
    # until `timeout` kills it (exit 124). The fail-closed branch still works:
    # a package explicitly rebuilt with -DSENTRY_LIVOX_DRIVER=OFF throws
    # "livox input path not compiled" from ROSWrapper.cpp:332-337 instead.
    code, out = sh(
        "timeout 20 ros2 run super_lio super_lio_node --ros-args -p lio.sensor.lidar_type:=1 "
        "-p lio.ros.lidar_topic:=/sensors/lidar -p lio.ros.imu_topic:=/sensors/imu"
    )
    if "livox input path not compiled" in out:
        problems.append("LIVOX path not compiled (default build should include it)")
    elif code != 124:
        problems.append(f"LIVOX node exited early (code {code}); expected to stay alive until timeout")

    if problems:
        for problem in problems:
            print(f"super_lio smoke: FAIL: {problem}", file=sys.stderr)
        return 1
    print("super_lio smoke: PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
