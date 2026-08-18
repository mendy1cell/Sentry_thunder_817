#!/usr/bin/env python3
"""Runtime graph gates for every Task 4 bringup mode.

Requires sourced ROS Jazzy plus installed sentry_hardware_bridge,
fake_vel_transform, super_lio, small_point_lio, sentry_bench_nodes, and
hero2025_nav_bringup. Verifies the exact contract node set and topic
ownership per mode, the bench PTY policy, and the hardware_smoke fail-closed
profile rejection.

Workspace locations resolve through scripts/ws_paths.py: install tree via
SENTRY_MATRIX_INSTALL (or SENTRY_WS_INSTALL, default <SENTRY_WS_ROOT or the
scripts/ parent>/install) and the launch file via
SENTRY_HERO_BRINGUP_LAUNCH_DIR (default the hero2025_nav_bringup source or
installed share tree). An invalid path exits 2 with a diagnostic naming it.
"""

from __future__ import annotations

import os
import pty
import re
import subprocess
import sys
import tempfile
import time

from ws_paths import WorkspacePathError, bringup_launch_file, install_root


def _resolve_paths() -> tuple[str, list[str]]:
    installs = [install_root("SENTRY_MATRIX_INSTALL")]
    launch = str(bringup_launch_file("modes_launch.py", installs))
    source = ["source", "/opt/ros/jazzy/setup.bash"]
    for install in installs:
        source += ["&&", "source", f"{install}/setup.bash"]
    source += ["&&"]
    return launch, source


try:
    LAUNCH, SOURCE = _resolve_paths()
except WorkspacePathError as error:
    print(f"modes gate: FAIL: {error}", file=sys.stderr)
    raise SystemExit(2) from None

SMOKE_DOMAIN_ID = str(100 + os.getpid() % 100)


def env() -> dict[str, str]:
    result = dict(os.environ)
    result["ROS_DOMAIN_ID"] = SMOKE_DOMAIN_ID
    kept = [
        entry for entry in result.get("LD_LIBRARY_PATH", "").split(":")
        if entry and "/opt/MVS" not in entry
    ]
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


def nodes() -> list[str]:
    code, out = sh("ros2 node list")
    return out.splitlines() if code == 0 else []


def stop_daemon_and_wait() -> None:
    sh("ros2 daemon stop || true")
    time.sleep(2.0)


def run_mode(mode: str, extra_args: str = "", expect: tuple[str, ...] = (),
             expect_absent: tuple[str, ...] = (),
             expect_fail: bool = False,
             output_must_contain: str = "",
             check=None) -> list[str]:
    problems: list[str] = []
    command = f"timeout 30 ros2 launch {LAUNCH} mode:={mode} {extra_args}"
    output_file = tempfile.NamedTemporaryFile(mode="w+", delete=False)
    output_path = output_file.name
    launch = subprocess.Popen(
        ["bash", "-c", " ".join(SOURCE) + " " + command],
        stdout=output_file, stderr=subprocess.STDOUT, text=True, env=env(),
        start_new_session=True,
    )
    try:
        def nodes_up() -> bool:
            current = nodes()
            return all(name in current for name in expect)

        if not wait_for(nodes_up, 25):
            if not expect_fail:
                output_file.flush()
                with open(output_path) as stream:
                    captured = stream.read()
                problems.append(
                    f"{mode}: expected nodes {expect} not reached: "
                    f"{captured[-800:]}"
                )
        else:
            current = nodes()
            for absent in expect_absent:
                if absent in current:
                    problems.append(f"{mode}: forbidden node {absent} present")
            if output_must_contain:
                output_file.flush()
                with open(output_path) as stream:
                    captured = stream.read()
                if output_must_contain not in captured:
                    problems.append(
                        f"{mode}: output missing {output_must_contain!r}")
            if check is not None:
                problems += check()
        if expect_fail:
            try:
                launch.wait(timeout=15)
            except subprocess.TimeoutExpired:
                problems.append(f"{mode}: expected launch failure did not occur")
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
        output_file.close()
        os.unlink(output_path)
    stop_daemon_and_wait()
    return problems


def run_unknown() -> list[str]:
    result = subprocess.run(
        ["bash", "-c", " ".join(SOURCE) + " "
         f"timeout 25 ros2 launch {LAUNCH} mode:=rose"],
        capture_output=True, text=True, timeout=60, env=env(),
    )
    problems: list[str] = []
    combined = result.stdout + result.stderr
    if result.returncode == 0:
        problems.append("unknown mode exited zero")
    if "unsupported mode" not in combined:
        problems.append("unknown mode did not report validation error")
    stop_daemon_and_wait()
    return problems


def run_bench_loopback() -> list[str]:
    master, slave = pty.openpty()
    problems: list[str] = []
    try:
        def chassis_contract() -> list[str]:
            code, info = sh("ros2 topic info /control/chassis_cmd_vel")
            problems = ([] if "Publisher count: 1" in info and
                        "Subscription count: 1" in info
                        else ["bench: expected one chassis publisher + one subscriber"])
            _, echo = sh(
                "timeout 10 ros2 topic echo /control/chassis_cmd_vel --field linear.x"
            )
            values = [
                float(match) for match in re.findall(
                    r"-?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?", echo)
            ]
            if not any(abs(value) > 1e-9 for value in values):
                problems.append(
                    "bench: no nonzero /control/chassis_cmd_vel.linear.x within 10 s "
                    "(fixture reference chain not exercisable)")
            spin_code, _ = sh(
                "timeout 5 ros2 topic pub --once /control/spin_cmd "
                "example_interfaces/msg/Float32 '{data: 0.5}'"
            )
            if spin_code != 0:
                return problems + ["bench: spin publisher could not match a subscriber"]
            _, spin_echo = sh(
                "timeout 5 ros2 topic echo /control/chassis_cmd_vel --field angular.z"
            )
            spin_values = [
                float(match) for match in re.findall(
                    r"-?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?", spin_echo)
            ]
            if not any(abs(value - 0.5) < 1e-6 for value in spin_values):
                problems.append(
                    "bench: spin update did not reach /control/chassis_cmd_vel.angular.z"
                )
            return problems

        problems += run_mode(
            "bench_loopback",
            extra_args=f"device_path:=/dev/pts/{os.ttyname(slave).split('/')[-1]}",
            expect=("/test_command_source", "/fake_vel_transform",
                    "/hardware_bridge"),
            expect_absent=("/super_lio", "/small_point_lio"),
            check=chassis_contract,
        )
    finally:
        os.close(master)
        os.close(slave)
    return problems


def main() -> int:
    problems: list[str] = []

    def odometry_publisher() -> list[str]:
        code, info = sh("ros2 topic info /localization/odometry")
        return ([] if "Publisher count: 1" in info
                else ["super_lio: expected one odometry publisher"])

    def tf_static_publisher() -> list[str]:
        code, tf = sh("ros2 topic info /tf_static")
        code2, nodes = sh("ros2 node list")
        problems = []
        if "Publisher count: 2" not in tf:
            problems.append("replay: expected two /tf_static publishers "
                            "(robot_state_publisher + map_odom_identity)")
        if "/map_odom_identity" not in nodes:
            problems.append("replay: map_odom_identity node missing")
        return problems

    def bench_chassis() -> list[str]:
        code, info = sh("ros2 topic info /control/chassis_cmd_vel")
        return ([] if "Publisher count: 1" in info and
                "Subscription count: 1" in info
                else ["bench: expected one chassis publisher + one subscriber"])

    problems += run_mode("super_lio", expect=("/super_lio",),
                         expect_absent=("/small_point_lio", "/hardware_bridge"),
                         check=odometry_publisher)
    stop_daemon_and_wait()

    problems += run_mode("small_point_lio", expect=("/small_point_lio",),
                         expect_absent=("/super_lio", "/hardware_bridge"))
    stop_daemon_and_wait()

    problems += run_mode("replay",
                         expect=("/replay_source", "/super_lio",
                                 "/robot_state_publisher"),
                         expect_absent=("/hardware_bridge",
                                        "/fake_vel_transform"),
                         check=tf_static_publisher)
    stop_daemon_and_wait()

    problems += run_bench_loopback()

    problems += run_mode(
        "hardware_smoke",
        expect=("/super_lio",),
        expect_absent=("/hardware_bridge", "/fake_vel_transform"),
        output_must_contain="rejected",
    )

    problems += run_mode("disabled",
                         expect_absent=("/super_lio", "/small_point_lio",
                                        "/hardware_bridge",
                                        "/fake_vel_transform",
                                        "/robot_state_publisher"))
    problems += run_unknown()

    if problems:
        for problem in problems:
            print(f"modes gate: FAIL: {problem}", file=sys.stderr)
        return 1
    print("modes gate: PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
