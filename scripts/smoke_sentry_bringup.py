#!/usr/bin/env python3
"""Runtime graph gate for the unified top-level bringup (task 9).

Requires sourced ROS Jazzy plus the installed unified workspace. Asserts,
per top-level mode of ``sentry_bringup.launch.py``:

    - default no-argument selection launches ZERO nodes (safe state);
    - an invalid mode name fails the launch with an explicit error;
    - vision_standalone without device_path refuses to start, and with a
      PTY device it runs rm_serial_driver while hardware_bridge never
      appears (no bridge serial);
    - integrated without device_path maps to hardware_smoke and REFUSES to
      start the bridge without a validated profile (fail-closed before any
      serial open); its auto-composed vision seam must be ALIVE: the
      autoaim_tracker fusion node stays up (F2 B1: it used to die silently
      on the un-plumbed mask-id defaults);
    - integrated with mask_id_enabled:=true but no color-map paths still
      FAILS CLOSED loudly: autoaim_tracker exits with the MaskID FATAL
      instead of fabricating a color map;
    - integrated with a PTY device_path maps to bench_loopback semantics
      (command chain + decision layer behind the bridge);
    - sim launches the gz arena with NO physical-serial node of any kind.

Workspace locations resolve through scripts/ws_paths.py (see smoke_modes).
An invalid path exits 2 with a diagnostic naming it.
"""

from __future__ import annotations

import os
import pty
import subprocess
import sys
import tempfile
import time

from ws_paths import WorkspacePathError, bringup_launch_file, install_root


def _resolve_paths() -> tuple[str, list[str]]:
    installs = [install_root("SENTRY_MATRIX_INSTALL")]
    launch = str(bringup_launch_file("sentry_bringup.launch.py", installs))
    source = ["source", "/opt/ros/jazzy/setup.bash"]
    for install in installs:
        source += ["&&", "source", f"{install}/setup.bash"]
    source += ["&&"]
    return launch, source


try:
    LAUNCH, SOURCE = _resolve_paths()
except WorkspacePathError as error:
    print(f"sentry_bringup gate: FAIL: {error}", file=sys.stderr)
    raise SystemExit(2) from None

SMOKE_DOMAIN_ID = str(100 + os.getpid() % 100)
LEAKED_NODE_PATTERN = (
    "fake_vel_transform_node|hardware_bridge|test_command_source|"
    "replay_source|rm_serial_driver_node|referee_adapter|decision_node|"
    "tovision_adapter|target_adapter_node|autoaim_tracker_node|"
    "bench_reference_source|gz_sim|ros_gz_sim|parameter_bridge"
)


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
    sh(f"pkill -f '{LEAKED_NODE_PATTERN}' 2>/dev/null || true", timeout=15)
    time.sleep(2.0)


def run_mode(mode_arg: str, expect: tuple[str, ...] = (),
             expect_absent: tuple[str, ...] = (),
             output_must_contain: str = "", settle_seconds: float = 0.0,
             check=None) -> tuple[list[str], str]:
    problems: list[str] = []
    command = f"timeout 120 ros2 launch {LAUNCH} {mode_arg}".strip()
    output_file = tempfile.NamedTemporaryFile(mode="w+", delete=False)
    output_path = output_file.name
    launch = subprocess.Popen(
        ["bash", "-c", " ".join(SOURCE) + " " + command],
        stdout=output_file, stderr=subprocess.STDOUT, text=True, env=env(),
        start_new_session=True,
    )
    captured = ""
    try:
        def nodes_up() -> bool:
            current = nodes()
            return all(name in current for name in expect)

        reached = wait_for(nodes_up, 90)
        if settle_seconds:
            time.sleep(settle_seconds)
        output_file.flush()
        with open(output_path) as stream:
            captured = stream.read()
        if not reached and expect:
            # output_must_contain must never mask a missing node-set failure
            problems.append(
                f"[{mode_arg or 'no-arg'}]: expected nodes {expect} not "
                f"reached: {captured[-600:]}"
            )
        current = nodes()
        for absent in expect_absent:
            if absent in current:
                problems.append(
                    f"[{mode_arg or 'no-arg'}]: forbidden node {absent} present")
        if output_must_contain and output_must_contain not in captured:
            problems.append(
                f"[{mode_arg or 'no-arg'}]: output missing "
                f"{output_must_contain!r}: {captured[-600:]}"
            )
        if check is not None:
            problems += check()
    finally:
        try:
            os.killpg(os.getpgid(launch.pid), 15)
        except ProcessLookupError:
            pass
        try:
            launch.wait(timeout=15)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(os.getpgid(launch.pid), 9)
            except ProcessLookupError:
                pass
            launch.kill()
        output_file.close()
        os.unlink(output_path)
    stop_daemon_and_wait()
    return problems, captured


def run_launch_exit(mode_arg: str, must_contain: str) -> list[str]:
    result = subprocess.run(
        ["bash", "-c", " ".join(SOURCE) + f" timeout 30 ros2 launch {LAUNCH} {mode_arg}"],
        capture_output=True, text=True, timeout=60, env=env(),
    )
    combined = result.stdout + result.stderr
    problems: list[str] = []
    if result.returncode == 0:
        problems.append(f"[{mode_arg}]: expected nonzero exit, got 0")
    if must_contain not in combined:
        problems.append(f"[{mode_arg}]: output missing {must_contain!r}")
    stop_daemon_and_wait()
    return problems


def main() -> int:
    problems: list[str] = []

    def zero_nodes() -> list[str]:
        return ([] if nodes() == []
                else [f"no-arg default: expected zero nodes, got {nodes()}"])

    problems += run_mode("", check=zero_nodes, settle_seconds=8.0)[0]

    problems += run_launch_exit("mode:=integratedx",
                                "unsupported top-level mode")
    problems += run_launch_exit("mode:=vision_standalone",
                                "requires an explicit device_path")
    problems += run_launch_exit("mode:=sim device_path:=/dev/pts/3",
                                "sim opens no physical serial")

    master, slave = pty.openpty()
    try:
        slave_path = f"/dev/pts/{os.ttyname(slave).split('/')[-1]}"
        problems += run_mode(
            f"mode:=vision_standalone device_path:={slave_path}",
            expect=("/rm_serial_driver",),
            expect_absent=("/hardware_bridge", "/fake_vel_transform",
                           "/super_lio", "/decision_node"),
        )[0]

        problems += run_mode(
            "mode:=integrated",
            expect=("/super_lio", "/autoaim_tracker"),
            expect_absent=("/hardware_bridge", "/fake_vel_transform",
                           "/rm_serial_driver"),
            output_must_contain="rejected",
        )[0]

        # F2 B1 fail-closed probe: mask enabled without profile-backed
        # color-map paths must kill autoaim_tracker loudly, never start it
        # with a fabricated map.
        problems += run_mode(
            "mode:=integrated mask_id_enabled:=true",
            expect=("/super_lio",),
            expect_absent=("/autoaim_tracker",),
            output_must_contain=(
                "MaskID filtering is enabled but color-map inputs are "
                "not set"),
        )[0]

        problems += run_mode(
            f"mode:=integrated device_path:={slave_path}",
            expect=("/test_command_source", "/fake_vel_transform",
                    "/hardware_bridge", "/referee_adapter", "/decision_node",
                    "/tovision_adapter"),
            expect_absent=("/super_lio", "/rm_serial_driver"),
        )[0]
    finally:
        os.close(master)
        os.close(slave)

    problems += run_mode(
        "mode:=sim",
        expect=("/test_command_source", "/gz_navigation_bridge"),
        expect_absent=("/hardware_bridge", "/rm_serial_driver",
                       "/fake_vel_transform"),
    )[0]

    if problems:
        for problem in problems:
            print(f"sentry_bringup gate: FAIL: {problem}", file=sys.stderr)
        return 1
    print("sentry_bringup gate: PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
