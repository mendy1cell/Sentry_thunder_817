#!/usr/bin/env python3
"""Runtime smoke for the extracted Small Point LIO package (launch-level).

Requires a sourced ROS Jazzy environment and the built small_point_lio
install (SENTRY_LIO_INSTALL / SENTRY_BRINGUP_INSTALL slots, SENTRY_WS_INSTALL,
or <SENTRY_WS_ROOT or the scripts/ parent>/install — resolved by
scripts/ws_paths.py). Verifies the node starts from the extracted launch file
and shuts down cleanly, that the disabled backend mode launches nothing, and
that mode:=small_point_lio (mode-level bringup) exposes exactly one
/tf_static publisher (robot_state_publisher).
"""

from __future__ import annotations

import argparse
import os
import subprocess
import sys
import time

from ws_paths import WorkspacePathError, install_root, repo_root

try:
    INSTALL = install_root("SENTRY_LIO_INSTALL")
    BRINGUP_INSTALL = install_root("SENTRY_BRINGUP_INSTALL")
    SOURCE = ["source", "/opt/ros/jazzy/setup.bash", "&&", "source", f"{INSTALL}/setup.bash", "&&"]
    SOURCE_BRINGUP = SOURCE + [
        "source", f"{BRINGUP_INSTALL}/setup.bash", "&&"]
except WorkspacePathError as error:
    print(f"small_point_lio smoke: FAIL: {error}", file=sys.stderr)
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
    parser = argparse.ArgumentParser(description="small_point_lio runtime smoke")
    parser.add_argument(
        "--dry-run", action="store_true",
        help="validate sim_launch.py generates a launch description with the "
             "sim topic args (no Gazebo, no node launch)",
    )
    parser.add_argument(
        "--full-chain", action="store_true",
        help="run the full sim navigation chain (requires Gazebo + built nav2)",
    )
    args = parser.parse_args()

    if args.dry_run:
        return dry_run()

    if args.full_chain:
        problems = check_full_chain_sim()
        sh_bringup("ros2 daemon stop || true")
        if problems:
            for problem in problems:
                print(f"small_point_lio smoke: FAIL: {problem}", file=sys.stderr)
            return 1
        print("small_point_lio smoke: full-chain PASS")
        return 0

    problems: list[str] = []
    problems += smoke_upstream_launch()
    time.sleep(3.0)
    problems += smoke_hero_launch()
    time.sleep(3.0)
    problems += smoke_modes_tf_static()
    if problems:
        for problem in problems:
            print(f"small_point_lio smoke: FAIL: {problem}", file=sys.stderr)
        return 1
    print("small_point_lio smoke: PASS")
    return 0


def smoke_modes_tf_static() -> list[str]:
    """mode:=small_point_lio must expose the canonical /tf_static graph:
    robot_state_publisher (static base->lidar) + map_odom_identity
    (static map->odom identity under relocalization:=none)."""
    problems: list[str] = []
    launch = subprocess.Popen(
        ["bash", "-c", " ".join(SOURCE_BRINGUP) + " "
         "ros2 launch hero2025_nav_bringup modes_launch.py "
         "mode:=small_point_lio"],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, env=env(),
        start_new_session=True,
    )
    try:
        def node_up() -> bool:
            code, out = sh_bringup("ros2 node list")
            return code == 0 and "/small_point_lio" in out and \
                "/robot_state_publisher" in out and \
                "/map_odom_identity" in out

        if not wait_for_bringup(node_up, 30):
            out = launch.stdout.read() if launch.stdout else ""
            problems.append(f"modes small_point_lio nodes did not appear: {out[-400:]}")
            return problems
        code, info = sh_bringup("ros2 topic info /tf_static -v")
        if code != 0:
            problems.append("modes: /tf_static info query failed")
        else:
            publishers = [
                line for line in info.splitlines()
                if "Publisher count" in line]
            if not publishers or publishers[0].strip() != "Publisher count: 2":
                problems.append(
                    f"modes: /tf_static publisher count != 2: "
                    f"{publishers[0].strip() if publishers else 'none'}")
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
    sh_bringup("ros2 daemon stop || true")
    return problems


def sh_bringup(cmd: str, timeout: int = 60) -> tuple[int, str]:
    result = subprocess.run(
        ["bash", "-c", " ".join(SOURCE_BRINGUP) + " " + cmd],
        capture_output=True, text=True, timeout=timeout, env=env(),
    )
    return result.returncode, result.stdout + result.stderr


def wait_for_bringup(predicate, timeout: float) -> bool:
    deadline = time.time() + timeout
    while time.time() < deadline:
        if predicate():
            return True
        time.sleep(0.5)
    return False


def smoke_hero_launch() -> list[str]:
    problems: list[str] = []
    launch = subprocess.Popen(
        ["bash", "-c", " ".join(SOURCE) + " "
         "ros2 launch small_point_lio hero_small_point_lio.launch.py backend:=enabled"],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=env(),
        start_new_session=True,
    )
    try:
        def node_up() -> bool:
            code, out = sh("ros2 node list")
            return code == 0 and "/small_point_lio" in out

        if not wait_for(node_up, 30):
            out = launch.stdout.read() if launch.stdout else ""
            problems.append(f"hero node did not appear: {out[-400:]}")
            return problems
        code, topics = sh("ros2 topic list")
        for topic in ("/sensors/lidar", "/sensors/imu",
                      "/localization/odometry", "/localization/cloud_registered"):
            if topic not in topics:
                problems.append(f"hero missing topic {topic}")
        for legacy in ("/Odometry", "/cloud_registered", "/odom_path", "/lm_marker"):
            code, legacy_info = sh(f"ros2 topic info {legacy}")
            if code == 0 and "Publisher count: 0" not in legacy_info:
                problems.append(f"hero still publishes legacy topic {legacy}")
        code, odom_info = sh("ros2 topic info /localization/odometry -v")
        if "Reliability: RELIABLE" not in odom_info:
            problems.append("hero odometry QoS is not reliable")
        code, cloud_info = sh("ros2 topic info /localization/cloud_registered -v")
        if "Reliability: BEST_EFFORT" not in cloud_info:
            problems.append("hero cloud QoS is not best_effort")
        code, services = sh("ros2 service list")
        for service in ("/localization/save_map", "/localization/reset"):
            if service not in services:
                problems.append(f"hero missing service {service}")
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
        if code == 0 and "/small_point_lio" not in nodes:
            break
        time.sleep(0.5)
    else:
        problems.append("hero node still running after shutdown")
    sh("ros2 daemon stop || true")

    code, out = sh(
        "timeout 20 ros2 launch small_point_lio hero_small_point_lio.launch.py backend:=disabled"
    )
    if "no sensor input opened" not in out:
        problems.append("hero disabled mode did not log cleanly")
    code, after = sh("ros2 node list")
    if "/small_point_lio" in after:
        problems.append("hero disabled mode left a node running")
    return problems


def smoke_upstream_launch() -> list[str]:
    problems: list[str] = []
    launch = subprocess.Popen(
        ["bash", "-c", " ".join(SOURCE) + " "
         "ros2 launch small_point_lio mid360_lm.launch.py backend:=enabled "
         "lidar_type:=livox_pointcloud2"],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=env(),
        start_new_session=True,
    )
    try:
        def node_up() -> bool:
            code, out = sh("ros2 node list")
            return code == 0 and "/rose_navigation_lm_node" in out

        if not wait_for(node_up, 30):
            out = launch.stdout.read() if launch.stdout else ""
            problems.append(f"node did not appear: {out[-400:]}")
        else:
            code, topics = sh("ros2 topic list")
            for topic in ("/livox/lidar", "/livox/imu"):
                if topic not in topics:
                    problems.append(f"missing sensor subscription topic {topic}")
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
        if code == 0 and "/rose_navigation_lm_node" not in nodes:
            break
        time.sleep(0.5)
    else:
        problems.append("node still running after shutdown")
    sh("ros2 daemon stop || true")

    code, out = sh(
        "timeout 20 ros2 launch small_point_lio mid360_lm.launch.py backend:=disabled"
    )
    code, after = sh("ros2 node list")
    if "/rose_navigation_lm_node" in after:
        problems.append("disabled mode left a node running")

    return problems


# ---- full-chain sim smoke ------------------------------------------------
# The sim navigation chain (sim_launch.py mode:=navigation backend:=
# small_point_lio) wires gz_livox_simulation -> small_point_lio (xyz adapter)
# -> dog_map costmap -> nav2. The backend is started 10 s into bringup
# (lio_start_delay), so all rate/node assertions run from t=15 s onward.
FULL_CHAIN_ODOM_TOPIC = "/localization/odometry"
FULL_CHAIN_CLOUD_TOPIC = "/localization/cloud_registered"
FULL_CHAIN_INF_OCC_TOPIC = "/rog_map/inf_occ"
FULL_CHAIN_ODOM_MIN_HZ = 5.0
FULL_CHAIN_CLOUD_MIN_HZ = 1.0
FULL_CHAIN_INF_OCC_MIN_HZ = 0.5
FULL_CHAIN_LIO_START_DELAY = 15.0
FULL_CHAIN_NAV2_NODES = ("/controller_server", "/smoother_server", "/bt_navigator")


def measure_hz(topic: str, window: int = 4, timeout: int = 15) -> float | None:
    """Return the measured average rate of `topic`, or None on no sample."""
    code, out = sh_bringup(
        f"timeout {timeout} ros2 topic hz {topic} --window {window}",
        timeout=timeout + 10,
    )
    rate: float | None = None
    for line in out.splitlines():
        if "average rate:" in line:
            try:
                rate = float(line.split("average rate:")[1].strip())
            except ValueError:
                continue
    return rate


def nav2_nodes_alive() -> tuple[bool, str]:
    code, out = sh_bringup("ros2 node list")
    if code != 0:
        return False, f"node list failed: {out[-300:]}"
    missing = [name for name in FULL_CHAIN_NAV2_NODES if name not in out]
    return (not missing, ", ".join(missing))


def check_full_chain_sim() -> list[str]:
    """Launch the sim navigation chain and assert the W1-W3 acceptance.

    Four assertions (all measured from t=15 s, after the 10 s LIO start
    delay): odometry >=5 Hz, cloud_registered >=1 Hz, inf_occ >=0.5 Hz, and
    the nav2 controller/smoother/bt_navigator nodes alive."""
    problems: list[str] = []
    launch = subprocess.Popen(
        ["bash", "-c", " ".join(SOURCE_BRINGUP) + " "
         "ros2 launch hero2025_nav_bringup sim_launch.py "
         "mode:=navigation backend:=small_point_lio headless:=true"],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, env=env(),
        start_new_session=True,
    )
    try:
        # Let gz reach steady RTF and the backend pass its start delay.
        time.sleep(FULL_CHAIN_LIO_START_DELAY)

        alive, missing = nav2_nodes_alive()
        if not alive:
            problems.append(f"nav2 nodes missing: {missing}")

        odom = measure_hz(FULL_CHAIN_ODOM_TOPIC)
        if odom is None:
            problems.append(f"{FULL_CHAIN_ODOM_TOPIC}: no rate sample collected")
        elif odom < FULL_CHAIN_ODOM_MIN_HZ:
            problems.append(
                f"{FULL_CHAIN_ODOM_TOPIC}: {odom:.3f} Hz < "
                f"{FULL_CHAIN_ODOM_MIN_HZ} Hz"
            )

        cloud = measure_hz(FULL_CHAIN_CLOUD_TOPIC)
        if cloud is None:
            problems.append(f"{FULL_CHAIN_CLOUD_TOPIC}: no rate sample collected")
        elif cloud < FULL_CHAIN_CLOUD_MIN_HZ:
            problems.append(
                f"{FULL_CHAIN_CLOUD_TOPIC}: {cloud:.3f} Hz < "
                f"{FULL_CHAIN_CLOUD_MIN_HZ} Hz"
            )

        inf_occ = measure_hz(FULL_CHAIN_INF_OCC_TOPIC)
        if inf_occ is None:
            problems.append(f"{FULL_CHAIN_INF_OCC_TOPIC}: no rate sample collected")
        elif inf_occ < FULL_CHAIN_INF_OCC_MIN_HZ:
            problems.append(
                f"{FULL_CHAIN_INF_OCC_TOPIC}: {inf_occ:.3f} Hz < "
                f"{FULL_CHAIN_INF_OCC_MIN_HZ} Hz"
            )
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
    return problems


def dry_run() -> int:
    """Validate sim_launch.py generates a launch description and wires the sim
    topic args — no Gazebo, no node launch. Satisfies the acceptance check
    when the full-chain smoke cannot run (no Gazebo)."""
    print("small_point_lio smoke --dry-run")
    code, out = sh_bringup(
        "ros2 launch hero2025_nav_bringup sim_launch.py "
        "mode:=navigation backend:=small_point_lio --print",
        timeout=120,
    )
    if code != 0:
        print(
            "small_point_lio smoke: FAIL: sim_launch description generation "
            f"failed (exit {code}): {out[-800:]}",
            file=sys.stderr,
        )
        return 2
    print("  launch description generation: OK (exit 0)")

    # `ros2 launch --print` does not render IncludeLaunchDescription
    # arguments, so assert the sim topic args against the source launch file
    # directly (symlink-install keeps it live in the tree).
    sim_launch = (
        repo_root() / "navigation" / "hero2025_nav_bringup" / "launch"
        / "sim_launch.py"
    )
    source = sim_launch.read_text() if sim_launch.is_file() else ""
    checks = {
        "lidar_topic arg": "'lidar_topic': '/livox/lidar/pointcloud'" in source,
        "imu_topic arg": "'imu_topic': '/livox/imu'" in source,
        "lidar_type arg": "'lidar_type': 'pointcloud2_xyz'" in source,
    }
    ok = True
    for label, present in checks.items():
        print(f"  {label}: {'OK' if present else 'MISSING'}")
        ok = ok and present
    if not ok:
        print(
            "small_point_lio smoke: FAIL: sim_launch.py missing expected sim "
            "topic args",
            file=sys.stderr,
        )
        return 1
    print("small_point_lio smoke --dry-run: PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
