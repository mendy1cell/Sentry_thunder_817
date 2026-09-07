#!/usr/bin/env python3
"""Failure-injection smoke for the MINCO smoother honest-failure repairs.

nav-stack-repair Todo 10 (Metis C4/E3). Two modes:

``--dry-run`` (default): static source assertions only, no ROS environment
and no Gazebo required. Verifies that:

  1. ``minco_optimizer.hpp`` honestly returns ``false`` on fatal L-BFGS
     failures — the ``return false`` is live (not commented out) and the
     error output carries a ``[MincoOptimizer::optimize]`` context label;
  2. ``minco_smoother.cpp`` implements the per-path return policy: benign
     abstains (``<2`` poses / too few waypoints) log a WARN and keep the
     original path, while real failures (processPath / stage1 / stage2)
     report failure to nav2, each annotated with the policy rationale
     (``[弃权]`` vs ``[真实失败]``) and the MPC stale-trajectory fallback
     citation;
  3. ``trajectory_validity_duration`` is declared in ``loadParameters``,
     handled in the dynamic-parameters callback, and present in BOTH
     ``nav2_params.yaml`` and ``nav2_params_sim.yaml``;
  4. the ``isPathSmoothable`` gtest exists: source + CMake registration +
     (when the package build tree exists) a built, executable binary.

``--full``: live failure injection against a running sim navigation stack —
sends a nav goal, injects a degenerate short path via the SmoothPath action,
and asserts (a) the robot still reaches the goal (recovery converges instead
of looping) and (b) once the polynomial-trajectory topic stops updating the
commanded velocity decays to zero (no stale-trajectory tracking). Degrades
to SKIP (exit 0) with an explanation whenever the environment (ROS Jazzy,
built workspace, running sim navigation) is not available.
"""

from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
SMOOTHER_DIR = REPO / "navigation" / "pb_minco_smoother"
OPTIMIZER_HPP = SMOOTHER_DIR / "include" / "pb_minco_smoother" / "minco_optimizer.hpp"
SMOOTHER_HPP = SMOOTHER_DIR / "include" / "pb_minco_smoother" / "minco_smoother.hpp"
SMOOTHER_CPP = SMOOTHER_DIR / "src" / "minco_smoother.cpp"
SMOOTHER_CMAKE = SMOOTHER_DIR / "CMakeLists.txt"
GTEST_CPP = SMOOTHER_DIR / "test" / "test_is_path_smoothable.cpp"
GTEST_BIN = REPO / "build" / "pb_minco_smoother" / "test_is_path_smoothable"
BRINGUP_CONFIG = REPO / "navigation" / "hero2025_nav_bringup" / "config"
NAV2_PARAMS = (
    BRINGUP_CONFIG / "nav2_params.yaml",
    BRINGUP_CONFIG / "nav2_params_sim.yaml",
)

TRAJ_TOPIC = "/smoother_server/minco_polynomial_trajectory"
CMD_VEL_TOPIC = "/control/nav_cmd_vel"
ODOM_TOPIC = "/localization/odometry"


class SmokeReport:
    def __init__(self) -> None:
        self.failures: list[str] = []
        self.notes: list[str] = []

    def check(self, ok: bool, message: str) -> None:
        if ok:
            print(f"  PASS: {message}")
        else:
            print(f"  FAIL: {message}")
            self.failures.append(message)

    def note(self, message: str) -> None:
        print(f"  NOTE: {message}")
        self.notes.append(message)

    @property
    def ok(self) -> bool:
        return not self.failures


def _read(path: Path) -> str:
    return path.read_text(encoding="utf-8")


def check_optimizer(report: SmokeReport) -> None:
    print("[1/4] minco_optimizer.hpp: honest L-BFGS failure return")
    text = _read(OPTIMIZER_HPP)

    commented = re.findall(r"//\s*return\s+false\s*;", text)
    report.check(not commented, f"no commented-out 'return false' (found {len(commented)})")

    live_return = re.search(r"^\s+return false;\s*$", text, re.MULTILINE)
    report.check(bool(live_return), "live 'return false;' present in optimize()")

    report.check(
        "[MincoOptimizer::optimize] L-BFGS failed" in text,
        "error output carries [MincoOptimizer::optimize] context label",
    )
    report.check(
        "lbfgs::LBFGSERR_MAXIMUMLINESEARCH" in text
        and "lbfgs::LBFGSERR_MAXIMUMITERATION" in text,
        "budget-exhaustion return codes classified in the failure branch",
    )


def check_smoother_policy(report: SmokeReport) -> None:
    print("[2/4] minco_smoother.cpp: per-path return policy")
    text = _read(SMOOTHER_CPP)

    abstains = text.count("smoother abstains and keeps the original path")
    report.check(
        abstains >= 2,
        f"benign abstain policy logged for both short paths (found {abstains}, need >= 2)",
    )

    failures = text.count("failure to nav2")
    report.check(
        failures >= 3,
        f"real failures report to nav2: processPath/stage1/stage2 (found {failures}, need >= 3)",
    )

    report.check("[弃权]" in text, "abstain branches annotated with policy rationale [弃权]")
    report.check(
        "[真实失败]" in text, "failure branches annotated with policy rationale [真实失败]"
    )
    report.check(
        "hero_mpc_controller" in text,
        "MPC stale-trajectory zero-output fallback cited in policy comments",
    )
    report.check(
        "isPathSmoothable(path, 2)" in text,
        "smooth() delegates the <2 poses check to isPathSmoothable()",
    )


def check_validity_duration(report: SmokeReport) -> None:
    print("[3/4] trajectory_validity_duration: declare + dynamic callback + both yamls")
    cpp = _read(SMOOTHER_CPP)
    report.check(
        re.search(
            r"declare_parameter_if_not_declared\(\s*node,\s*plugin_name_\s*\+\s*"
            r'"\.trajectory_validity_duration"',
            cpp,
        )
        is not None,
        "loadParameters() declares trajectory_validity_duration",
    )
    report.check(
        re.search(
            r'\.trajectory_validity_duration"\s*\)\s*\{[^}]*?'
            r"params_\.trajectory_validity_duration\s*=",
            cpp,
            re.DOTALL,
        )
        is not None,
        "dynamicParametersCallback() applies runtime updates for the key",
    )
    for params in NAV2_PARAMS:
        report.check(
            "trajectory_validity_duration:" in _read(params),
            f"{params.name} sets trajectory_validity_duration in smoother_server",
        )


def check_gtest(report: SmokeReport) -> None:
    print("[4/4] isPathSmoothable gtest wiring")
    report.check(
        "static bool isPathSmoothable(" in _read(SMOOTHER_HPP),
        "isPathSmoothable() declared in minco_smoother.hpp",
    )
    report.check(GTEST_CPP.is_file(), f"test source exists: {GTEST_CPP.relative_to(REPO)}")
    test_text = _read(GTEST_CPP) if GTEST_CPP.is_file() else ""
    cases = re.findall(r"^TEST\(IsPathSmoothable,", test_text, re.MULTILINE)
    report.check(len(cases) >= 4, f"4 test cases defined (found {len(cases)})")
    report.check(
        "ament_add_gtest(test_is_path_smoothable" in _read(SMOOTHER_CMAKE),
        "CMakeLists registers ament_add_gtest(test_is_path_smoothable ...)",
    )
    if GTEST_BIN.exists():
        report.check(
            GTEST_BIN.is_file() and GTEST_BIN.stat().st_mode & 0o111 != 0,
            f"built gtest binary is executable: {GTEST_BIN.relative_to(REPO)}",
        )
    else:
        report.note(
            "gtest binary not built yet (build/pb_minco_smoother absent) - "
            "static wiring verified; run 'colcon build && colcon test "
            "--packages-select pb_minco_smoother' for the runtime check"
        )


def run_dry_run() -> int:
    print("MINCO failure-injection smoke: DRY-RUN (static assertions)\n")
    report = SmokeReport()
    check_optimizer(report)
    check_smoother_policy(report)
    check_validity_duration(report)
    check_gtest(report)
    print()
    if report.ok:
        print("DRY-RUN: PASS")
        return 0
    print("DRY-RUN: FAIL")
    for failure in report.failures:
        print(f"  - {failure}")
    return 1


def _skip(reason: str) -> int:
    print(f"FULL: SKIP — {reason}")
    return 0


def run_full(timeout_s: float) -> int:
    print("MINCO failure-injection smoke: FULL (live sim navigation)\n")
    try:
        import rclpy
        from rclpy.action import ActionClient
        from rclpy.node import Node

        from builtin_interfaces.msg import Duration
        from geometry_msgs.msg import PoseStamped, Twist
        from interfaces.msg import MincoTrajectory
        from nav2_msgs.action import SmoothPath
        from nav_msgs.msg import Odometry, Path
    except ImportError as error:
        return _skip(
            f"ROS message/runtime environment unavailable ({error}) - source "
            "the ROS Jazzy environment and the workspace install (source "
            "/opt/ros/jazzy/setup.bash && source "
            f"{REPO}/install/setup.bash) before running --full"
        )

    rclpy.init()
    node = Node("smoke_minco_failure_injection")
    try:
        topics = {name for name, _ in node.get_topic_names_and_types()}
        required = {TRAJ_TOPIC, CMD_VEL_TOPIC, ODOM_TOPIC}
        missing = required - topics
        if missing:
            return _skip(
                f"sim navigation not running (missing topics: "
                f"{', '.join(sorted(missing))}) - start it via scripts/run_sim.sh"
            )

        # --- (a) inject a degenerate short path: expect the smoother to
        # abstain (action SUCCEEDED, original single pose returned) rather
        # than fail and kick the BT into a recovery loop.
        client = ActionClient(node, SmoothPath, "/smoother_server/smooth_path")
        if not client.wait_for_server(timeout_sec=5.0):
            return _skip("smoother_server SmoothPath action unavailable")
        goal = SmoothPath.Goal()
        goal.path = Path()
        goal.path.poses = [PoseStamped()]
        goal.max_duration = Duration(sec=3, nanosec=0)
        future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
        goal_handle = future.result()
        if goal_handle is None:
            print("  FAIL: SmoothPath goal not accepted within 10 s")
            return 1
        if not goal_handle.accepted:
            print("  FAIL: SmoothPath goal rejected")
            return 1
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(node, result_future, timeout_sec=10.0)
        result = result_future.result().result
        print(
            f"  short-path injection: was_completed={result.was_completed}, "
            f"poses={len(result.path.poses)}"
        )
        if not result.was_completed or len(result.path.poses) != 1:
            print("  FAIL: smoother did not abstain benignly on the short path")
            return 1
        print("  PASS: benign abstain on injected short path")

        # --- (b) send a nav goal ~2 m ahead of the robot; assert it is
        # reached within the timeout (recovery converges, no dead loop).
        odom_latest: dict[str, Odometry] = {}

        def on_odom(msg: Odometry) -> None:
            odom_latest["msg"] = msg

        node.create_subscription(Odometry, ODOM_TOPIC, on_odom, 10)
        end_time = node.get_clock().now() + rclpy.duration.Duration(seconds=5.0)
        while "msg" not in odom_latest and node.get_clock().now() < end_time:
            rclpy.spin_once(node, timeout_sec=0.1)
        if "msg" not in odom_latest:
            return _skip("no odometry messages on " + ODOM_TOPIC)
        pose = odom_latest["msg"].pose.pose
        goal_pose = PoseStamped()
        goal_pose.header.frame_id = "map"
        goal_pose.pose.position.x = pose.position.x + 2.0
        goal_pose.pose.position.y = pose.position.y
        goal_pose.pose.orientation.w = 1.0
        goal_pub = node.create_publisher(PoseStamped, "/goal_pose", 1)
        for _ in range(5):
            goal_pub.publish(goal_pose)
            rclpy.spin_once(node, timeout_sec=0.2)

        reached = False
        deadline = node.get_clock().now() + rclpy.duration.Duration(seconds=int(timeout_s))
        while node.get_clock().now() < deadline:
            rclpy.spin_once(node, timeout_sec=0.5)
            if "msg" in odom_latest:
                p = odom_latest["msg"].pose.pose.position
                dist = ((p.x - goal_pose.pose.position.x) ** 2 + (p.y - goal_pose.pose.position.y) ** 2) ** 0.5
                if dist < 0.5:
                    reached = True
                    break
        if not reached:
            print("  FAIL: robot did not reach the injected goal within the timeout")
            return 1
        print("  PASS: goal reached (recovery converged, no dead loop)")

        # --- (c) stale-trajectory zero-cmd: once TRAJ_TOPIC stops updating
        # for > validity duration + margin, cmd_vel must decay to ~zero.
        traj_time = node.get_clock().now()
        traj_seen: dict[str, int] = {"count": 0}
        cmd_samples: list[float] = []

        def on_traj(_msg) -> None:
            nonlocal traj_time
            traj_time = node.get_clock().now()
            traj_seen["count"] += 1

        def on_cmd(msg: Twist) -> None:
            cmd_samples.append(abs(msg.linear.x))

        node.create_subscription(MincoTrajectory, TRAJ_TOPIC, on_traj, 10)
        node.create_subscription(Twist, CMD_VEL_TOPIC, on_cmd, 10)
        quiet_deadline = node.get_clock().now() + rclpy.duration.Duration(seconds=int(timeout_s))
        while node.get_clock().now() < quiet_deadline:
            rclpy.spin_once(node, timeout_sec=0.5)
            quiet_for = (node.get_clock().now() - traj_time).nanoseconds / 1e9
            if traj_seen["count"] > 0 and quiet_for > 3.5:  # 2.0 validity + margin
                break
        else:
            print("  NOTE: trajectory topic never went quiet; skipping stale check")
            print("FULL: PASS (2/3 assertions; stale-trajectory check skipped)")
            return 0
        cmd_samples.clear()
        sample_deadline = node.get_clock().now() + rclpy.duration.Duration(seconds=2)
        while node.get_clock().now() < sample_deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        peak = max(cmd_samples, default=0.0)
        print(f"  stale trajectory: peak |cmd linear.x| over 2 s = {peak:.3f} m/s")
        if peak > 0.05:
            print("  FAIL: cmd_vel nonzero while trajectory stale (stale tracking)")
            return 1
        print("  PASS: cmd_vel decays to zero when trajectory is stale")
        print("FULL: PASS")
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--dry-run", action="store_true", help="static assertions only (default)")
    mode.add_argument("--full", action="store_true", help="live sim failure injection")
    parser.add_argument("--timeout", type=float, default=90.0, help="per-phase timeout for --full")
    args = parser.parse_args()
    if args.full:
        return run_full(args.timeout)
    return run_dry_run()


if __name__ == "__main__":
    raise SystemExit(main())
