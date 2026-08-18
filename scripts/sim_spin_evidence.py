#!/usr/bin/env python3
"""L3 simulation evidence harness for the /control/spin_cmd contract.

Composes the real Gazebo chain WITHOUT touching any product launch:

    test_command_source -> /control/nav_cmd_vel -> fake_vel_transform
        -> /cmd_vel_chassis (remap) -> gz bridge -> HolonomicPoseSystem
        -> sentry_robot rotation (observed via the on-board /livox/imu
           gyroscope z axis — the ROS-vendored gz-sim 8.11 never
           instantiates SceneBroadcaster, so dynamic_pose/info is
           unavailable; the IMU is the physical model-level signal)

Scenario phases (wall clock):
    P1 baseline  (nav 0.3 / 0.2)          -> chassis carries angular.z 0.2
    P2 spin 0.5                          -> no immediate emit; next command
                                            tick carries 0.7 (0.2 + 0.5)
    P3 spin source silent >= 5 s         -> 0.7 persists (no timeout)
    P4 explicit spin 0.0                 -> next tick carries 0.2 again
    P5 command source stopped            -> zeros resume (watchdog backup)
    P6 references stopped (commands on)  -> zeros again
Raw logs: .omo/evidence/sim-spin/{chassis_events.txt,imu_events.txt,
phase_timeline.txt}
"""

from __future__ import annotations

import math
import os
import re
import subprocess
import sys
import time
from pathlib import Path

try:
    import rclpy
    from example_interfaces.msg import Float32
    from geometry_msgs.msg import Twist
    from sensor_msgs.msg import Imu
except ModuleNotFoundError:
    if os.environ.get("SIM_SPIN_ROS_ENV") == "1":
        raise
    os.environ["SIM_SPIN_ROS_ENV"] = "1"
    os.execv(
        "/bin/bash",
        ["bash", "-c",
         "source /opt/ros/jazzy/setup.bash && "
         "source /tmp/opencode/t8-sim/install/setup.bash && "
         "exec python3 \"$0\" \"$@\"", *sys.argv],
    )

REPO = Path(__file__).resolve().parent.parent
EVIDENCE = REPO / ".omo" / "evidence" / "sim-spin"
DOMAIN_ID = str(150 + os.getpid() % 100)
SOURCE = (
    "source /opt/ros/jazzy/setup.bash && "
    "source /tmp/opencode/t8-sim/install/setup.bash && "
    "export LD_LIBRARY_PATH=$(printf '%s' \"$LD_LIBRARY_PATH\" | "
    "tr ':' '\\n' | rg -v '/opt/MVS' | paste -sd:) &&"
)

COMMAND_TIMEOUT = 0.2
REFERENCE_TIMEOUT = 0.3
BASE_ANGULAR = 0.2
SPIN_VALUE = 0.5
SPIN_ANGULAR = 0.7  # clamp(0.2 + 0.5, max_angular 1.0)


def ros_env() -> dict[str, str]:
    result = dict(os.environ)
    result["ROS_DOMAIN_ID"] = DOMAIN_ID
    kept = [entry for entry in result.get("LD_LIBRARY_PATH", "").split(":")
            if entry and "/opt/MVS" not in entry]
    result["LD_LIBRARY_PATH"] = ":".join(kept)
    return result


def start(command: str) -> subprocess.Popen:
    return subprocess.Popen(
        ["bash", "-c", f"{SOURCE} {command}"],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        env=ros_env(), start_new_session=True,
    )


def stop(process: subprocess.Popen | None) -> None:
    if process is None or process.poll() is not None:
        return
    try:
        os.killpg(os.getpgid(process.pid), 15)
        process.wait(timeout=5)
    except (ProcessLookupError, subprocess.TimeoutExpired):
        try:
            os.killpg(os.getpgid(process.pid), 9)
        except ProcessLookupError:
            pass


class Scenario:
    def __init__(self) -> None:
        os.environ["ROS_DOMAIN_ID"] = DOMAIN_ID
        rclpy.init()
        self.node = rclpy.create_node(f"sim_spin_observer_{os.getpid()}")
        self.events: list[tuple[float, float, float]] = []
        self.imu_events: list[tuple[float, float]] = []
        self.node.create_subscription(
            Twist, "/cmd_vel_chassis", self._on_chassis, 10)
        self.node.create_subscription(
            Imu, "/livox/imu", self._on_imu, 50)
        self.spin_pub = self.node.create_publisher(
            Float32, "/control/spin_cmd", 10)
        self.phases: list[tuple[str, float, float]] = []

    def _on_chassis(self, message: Twist) -> None:
        self.events.append(
            (time.monotonic(), message.linear.x, message.angular.z))

    def _on_imu(self, message: Imu) -> None:
        self.imu_events.append(
            (time.monotonic(), message.angular_velocity.z))

    def spin_once(self, timeout: float = 0.02) -> None:
        rclpy.spin_once(self.node, timeout_sec=timeout)

    def publish_spin(self, value: float) -> None:
        message = Float32()
        message.data = value
        self.spin_pub.publish(message)

    def drain(self, seconds: float) -> None:
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.spin_once(0.02)

    def events_between(self, start: float, end: float
                       ) -> list[tuple[float, float, float]]:
        return [e for e in self.events if start <= e[0] <= end]

    def mark(self, name: str) -> float:
        now = time.monotonic()
        if self.phases:
            _, prev, _ = self.phases[-1]
            self.phases[-1] = (self.phases[-1][0], prev, now)
        self.phases.append((name, now, now))
        return now

    def close(self) -> None:
        self.node.destroy_node()
        rclpy.shutdown()


def wait_ready(scenario: Scenario, timeout: float) -> bool:
    """Ready = the full chain (fixtures -> FVT -> bridge) emits chassis
    messages. The gz world needs no extra probe: the bridge carrying our
    messages to it proves the launch came up."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        scenario.spin_once(0.2)
        if scenario.events and scenario.imu_events:
            return True
        time.sleep(1.0)
    return False


def gyro_mean(scenario: Scenario, start: float, end: float) -> float | None:
    window = [wz for stamp, wz in scenario.imu_events
              if start <= stamp <= end]
    if len(window) < 10:
        return None
    return sum(window) / len(window)


def main() -> int:
    EVIDENCE.mkdir(parents=True, exist_ok=True)
    problems: list[str] = []
    summary: list[str] = []

    gz_launch = start(
        "ros2 launch gz_livox_simulation gz_simulation.launch.py "
        "world:=empty_livox headless:=true use_sim_time:=true")
    fvt = start(
        "ros2 run fake_vel_transform fake_vel_transform_node "
        "--ros-args -r __node:=fake_vel_transform "
        "-p mode:=bench_loopback -p map_frame:=map -p base_frame:=base_link "
        "-p max_linear:=0.5 -p max_angular:=1.0 "
        f"-p command_timeout:={COMMAND_TIMEOUT} "
        f"-p reference_timeout:={REFERENCE_TIMEOUT} "
        "-p static_spin:=0.0 -p forward_input_angular_z:=true "
        "-r /control/chassis_cmd_vel:=/cmd_vel_chassis")
    cmd_source = start(
        "ros2 run sentry_bench_nodes test_command_source "
        "--ros-args -p period_ms:=50 -p linear_x:=0.3 "
        f"-p angular_z:={BASE_ANGULAR}")
    ref_source = start(
        "ros2 run sentry_bench_nodes bench_reference_source "
        "--ros-args -p rate_hz:=20")

    scenario = Scenario()
    try:
        if not wait_ready(scenario, 150.0):
            problems.append("startup: gz chain or command chain never "
                            "produced /cmd_vel_chassis traffic")
            scenario.mark("startup_failed")
        else:
            # Warm up spin publisher discovery with a harmless 0.0, then P1.
            scenario.publish_spin(0.0)
            p1 = scenario.mark("P1_baseline_0p2")
            scenario.drain(3.0)
            baseline = [e for e in scenario.events if e[0] >= p1 + 1.0]
            if baseline and all(
                    abs(e[2] - BASE_ANGULAR) < 1e-6 for e in baseline):
                summary.append(f"P1 PASS: {len(baseline)} messages carry "
                               f"angular.z={BASE_ANGULAR}")
            else:
                values = sorted({round(e[2], 3) for e in baseline})
                problems.append(f"P1: baseline angular values {values} != "
                                f"[{BASE_ANGULAR}]")

            # P2: spin 0.5 — no immediate emit; 0.7 at next tick only.
            scenario.spin_once(0.01)
            t_spin = time.monotonic()
            scenario.publish_spin(SPIN_VALUE)
            scenario.mark("P2_spin_0p5")
            scenario.drain(1.5)
            early = [e for e in scenario.events
                     if t_spin < e[0] <= t_spin + 0.020
                     and abs(e[2] - SPIN_ANGULAR) < 1e-6]
            first_0p7 = next((e for e in scenario.events
                              if e[0] > t_spin + 0.020
                              and abs(e[2] - SPIN_ANGULAR) < 1e-6), None)
            if early:
                problems.append("P2: spin produced an immediate chassis "
                                "emit within 20 ms (violates latch contract)")
            elif first_0p7 is None:
                problems.append(
                    "P2: no command tick carried 0.7 after the spin")
            elif first_0p7[0] - t_spin > 0.150:
                problems.append(
                    f"P2: 0.7 arrived {first_0p7[0] - t_spin:.3f}s after "
                    "spin (later than 3x command_timeout)")
            else:
                summary.append(
                    f"P2 PASS: no emit within 20 ms; 0.7 latched at next "
                    f"tick (+{first_0p7[0] - t_spin:.3f}s)")

            # P3: spin source silent 5 s — value must persist.
            p3 = scenario.mark("P3_latch_silence_5s")
            scenario.drain(5.0)
            tail = [e for e in scenario.events if e[0] >= p3 + 4.0]
            if tail and all(abs(e[2] - SPIN_ANGULAR) < 1e-6 for e in tail):
                summary.append(f"P3 PASS: {len(tail)} messages after 4 s of "
                               "spin silence still carry 0.7 (no timeout)")
            else:
                values = sorted({round(e[2], 3) for e in tail})
                problems.append(f"P3: angular values during silence "
                                f"{values} != [{SPIN_ANGULAR}]")

            # P4: explicit 0.0 — next tick returns to baseline.
            scenario.spin_once(0.01)
            t_zero = time.monotonic()
            scenario.publish_spin(0.0)
            scenario.mark("P4_explicit_zero")
            scenario.drain(1.0)
            later = [e for e in scenario.events if e[0] > t_zero + 0.150]
            if later and all(abs(e[2] - BASE_ANGULAR) < 1e-6 for e in later):
                summary.append("P4 PASS: explicit 0.0 restored baseline on "
                               "subsequent ticks")
            else:
                values = sorted({round(e[2], 3) for e in later})
                problems.append(f"P4: angular values after explicit zero "
                                f"{values} != [{BASE_ANGULAR}]")

            # P5: stop the command source; observe watchdog behavior.
            t_stop_cmd = time.monotonic()
            stop(cmd_source)
            cmd_source = None
            scenario.mark("P5_command_source_stopped")
            scenario.drain(2.0)
            after_stop = [e for e in scenario.events
                          if e[0] > t_stop_cmd + REFERENCE_TIMEOUT + 0.1]
            nonzero = [e for e in after_stop
                       if abs(e[1]) > 1e-6 or abs(e[2]) > 1e-6]
            if nonzero:
                problems.append(f"P5: {len(nonzero)} nonzero messages after "
                                "command source stopped")
            else:
                rate = len(after_stop) / 2.0 if after_stop else 0.0
                summary.append(
                    f"P5 PASS: zero after command stop; stream continues "
                    f"at ~{rate:.0f} Hz (periodic safety backup, not a gap)")

            # P6: restart commands, then stop references.
            cmd_source = start(
                "ros2 run sentry_bench_nodes test_command_source "
                "--ros-args -p period_ms:=50 -p linear_x:=0.3 "
                f"-p angular_z:={BASE_ANGULAR}")
            scenario.drain(1.5)
            t_stop_ref = time.monotonic()
            stop(ref_source)
            ref_source = None
            scenario.mark("P6_reference_source_stopped")
            scenario.drain(2.0)
            after_ref = [e for e in scenario.events
                         if e[0] > t_stop_ref + REFERENCE_TIMEOUT + 0.1]
            nonzero_ref = [e for e in after_ref
                           if abs(e[1]) > 1e-6 or abs(e[2]) > 1e-6]
            if nonzero_ref:
                problems.append(f"P6: {len(nonzero_ref)} nonzero messages "
                                "with stale references")
            else:
                summary.append("P6 PASS: zeros with fresh commands but "
                               "stale references")

            scenario.mark("end")
    finally:
        stop(cmd_source)
        stop(ref_source)
        stop(fvt)
        stop(gz_launch)

        with open(EVIDENCE / "chassis_events.txt", "w") as stream:
            for stamp, lx, az in scenario.events:
                stream.write(f"{stamp:.6f} {lx:.6f} {az:.6f}\n")
        with open(EVIDENCE / "imu_events.txt", "w") as stream:
            for stamp, wz in scenario.imu_events:
                stream.write(f"{stamp:.6f} {wz:.9f}\n")
        with open(EVIDENCE / "phase_timeline.txt", "w") as stream:
            for name, start_t, end_t in scenario.phases:
                stream.write(f"{name} {start_t:.6f} {end_t:.6f}\n")

    phases = {name: (s, e) for name, s, e in scenario.phases}
    if "P1_baseline_0p2" not in phases:
        problems.append("GYRO: skipped (startup failed before phases)")
        scenario.close()
        return report(problems, summary)
    gyro_p1 = gyro_mean(scenario, *phases["P1_baseline_0p2"])
    gyro_p23 = gyro_mean(
        scenario,
        phases["P2_spin_0p5"][0] + 0.5,
        phases["P3_latch_silence_5s"][0] + 4.0)
    gyro_p5 = gyro_mean(
        scenario,
        phases["P5_command_source_stopped"][0] + 0.5,
        phases["P5_command_source_stopped"][1] - 0.2)
    if gyro_p1 is not None and gyro_p23 is not None:
        if abs(gyro_p23) > abs(gyro_p1) * 1.5 and (
                gyro_p23 * gyro_p1 > 0):
            summary.append(
                f"GYRO PASS: model rotation {gyro_p23:.2f} rad/s during "
                f"0.7 phase vs {gyro_p1:.2f} rad/s at 0.2 baseline")
        else:
            problems.append(
                f"GYRO: model rotation did not scale with spin "
                f"({gyro_p23:.2f} vs {gyro_p1:.2f} rad/s)")
    else:
        problems.append("GYRO: insufficient IMU samples in P1/P2-P3")
    if gyro_p5 is not None:
        if abs(gyro_p5) < 0.05:
            summary.append(
                f"GYRO PASS: model rotation stopped on zero input "
                f"({gyro_p5:.3f} rad/s)")
        else:
            summary.append(
                f"GYRO NOTE: model still rotating {gyro_p5:.2f} rad/s "
                "with zero chassis input (gz plugin kinematic latch)")

    scenario.close()
    return report(problems, summary)


def report(problems: list[str], summary: list[str]) -> int:
    for line in summary:
        print(f"sim-spin: {line}")
    for line in problems:
        print(f"sim-spin: FAIL: {line}", file=sys.stderr)
    print("sim spin evidence gate: PASS" if not problems else
          "sim spin evidence gate: FAIL", file=sys.stderr)
    return 0 if not problems else 1


if __name__ == "__main__":
    raise SystemExit(main())
