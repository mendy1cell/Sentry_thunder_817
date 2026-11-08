#!/usr/bin/env python3
"""Diagnostic: drive the car along a straight line in the WORLD frame with a perfectly clean command.

Purpose: tell apart "noise in the Nav2 (MPC/MINCO) command stream" from "unevenness of the chassis itself".
Nav2 publishes /control/nav_cmd_vel in base_link. base_link turns with the spinning gimbal, so a straight world line needs a body
command that rotates continuously. This node does exactly that rotation (same recipe as the MPC: the newest LIO yaw) but with a
constant world velocity, so there is no planner / controller noise in it. It goes through the same fake_vel_transform ->
hardware_bridge -> MCU chain as Nav2 does.

    ros2 launch hero2025_nav_bringup modes_launch.py mode:=hardware_smoke profile_path:=... lidar_driver:=true \
        chassis_linear_gain:=5.0 chassis_axis_rotation_deg:=-90.0      (the last two only while the firmware is old)
    python3 scripts/diag_clean_world_cmd.py --ros-args -p speed:=0.3 -p heading_deg:=0.0 -p duration:=10.0

Do NOT run it together with nav2:=true: Nav2's velocity smoother publishes on the same topic.

heading_deg is the direction of travel in the map frame (0 = the +x axis of the LIO frame at start-up).

Shuttle mode (`-p leg:=10.0`): instead of one straight run, the car goes `leg` seconds toward heading_deg, stops, goes `leg` seconds
the opposite way, stops, and so on until `duration` (up to 120 s) is used up. Every leg ramps up and down over `ramp` seconds, so the
car is at rest at each turnaround. With an even number of legs the car ends where it started: put a mark under a wheel and see
whether it comes back to it. A leg of 10 s at 0.3 m/s is about 2.7 m, so the car stays inside a 3 m strip.
Example (60 s, three round trips):
    python3 scripts/diag_clean_world_cmd.py --ros-args -p speed:=0.3 -p heading_deg:=0.0 -p duration:=60.0 -p leg:=10.0
The clock starts only when the gimbal is seen scanning (> 30 deg/s for 0.5 s), which is how the MCU shows that the RC switch is
in auto mode. Until then it sends zeros and prints "waiting"; after `wait_timeout` seconds (default 120) it gives up. So you can
start the script first and flip the switch afterwards; nothing moves while the switch is not in auto.
Safe by construction: speed is capped at 0.5 m/s (the robot profile cap), a missing/stale odometry gives zero, the command ramps up
over `ramp` seconds and ends with a second of zeros. Keep the remote control within reach (switch down = stop).
"""
import math

import rclpy
from auto_aim_interfaces.msg import GimbalState
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

MAX_SPEED = 0.5  # m/s, robot profile cap
RATE_HZ = 50.0
ODOM_TIMEOUT = 0.2  # s
SCAN_RATE_DEG = 30.0  # deg/s, the gimbal scans at ~58 in auto mode
SCAN_HOLD = 0.5  # s the scan rate must hold before the run starts


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def world_to_body(vx_world: float, vy_world: float, yaw: float):
    """Rotate a world-frame velocity into the frame whose x axis points along `yaw`."""
    c, s = math.cos(yaw), math.sin(yaw)
    return c * vx_world + s * vy_world, -s * vx_world + c * vy_world


class CleanWorldCommand(Node):
    def __init__(self) -> None:
        super().__init__("diag_clean_world_cmd")
        self.speed = float(self.declare_parameter("speed", 0.3).value)
        self.heading = math.radians(float(self.declare_parameter("heading_deg", 0.0).value))
        self.duration = float(self.declare_parameter("duration", 8.0).value)
        self.ramp = float(self.declare_parameter("ramp", 1.0).value)
        self.leg = float(self.declare_parameter("leg", 0.0).value)  # 0 = single straight run
        self.wait_timeout = float(self.declare_parameter("wait_timeout", 120.0).value)
        if not (0.0 < self.speed <= MAX_SPEED):
            raise SystemExit(f"speed must be in (0, {MAX_SPEED}] m/s, got {self.speed}")
        max_duration = 120.0 if self.leg > 0.0 else 30.0
        if not (0.5 <= self.duration <= max_duration):
            raise SystemExit(f"duration must be in [0.5, {max_duration:.0f}] s, got {self.duration}")
        if self.leg < 0.0 or (self.leg > 0.0 and self.leg < 2.0 * max(self.ramp, 0.0) + 0.5):
            raise SystemExit(f"leg must be 0 (off) or at least 2*ramp+0.5 = {2.0 * self.ramp + 0.5:.1f} s, got {self.leg}")
        self.current_leg = -1
        self.yaw = None
        self.odom_time = None
        self.pub = self.create_publisher(Twist, "/control/nav_cmd_vel", 10)
        self.create_subscription(Odometry, "/localization/odometry", self._on_odom, 10)
        self.create_subscription(GimbalState, "/gimbal_state", self._on_gimbal, 10)
        self.created = self.get_clock().now()
        self.start = None  # set when the gimbal starts scanning
        self.last_gimbal = None  # (time s, yaw rad)
        self.scan_since = None
        self.timer = self.create_timer(1.0 / RATE_HZ, self._tick)
        self.done_at = None
        self.get_logger().info(
            f"clean world command: {self.speed:.2f} m/s toward {math.degrees(self.heading):.0f} deg (map frame) "
            f"for {self.duration:.1f} s, ramp {self.ramp:.1f} s")

    def _on_odom(self, msg: Odometry) -> None:
        self.yaw = yaw_of(msg.pose.pose.orientation)
        self.odom_time = self.get_clock().now()

    def _on_gimbal(self, msg: GimbalState) -> None:
        now = self.get_clock().now().nanoseconds * 1e-9
        yaw = float(msg.big_yaw_abs)
        if self.last_gimbal is not None and self.start is None:
            dt = now - self.last_gimbal[0]
            if dt > 0.0:
                d = math.atan2(math.sin(yaw - self.last_gimbal[1]), math.cos(yaw - self.last_gimbal[1]))
                scanning = abs(math.degrees(d) / dt) > SCAN_RATE_DEG
                if scanning:
                    self.scan_since = self.scan_since if self.scan_since is not None else now
                    if now - self.scan_since >= SCAN_HOLD:
                        self.start = self.get_clock().now()
                        self.get_logger().info("gimbal is scanning (auto mode): starting the run now")
                else:
                    self.scan_since = None
        self.last_gimbal = (now, yaw)

    def _publish(self, vx: float, vy: float) -> None:
        msg = Twist()
        msg.linear.x = vx
        msg.linear.y = vy
        self.pub.publish(msg)

    def _tick(self) -> None:
        now = self.get_clock().now()
        if self.start is None:
            self._publish(0.0, 0.0)
            waited = (now - self.created).nanoseconds * 1e-9
            if waited > self.wait_timeout:
                self.get_logger().error("gimbal never started scanning: is the RC switch in auto? giving up")
                rclpy.shutdown()
            else:
                self.get_logger().info("waiting for auto mode (gimbal scanning)...", throttle_duration_sec=3.0)
            return
        t = (now - self.start).nanoseconds * 1e-9
        if t > self.duration + 1.0:
            self.get_logger().info("done")
            rclpy.shutdown()
            return
        fresh = self.odom_time is not None and (now - self.odom_time).nanoseconds * 1e-9 < ODOM_TIMEOUT
        if t > self.duration or not fresh:
            if not fresh and t <= self.duration:
                self.get_logger().warn("odometry stale or missing: sending zero", throttle_duration_sec=1.0)
            self._publish(0.0, 0.0)
            return
        heading = self.heading
        if self.leg > 0.0:
            leg_index = int(t // self.leg)
            t_in_leg = t - leg_index * self.leg
            if leg_index != self.current_leg:
                self.current_leg = leg_index
                self.get_logger().info(f"leg {leg_index + 1}: toward {math.degrees(self.heading) + 180.0 * (leg_index % 2):.0f} deg")
            if leg_index % 2 == 1:
                heading += math.pi
            # ramp up at the start of the leg and down at its end, so the car is at rest when the direction flips
            scale = min(1.0, t_in_leg / self.ramp, (self.leg - t_in_leg) / self.ramp) if self.ramp > 0 else 1.0
            scale = max(0.0, scale)
        else:
            scale = min(1.0, t / self.ramp) if self.ramp > 0 else 1.0
        speed = self.speed * scale
        vx_b, vy_b = world_to_body(speed * math.cos(heading), speed * math.sin(heading), self.yaw)
        self._publish(vx_b, vy_b)


def main() -> None:
    rclpy.init()
    node = CleanWorldCommand()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # leave a zero behind so the chain stops at once instead of waiting for the watchdog
        try:
            node._publish(0.0, 0.0)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
