#!/usr/bin/env python3
"""Synthetic auto_aim_interfaces/Target publisher for the target_adapter e2e
fixture (offline). Publishes N stamped targets on /tracker/target and exits.

Args:
    --frame FRAME   header.frame_id (default vision_odom)
    --tracking 0|1  msg.tracking (default 1)
    --id ID         msg.id (default "3")
    --x/--y/--z F   position (defaults 1.0 2.0 0.5)
    --count N       number of messages (default 1)
    --rate R        Hz between messages (default 20.0)
"""

from __future__ import annotations

import argparse
import sys

import rclpy
from auto_aim_interfaces.msg import Target
from rclpy.node import Node


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--frame", default="vision_odom")
    parser.add_argument("--tracking", type=int, default=1)
    parser.add_argument("--id", default="3")
    parser.add_argument("--x", type=float, default=1.0)
    parser.add_argument("--y", type=float, default=2.0)
    parser.add_argument("--z", type=float, default=0.5)
    parser.add_argument("--count", type=int, default=1)
    parser.add_argument("--rate", type=float, default=20.0)
    parser.add_argument("--duration", type=float, default=0.0,
                        help="keep publishing at --rate for this many seconds "
                             "(overrides --count)")
    args = parser.parse_args()

    rclpy.init(args=sys.argv[1:1])
    node = Node("synthetic_target_publisher")
    publisher = node.create_publisher(Target, "/tracker/target", 10)
    rclpy.spin_once(node, timeout_sec=0.5)

    period = 1.0 / args.rate
    if args.duration > 0:
        deadline = node.get_clock().now() + rclpy.duration.Duration(
            seconds=args.duration)
        while node.get_clock().now() < deadline:
            msg = Target()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.header.frame_id = args.frame
            msg.tracking = bool(args.tracking)
            msg.id = args.id
            msg.position.x = args.x
            msg.position.y = args.y
            msg.position.z = args.z
            publisher.publish(msg)
            node.get_clock().sleep_for(rclpy.duration.Duration(seconds=period))
    else:
        for _ in range(args.count):
            msg = Target()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.header.frame_id = args.frame
            msg.tracking = bool(args.tracking)
            msg.id = args.id
            msg.position.x = args.x
            msg.position.y = args.y
            msg.position.z = args.z
            publisher.publish(msg)
            if args.count > 1:
                node.get_clock().sleep_for(
                    rclpy.duration.Duration(seconds=period))

    rclpy.spin_once(node, timeout_sec=0.3)
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
