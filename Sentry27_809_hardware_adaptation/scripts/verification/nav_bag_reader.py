#!/usr/bin/env python3
"""Bag open + collection helpers for the navigation bag analyzer."""

from __future__ import annotations

import math
import sys
from collections import defaultdict
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

PATH_TOPICS = ("/plan", "/local_plan", "/teb_poses")


class BagOpenError(Exception):
    def __init__(self, detail: str) -> None:
        super().__init__(detail)
        self.detail = detail


def open_reader(bag_path: str):
    path = Path(bag_path)
    try:
        reader = rosbag2_py.SequentialReader()
        storage_id = "mcap" if any(path.glob("*.mcap")) else "sqlite3"
        reader.open(
            rosbag2_py.StorageOptions(uri=bag_path, storage_id=storage_id),
            rosbag2_py.ConverterOptions(
                input_serialization_format="", output_serialization_format=""
            ),
        )
        topic_types = {
            item.name: item.type for item in reader.get_all_topics_and_types()
        }
        return reader, topic_types
    except (RuntimeError, OSError, KeyError) as error:
        raise BagOpenError(f"cannot open bag {bag_path}: {error}") from error


def topic_classes(topic_types, supported_topics) -> dict:
    classes = {}
    for topic, type_name in topic_types.items():
        if topic in supported_topics:
            try:
                classes[topic] = get_message(type_name)
            except (AttributeError, ModuleNotFoundError, ValueError):
                continue
    return classes


def collect(reader, topic_classes, config):
    """Read the whole bag and return collected metrics.

    Returns stats, counts, odometry receive times (ns), odometry frame pairs,
    finite command linear/angular sequences, and the non-finite command count.
    Raises RuntimeError/OSError on corrupt stream data.
    """
    stats = defaultdict(lambda: defaultdict(list))
    counts = defaultdict(int)
    odometry_bag_time_ns: list[int] = []
    odometry_frame_pairs: list[tuple[str, str]] = []
    command_linear: list[float] = []
    command_angular: list[float] = []
    command_nonfinite = 0

    while reader.has_next():
        topic, data, bag_time_ns = reader.read_next()
        counts[topic] += 1
        if topic not in topic_classes:
            continue
        message = deserialize_message(data, topic_classes[topic])
        if topic == config.control:
            linear_speed = math.hypot(message.linear.x, message.linear.y)
            if math.isfinite(linear_speed) and math.isfinite(message.angular.z):
                stats[topic]["linear_speed"].append(linear_speed)
                stats[topic]["angular_z"].append(message.angular.z)
                command_linear.append(linear_speed)
                command_angular.append(message.angular.z)
                if (linear_speed > config.nonzero_epsilon or
                        abs(message.angular.z) > config.nonzero_epsilon):
                    stats[topic]["nonzero_count"].append(1.0)
            else:
                command_nonfinite += 1
            continue
        if topic == config.odometry:
            stats[topic]["linear_speed"].append(
                math.hypot(message.twist.twist.linear.x,
                           message.twist.twist.linear.y)
            )
            stats[topic]["angular_z"].append(message.twist.twist.angular.z)
            odometry_bag_time_ns.append(int(bag_time_ns))
            odometry_frame_pairs.append(
                (message.header.frame_id, message.child_frame_id)
            )
            continue
        if topic in PATH_TOPICS:
            stats[topic]["pose_count"].append(float(len(message.poses)))
            stats[topic]["path_length"].append(path_length(message))

    return {
        "stats": stats,
        "counts": counts,
        "odometry_bag_time_ns": odometry_bag_time_ns,
        "odometry_frame_pairs": odometry_frame_pairs,
        "command_linear": command_linear,
        "command_angular": command_angular,
        "command_nonfinite": command_nonfinite,
    }


def path_length(path_msg) -> float:
    poses = path_msg.poses
    if len(poses) < 2:
        return 0.0
    total = 0.0
    for index in range(1, len(poses)):
        previous = getattr(poses[index - 1], "pose", poses[index - 1]).position
        current = getattr(poses[index], "pose", poses[index]).position
        dx = current.x - previous.x
        dy = current.y - previous.y
        dz = current.z - previous.z
        total += math.sqrt(dx * dx + dy * dy + dz * dz)
    return total


def report_failure(detail: str) -> None:
    print(f"nav bag analysis: FAIL: {detail}", file=sys.stderr)
