"""rosbag2 -> RunData. The only module of nav_viz that needs ROS 2.

Bag opening is delegated to ``scripts/verification/nav_bag_reader.open_reader``
(mcap or sqlite3), imported lazily so the rest of the package (and
``nav_report.py --from-json``) works without a sourced ROS environment.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path
from typing import Any, Final

from .model import (
    CMD_TOPICS,
    EXPECTED_SOURCES,
    PLAN_MAX_POINTS,
    RELOC_LOGGER,
    RawRun,
    RunData,
    assemble_run,
    parse_state_text,
    quat_yaw,
    stride_sample,
)

VERIFICATION_DIR: Final = Path(__file__).resolve().parents[1] / "verification"
NS: Final = 1e-9

# Topics whose payload is decoded; every other expected topic is only counted.
DECODED_TOPICS: Final = frozenset({
    "/tf", "/tf_static", "/localization/odometry", "/localization/state",
    "/localization/pose_trusted", "/goal_pose", "/initialpose", "/plan",
    "/navigate_to_pose/_action/status", "/navigate_to_pose/_action/feedback", "/rosout", *CMD_TOPICS,
})
FEEDBACK_TOPIC: Final = "/navigate_to_pose/_action/feedback"


class ExtractError(Exception):
    """The bag cannot be read (missing, corrupt, or ROS python unavailable)."""


def _bag_tools() -> Any:
    try:
        if str(VERIFICATION_DIR) not in sys.path:
            sys.path.insert(0, str(VERIFICATION_DIR))
        import nav_bag_reader  # noqa: PLC0415 (lazy: needs rosbag2_py/rclpy)
        return nav_bag_reader
    except ImportError as error:
        raise ExtractError(
            f"ROS 2 python modules are not importable ({error}); source your ROS 2 "
            "environment, or render from data with --from-json"
        ) from error


def _uuid_hex(goal_id: Any) -> str:
    return "".join(f"{int(b):02x}" for b in goal_id.uuid)


def extract_run(bag_path: str, title: str | None = None) -> RunData:
    """Read the whole bag once and assemble a RunData."""
    tools = _bag_tools()
    from rclpy.serialization import deserialize_message  # noqa: PLC0415

    try:
        reader, topic_types = tools.open_reader(bag_path)
    except tools.BagOpenError as error:
        raise ExtractError(error.detail) from error
    classes = tools.topic_classes(topic_types, DECODED_TOPICS)

    raw = RawRun(bag_path=str(bag_path))
    counts: dict[str, int] = {}
    last_state = last_trusted = None
    seen_status: set[tuple[str, int]] = set()
    seen_uuids: set[str] = set()
    awaiting_plan: list[str] = []  # action goals accepted, no /plan seen since

    try:
        while reader.has_next():
            topic, data, stamp_ns = reader.read_next()
            t = float(stamp_ns) * NS
            if raw.t_first is None:
                raw.t_first = t
            raw.t_last = t
            counts[topic] = counts.get(topic, 0) + 1
            cls = classes.get(topic)
            if cls is None:
                continue
            msg = deserialize_message(data, cls)
            type_name = topic_types.get(topic, "")

            if topic in ("/tf", "/tf_static"):
                static = topic == "/tf_static"
                for tr in msg.transforms:
                    parent = tr.header.frame_id.lstrip("/")
                    child = tr.child_frame_id.lstrip("/")
                    q, p = tr.transform.rotation, tr.transform.translation
                    row = (t, p.x, p.y, quat_yaw(q.x, q.y, q.z, q.w))
                    if (parent, child) == ("map", "odom"):
                        (raw.tf_map_odom_static if static else raw.tf_map_odom).append(row)
                    elif (parent, child) == ("odom", "base_link"):
                        raw.tf_odom_base.append(row)
                    elif (parent, child) == ("map", "base_link"):
                        raw.tf_map_base.append(row)
            elif topic == "/localization/odometry":
                pose, twist = msg.pose.pose, msg.twist.twist
                q = pose.orientation
                raw.odom_msgs.append((
                    t, msg.header.frame_id.lstrip("/"), pose.position.x, pose.position.y,
                    quat_yaw(q.x, q.y, q.z, q.w), math.hypot(twist.linear.x, twist.linear.y),
                    twist.angular.z))
            elif topic in CMD_TOPICS:
                twist = msg.twist if type_name.endswith("TwistStamped") else msg
                raw.cmd.setdefault(topic, []).append(
                    (t, math.hypot(twist.linear.x, twist.linear.y), twist.angular.z))
            elif topic == "/goal_pose":
                q = msg.pose.orientation
                raw.goal_poses.append(
                    (t, msg.pose.position.x, msg.pose.position.y, quat_yaw(q.x, q.y, q.z, q.w)))
            elif topic == "/initialpose":
                raw.initialposes.append((t, msg.pose.pose.position.x, msg.pose.pose.position.y))
            elif topic == "/plan":
                index = len(raw.goal_poses) - 1
                want_pose_plan = index >= 0 and index not in raw.goal_plans
                if len(msg.poses) >= 1 and (want_pose_plan or awaiting_plan):
                    pts = stride_sample(
                        [(ps.pose.position.x, ps.pose.position.y) for ps in msg.poses], PLAN_MAX_POINTS)
                    if want_pose_plan and len(pts) >= 2:
                        raw.goal_plans[index] = pts
                    for uuid in awaiting_plan:  # first plan after the goal was accepted
                        raw.uuid_plans[uuid] = pts
                    awaiting_plan.clear()
            elif topic == "/navigate_to_pose/_action/status":
                for status in msg.status_list:
                    key = (_uuid_hex(status.goal_info.goal_id), int(status.status))
                    if key not in seen_status:
                        seen_status.add(key)
                        raw.status_events.append((t, key[0], key[1]))
                    if key[0] not in seen_uuids:
                        seen_uuids.add(key[0])
                        awaiting_plan.append(key[0])
            elif topic == FEEDBACK_TOPIC:
                fb, pose = msg.feedback, msg.feedback.current_pose.pose
                raw.feedback.append((t, _uuid_hex(msg.goal_id), float(fb.distance_remaining),
                                     pose.position.x, pose.position.y))
            elif topic == "/localization/state":
                state, reason = parse_state_text(msg.data)
                if state != last_state:
                    last_state = state
                    raw.states_topic.append((t, state, reason))
            elif topic == "/localization/pose_trusted":
                if msg.data != last_trusted:
                    last_trusted = bool(msg.data)
                    raw.trusted.append((t, last_trusted))
            elif topic == "/rosout":
                if msg.name == RELOC_LOGGER:
                    raw.logs.append((t, msg.msg))
    except (RuntimeError, OSError, ValueError) as error:
        raise ExtractError(f"cannot read bag {bag_path}: {error}") from error

    raw.counts = {topic: counts.get(topic, 0) for topic in EXPECTED_SOURCES}
    return assemble_run(raw, title or Path(bag_path).name)
