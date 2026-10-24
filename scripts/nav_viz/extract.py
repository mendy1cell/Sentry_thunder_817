"""rosbag2 -> RunData. The only module of nav_viz that needs ROS 2.

Bag opening is delegated to ``scripts/verification/nav_bag_reader.open_reader``
(mcap or sqlite3), imported lazily so the rest of the package (and
``nav_report.py --from-json``) works without a sourced ROS environment.
"""

from __future__ import annotations

import math
import re
import sys
from pathlib import Path
from typing import Any, Final

from .model import (
    GT_DEFAULT_ENTITY,
    GT_MAX_CANDIDATES,
    GT_MIN_DT,
    GT_NAMES_SEEN_MAX,
    GT_TOPIC,
    GT_ALIGN_WINDOW,
    CMD_TOPICS,
    EXPECTED_SOURCES,
    PLAN_MAX_POINTS,
    RELOC_LOGGER,
    RawRun,
    RunData,
    assemble_run,
    parse_state_text,
    pick_entity_transform,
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
GT_BRIDGED_RE: Final = re.compile(r"^/world/[^/]+/dynamic_pose/info$")  # the bridge's own topic name
GT_TYPE: Final = "tf2_msgs/msg/TFMessage"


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


def ground_truth_topic(topic_types: dict[str, str]) -> str | None:
    """The recorded simulator-truth topic: /sim/ground_truth, else a bridged
    /world/<w>/dynamic_pose/info, in both cases only when it is a TFMessage."""
    candidates = sorted(
        (name for name, type_name in topic_types.items()
         if type_name == GT_TYPE and (name == GT_TOPIC or GT_BRIDGED_RE.match(name))),
        key=lambda name: (name != GT_TOPIC, name))
    return candidates[0] if candidates else None


def extract_run(
    bag_path: str,
    title: str | None = None,
    *,
    gt_entity: str = GT_DEFAULT_ENTITY,
    gt_window: float = GT_ALIGN_WINDOW,
    gt_origin: tuple[float, float, float] | None = None,
    use_gt: bool = True,
) -> RunData:
    """Read the whole bag once and assemble a RunData.

    A recorded simulator-truth topic (see nav_record.sh --ground-truth) is decoded unless
    ``use_gt`` is false; ``gt_entity`` names the robot in the Gazebo world, ``gt_window`` /
    ``gt_origin`` control the world->map alignment (see model.apply_ground_truth).
    """
    tools = _bag_tools()
    from rclpy.serialization import deserialize_message  # noqa: PLC0415

    try:
        reader, topic_types = tools.open_reader(bag_path)
    except tools.BagOpenError as error:
        raise ExtractError(error.detail) from error
    gt_topic = ground_truth_topic(topic_types) if use_gt else None
    classes = tools.topic_classes(topic_types, DECODED_TOPICS | ({gt_topic} if gt_topic else set()))
    if gt_topic and gt_topic not in classes:
        gt_topic = None

    raw = RawRun(bag_path=str(bag_path), gt_window=gt_window, gt_origin=gt_origin)
    gt = {"topic": gt_topic, "entity": gt_entity, "messages": 0, "used": 0, "unmatched": 0,
          "names_seen": [], "match": ""}
    last_gt_t = -math.inf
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

            if topic == gt_topic:
                gt["messages"] += 1
                names = [tr.child_frame_id for tr in msg.transforms]
                for name in names:
                    if name and name not in gt["names_seen"] and len(gt["names_seen"]) < GT_NAMES_SEEN_MAX:
                        gt["names_seen"].append(name)
                picked = pick_entity_transform(names, gt_entity)
                if picked is None:
                    gt["unmatched"] += 1
                elif t - last_gt_t >= GT_MIN_DT:
                    last_gt_t = t
                    gt["match"] = gt["match"] or ("first" if picked[1] == "first" else "name")
                    if picked[1] == "first":  # no names: keep several indices, assemble_run picks by fit
                        for k, tr in enumerate(msg.transforms[:GT_MAX_CANDIDATES]):
                            q, p = tr.transform.rotation, tr.transform.translation
                            raw.gt_candidates.setdefault(k, []).append((t, p.x, p.y, quat_yaw(q.x, q.y, q.z, q.w)))
                    q = msg.transforms[picked[0]].transform.rotation
                    p = msg.transforms[picked[0]].transform.translation
                    raw.ground_truth.append((t, p.x, p.y, quat_yaw(q.x, q.y, q.z, q.w)))
                    gt["used"] += 1
            elif topic in ("/tf", "/tf_static"):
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
    if gt_topic:
        if gt["messages"] == 0:
            gt["problem"] = (f"{gt_topic} is in the bag but has no messages (is the Gazebo SceneBroadcaster "
                             "running and the bridge world name right?). Nothing to draw.")
        elif gt["used"] == 0:
            seen = ", ".join(gt["names_seen"]) or "none"
            gt["problem"] = (f"{gt_topic} had {gt['messages']} messages but none with a child_frame_id "
                             f"ending in '{gt_entity}' (names seen: {seen}). Check --ground-truth ENTITY. "
                             "Nothing to draw.")
        raw.gt_info = gt
    return assemble_run(raw, title or Path(bag_path).name)
