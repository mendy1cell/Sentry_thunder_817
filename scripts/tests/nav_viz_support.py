"""Synthetic RunData / bag content shared by the nav_viz tests."""

from __future__ import annotations

import math
import random
import sys
from pathlib import Path

SCRIPTS_DIR = Path(__file__).resolve().parents[1]
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from nav_viz.model import (  # noqa: E402
    apply_ground_truth,
    compose_se2,
    wrap_angle,
    Event,
    Goal,
    PathSample,
    RegSample,
    RunData,
    StateChange,
    EXPECTED_SOURCES,
)

T0 = 1_700_000_000.0


def synthetic_run(duration: float = 60.0, hz: float = 20.0, title: str = "Synthetic run") -> RunData:
    """A loop through the RMUL 2027 arena with a SUSPECT/LOST episode and 3 goals."""
    n = int(duration * hz)
    run = RunData(title=title, bag_path="/tmp/synthetic_bag", t0=T0, t1=T0 + duration)
    ox = oy = 0.0
    prev = None
    for i in range(n + 1):
        u = i / n
        t = T0 + u * duration
        ang = 2 * math.pi * u
        x = 2.5 * math.sin(ang) - 1.0
        y = -2.0 + 1.5 * math.sin(2 * ang) / 1.0
        speed = 0.2 + 0.8 * abs(math.sin(ang * 1.5))
        yaw = math.atan2(math.cos(2 * ang) * 3.0, 2.5 * math.cos(ang)) if i else 0.0
        jump = (0.0, 0.0)
        if u > 0.62:
            jump = (0.6, -0.4)
        run.path.append(PathSample(t, x + jump[0], y + jump[1], yaw, x, y, speed))
        run.speed_actual.append((t, speed))
        run.yaw_actual.append((t, 0.3 * math.cos(ang * 2)))
        run.speed_cmd.append((t, min(1.2, speed * 1.08 + 0.05 * math.sin(ang * 9))))
        run.yaw_cmd.append((t, 0.35 * math.cos(ang * 2 + 0.2)))
        run.map_odom.append((t, jump[0], jump[1], 0.0))
        prev = (x, y)
    run.cmd_topic = "/control/nav_cmd_vel"
    for name, at, reason in (("INITIALIZING", 0.0, "waiting for first odom"), ("NORMAL", 1.0, "initial alignment accepted"),
                             ("OBS_DEGRADED", 20.0, "weak scan"), ("NORMAL", 26.0, "scan ok"),
                             ("SUSPECT", 36.0, "velocity anomaly"), ("LOST", 40.0, "LIO restart"),
                             ("NORMAL", 46.0, "global relocalization accepted")):
        run.states.append(StateChange(T0 + at, name, reason))
        if at:
            run.events.append(Event(T0 + at, "state", f"... -> {name}: {reason}"))
    run.trusted = [(T0, False), (T0 + 1.0, True), (T0 + 40.0, False), (T0 + 46.0, True)]
    run.events.append(Event(T0 + 46.0, "global_reloc",
                            "global relocalization accepted: candidate kf=3 mean_error=0.0123 pose=(1.20, -2.40)",
                            1.2, -2.4))
    run.events.append(Event(T0 + 40.2, "lio_restart", "Queued LIO restart recovery seed (last trusted map->base)"))
    for k in range(60):
        t = T0 + 1.0 + k
        bad = 36 <= k + 1 <= 44
        run.registrations.append(RegSample(t, 0.8 + 0.1 * math.sin(k) if bad else 0.006 + 0.002 * math.sin(k),
                                           not bad, "SUSPECT" if bad else "NORMAL"))
    pts = lambda *ps: list(ps)  # noqa: E731
    run.goals = [
        Goal(1, T0 + 5.0, 1.5, -1.0, 0.0, "SUCCEEDED", T0 + 18.0, "", pts((-1.0, -2.0), (0.0, -1.5), (1.5, -1.0))),
        Goal(2, T0 + 20.0, -3.0, -3.5, 0.0, "ABORTED", T0 + 33.0, "", pts((1.5, -1.0), (-1.0, -3.0), (-3.0, -3.5))),
        Goal(3, T0 + 47.0, 2.0, -3.5, 0.0, "CANCELED", T0 + 55.0, "", pts((-3.0, -3.5), (0.0, -3.4), (2.0, -3.5))),
    ]
    for g, uuid in zip(run.goals, ("aa", "bb", "cc")):
        g.uuid, g.pos_source = uuid, "goal_pose"
    # nav2 feedback for goal 2 only: goals 1 and 3 fall back to the straight-line distance
    run.goal_distance = [(T0 + 20.0 + 0.5 * k, max(0.0, 5.0 - 0.4 * k), 2) for k in range(26)]
    for g in run.goals:
        run.events.append(Event(g.t, "goal", f"{g.label} sent to ({g.x:.2f}, {g.y:.2f}) [goal_pose]", g.x, g.y))
        run.events.append(Event(g.t_result, "goal_result", f"{g.label} {g.result}", g.x, g.y))
    run.events.sort(key=lambda e: e.t)
    run.sources = {t: 10 for t in EXPECTED_SOURCES if t not in ("/local_plan", "/cmd_vel_chassis")}
    run.sources["/local_plan"] = 0
    run.sources["/cmd_vel_chassis"] = 0
    run.notes = ["Synthetic data."]
    return run


# ---------------------------------------------------------------------------
# synthetic run with simulator ground truth
# ---------------------------------------------------------------------------

# pose of the map frame in the Gazebo world used by the synthetic truth (rotation + translation)
GT_MAP_IN_WORLD = (3.0, -2.0, 0.7)


def arena_loop(t: float, period: float = 40.0) -> tuple[float, float, float]:
    """Smooth figure-eight in the map frame: (x, y, yaw)."""
    a = 2 * math.pi * t / period
    x, y = 2.5 * math.sin(a) - 1.0, 1.5 * math.sin(2 * a) - 2.0
    dx, dy = 2.5 * math.cos(a), 3.0 * math.cos(2 * a)
    return x, y, math.atan2(dy, dx)


def gt_run(duration: float = 60.0, hz: float = 20.0, *, diverge_at: float = 20.0, diverge_m: float = 6.0,
           noise: float = 0.01, seed: int = 7, map_in_world=GT_MAP_IN_WORLD) -> RunData:
    """The estimate follows ``arena_loop``; the truth (Gazebo world frame, rigid transform of the
    map frame plus ``noise`` m of jitter) matches it until ``diverge_at`` seconds, then moves
    ``diverge_m`` metres away within one second (the 'point-symmetric twin') while pose_trusted
    stays true from t = 1 s to the end."""
    rng = random.Random(seed)
    run = RunData(title="Ground truth run", bag_path="/tmp/gt_bag", t0=T0, t1=T0 + duration)
    for i in range(int(duration * hz) + 1):
        t = i / hz
        x, y, yaw = arena_loop(t)
        speed = 0.6
        run.path.append(PathSample(T0 + t, x, y, yaw, x, y, speed))
        run.speed_actual.append((T0 + t, speed))
        d = diverge_m * min(1.0, max(0.0, (t - diverge_at) / 1.0))
        truth_map = (x + d * math.cos(math.radians(30)), y + d * math.sin(math.radians(30)), yaw)
        wx, wy, wyaw = compose_se2(map_in_world, truth_map)
        run.ground_truth.append((T0 + t, wx + rng.gauss(0, noise), wy + rng.gauss(0, noise), wrap_angle(wyaw)))
        run.map_odom.append((T0 + t, 0.0, 0.0, 0.0))
    run.states = [StateChange(T0, "INITIALIZING", "waiting for first odom"), StateChange(T0 + 1.0, "NORMAL", "ok")]
    run.trusted = [(T0, False), (T0 + 1.0, True)]
    run.gt_info = {"topic": "/sim/ground_truth", "entity": "sentry_robot", "messages": len(run.ground_truth),
                   "used": len(run.ground_truth), "unmatched": 0, "names_seen": [], "match": "name"}
    run.sources = {t: 10 for t in EXPECTED_SOURCES if t in ("/tf", "/localization/state", "/localization/pose_trusted")}
    apply_ground_truth(run)
    return run


# ---------------------------------------------------------------------------
# synthetic rosbag2 (needs rosbag2_py/rclpy; callers skip when unavailable)
# ---------------------------------------------------------------------------

XSS_LINE = "Queued LIO restart recovery seed <script>alert(1)</script>"
RELOC = "small_gicp_relocalization"


def nav2_available() -> bool:
    try:
        from nav2_msgs.action import NavigateToPose  # noqa: F401
    except Exception:  # noqa: BLE001
        return False
    return True


def ros_available() -> bool:
    try:
        import rclpy.serialization  # noqa: F401
        import rosbag2_py  # noqa: F401
        import tf2_msgs.msg  # noqa: F401
        import action_msgs.msg  # noqa: F401
        import rcl_interfaces.msg  # noqa: F401
    except Exception:  # noqa: BLE001 - any import problem means "no ROS here"
        return False
    return True


def write_synthetic_bag(path: Path, duration: float = 20.0, *, goal_pose: bool = True,
                        feedback: bool = False, ground_truth: str | None = None) -> dict[str, float]:
    """20 s drive along +x at 0.5 m/s in odom; map->odom jumps by 0.5 m at t=10.

    ``goal_pose=False`` mimics a real run: the goal only exists as a NavigateToPose
    action (status + feedback + the /plan that follows). ``feedback=True`` adds
    nav2_msgs NavigateToPose feedback (needs nav2_msgs). Returns the
    hand-computed expectations the tests assert on.
    """
    import rosbag2_py
    from action_msgs.msg import GoalInfo, GoalStatus, GoalStatusArray
    from geometry_msgs.msg import PoseStamped, Twist
    from nav_msgs.msg import Odometry, Path as PathMsg
    from rcl_interfaces.msg import Log
    from rclpy.serialization import serialize_message
    from std_msgs.msg import Bool, String
    from tf2_msgs.msg import TFMessage
    from geometry_msgs.msg import TransformStamped

    types = {
        "/tf": "tf2_msgs/msg/TFMessage",
        "/localization/odometry": "nav_msgs/msg/Odometry",
        "/goal_pose": "geometry_msgs/msg/PoseStamped",
        "/navigate_to_pose/_action/status": "action_msgs/msg/GoalStatusArray",
        "/plan": "nav_msgs/msg/Path",
        "/localization/state": "std_msgs/msg/String",
        "/localization/pose_trusted": "std_msgs/msg/Bool",
        "/rosout": "rcl_interfaces/msg/Log",
        "/control/nav_cmd_vel": "geometry_msgs/msg/Twist",
    }
    if feedback:
        types["/navigate_to_pose/_action/feedback"] = "nav2_msgs/action/NavigateToPose_FeedbackMessage"
    if ground_truth:
        types["/sim/ground_truth"] = "tf2_msgs/msg/TFMessage"
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(path), storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("", ""))
    for i, (name, type_name) in enumerate(types.items()):
        try:
            meta = rosbag2_py.TopicMetadata(name=name, type=type_name, serialization_format="cdr")
        except TypeError:
            meta = rosbag2_py.TopicMetadata(id=i, name=name, type=type_name, serialization_format="cdr")
        writer.create_topic(meta)

    def ns(t: float) -> int:
        return int(round((T0 + t) * 1e9))

    def write(topic: str, msg, t: float) -> None:
        writer.write(topic, serialize_message(msg), ns(t))

    def tf(parent: str, child: str, x: float) -> TransformStamped:
        m = TransformStamped()
        m.header.frame_id, m.child_frame_id = parent, child
        m.transform.translation.x = x
        m.transform.rotation.w = 1.0
        return m

    def truth_message(t: float) -> TFMessage:
        """Gazebo world poses: a static box, the robot (x = 0.5 t in the map frame, seen through
        GT_MAP_IN_WORLD) and the robot's link at the same x, y. ``ground_truth`` is 'named'
        (child_frame_id = entity names, other entities around) or 'unnamed' (the Jazzy
        ros_gz_bridge leaves child_frame_id empty)."""
        cx, cy, cyaw = GT_MAP_IN_WORLD
        wx = cx + math.cos(cyaw) * 0.5 * t
        wy = cy + math.sin(cyaw) * 0.5 * t
        names = (["other_box", "default/sentry_robot", "sentry_robot_clone", "sentry_robot/base_link"]
                 if ground_truth == "named" else ["", "", "", ""])
        poses = [(9.0, 9.0, 0.0), (wx, wy, cyaw), (-5.0 + 0.1 * t, 4.0, 0.0), (wx, wy, cyaw)]
        if ground_truth == "unnamed":
            poses = [poses[0], poses[1], poses[3]]
            names = names[:3]
        msg = TFMessage()
        for name, (px, py, pyaw) in zip(names, poses):
            tr = TransformStamped()
            tr.child_frame_id = name
            tr.transform.translation.x, tr.transform.translation.y = px, py
            tr.transform.rotation.z, tr.transform.rotation.w = math.sin(pyaw / 2), math.cos(pyaw / 2)
            msg.transforms.append(tr)
        return msg

    steps = int(duration * 10)
    for i in range(steps + 1):
        t = i / 10.0
        if ground_truth:
            write("/sim/ground_truth", truth_message(t), t)
        m = TFMessage()
        m.transforms = [tf("map", "odom", 0.0 if t < 10.0 else 0.5), tf("odom", "base_link", 0.5 * t)]
        write("/tf", m, t)
        odo = Odometry()
        odo.header.frame_id, odo.child_frame_id = "odom", "base_link"
        odo.pose.pose.position.x = 0.5 * t
        odo.pose.pose.orientation.w = 1.0
        odo.twist.twist.linear.x = 0.5
        write("/localization/odometry", odo, t)
        cmd = Twist()
        cmd.linear.x = 0.5
        cmd.angular.z = 0.1
        write("/control/nav_cmd_vel", cmd, t)
    for t, text in ((0.5, "NORMAL: initial alignment accepted"), (10.0, "SUSPECT: velocity anomaly"),
                    (12.0, "NORMAL: global relocalization accepted")):
        s = String()
        s.data = text
        write("/localization/state", s, t)
    for t, value in ((0.5, True), (10.0, False), (12.0, True)):
        b = Bool()
        b.data = value
        write("/localization/pose_trusted", b, t)

    goal = PoseStamped()
    goal.header.frame_id = "map"
    goal.pose.position.x, goal.pose.position.y = 8.0, 1.0
    goal.pose.orientation.w = 1.0
    if goal_pose:
        write("/goal_pose", goal, 2.0)
    for t, code in ((2.1, GoalStatus.STATUS_EXECUTING), (18.0, GoalStatus.STATUS_SUCCEEDED)):
        arr = GoalStatusArray()
        st = GoalStatus()
        st.goal_info = GoalInfo()
        st.goal_info.goal_id.uuid = list(range(16))
        st.status = code
        arr.status_list = [st]
        write("/navigate_to_pose/_action/status", arr, t)
    plan = PathMsg()
    plan.header.frame_id = "map"
    for x in (1.0, 4.0, 8.0):
        ps = PoseStamped()
        ps.pose.position.x, ps.pose.position.y = x, x / 8.0
        plan.poses.append(ps)
    write("/plan", plan, 2.5)
    if feedback:
        from nav2_msgs.action import NavigateToPose

        # a 0.0 before the plan exists (nav2 does this), then 8, 7.9, ... remaining
        for k, t in enumerate([2.1] + [2.6 + 0.1 * j for j in range(150)]):
            fb = NavigateToPose.Impl.FeedbackMessage()
            fb.goal_id.uuid = list(range(16))
            fb.feedback.distance_remaining = 0.0 if k == 0 else 8.0 - 0.05 * k
            fb.feedback.current_pose.header.frame_id = "map"
            fb.feedback.current_pose.pose.position.x = 0.5 * t
            write("/navigate_to_pose/_action/feedback", fb, t)

    logs = [
        (3.0, RELOC, "GICP accepted (NORMAL): converged=1 inliers=1000 mean_error=0.012345 rank=3"),
        (10.0, RELOC, "Localization state NORMAL -> SUSPECT: velocity anomaly"),
        (11.0, RELOC, "GICP rejected (SUSPECT): converged=1 inliers=900 mean_error=0.800000 finite=1"),
        (12.0, RELOC, "global relocalization accepted: candidate kf=3 dist=1.000 yaw=0.0deg mean_error=0.0123 "
                      "hypotheses=2 time=0.50s pose=(5.00, 0.50) candidates=4"),
        (12.5, RELOC, XSS_LINE),
        (13.0, "some_other_node", "GICP accepted (NORMAL): mean_error=9.9 must be ignored"),
    ]
    for t, name, text in logs:
        log = Log()
        log.name, log.msg, log.level = name, text, 20
        write("/rosout", log, t)
    del writer
    return {"distance_m": 0.5 * duration, "max_jump_m": 0.5, "max_jump_at_s": 10.0, "goals": 1,
            "succeeded": 1}
