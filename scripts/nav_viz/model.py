"""Pure data model and derived metrics for navigation run visualisation.

No ROS imports. ``extract.py`` fills a :class:`RawRun` from a bag and
:func:`assemble_run` turns it into the :class:`RunData` that ``render.py``
draws. A simulator (or ``--from-json``) can produce a ``RunData`` directly.

Time is always bag time in seconds (float). Series are lists of tuples whose
first element is the time.
"""

from __future__ import annotations

import bisect
from copy import deepcopy
import math
import re
from dataclasses import dataclass, field
from typing import Any, Final, NamedTuple

SCHEMA_VERSION: Final = 1

STATE_NAMES: Final = ("NORMAL", "OBS_DEGRADED", "SUSPECT", "LOST", "INITIALIZING")
GOAL_RESULT_CODES: Final = {4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED"}

CMD_TOPICS: Final = ("/cmd_vel_chassis", "/control/nav_cmd_vel", "/cmd_vel_controller")
EXPECTED_SOURCES: Final = (
    "/tf",
    "/tf_static",
    "/localization/odometry",
    "/localization/state",
    "/localization/pose_trusted",
    "/localization/reloc_status",
    "/goal_pose",
    "/initialpose",
    "/plan",
    "/local_plan",
    *CMD_TOPICS,
    "/navigate_to_pose/_action/status",
    "/navigate_to_pose/_action/feedback",
    "/rosout",
)
RELOC_LOGGER: Final = "small_gicp_relocalization"

PATH_MIN_DT: Final = 0.02  # seconds between kept path samples (<= 50 Hz)
SPEED_DIFF_WINDOW: Final = 0.1  # seconds, finite-difference speed window
GOAL_MATCH_WINDOW: Final = 60.0  # seconds, goal_pose -> action goal pairing
PLAN_MAX_POINTS: Final = 200


class PathSample(NamedTuple):
    """Robot pose in the map frame plus the continuous odom-frame position."""

    t: float
    x: float
    y: float
    yaw: float
    ox: float
    oy: float
    speed: float


class RegSample(NamedTuple):
    t: float
    mean_error: float
    accepted: bool
    state: str


class StateChange(NamedTuple):
    t: float
    state: str
    reason: str


@dataclass
class Goal:
    index: int = 0
    t: float = 0.0
    x: float | None = None
    y: float | None = None
    yaw: float | None = None
    result: str | None = None  # SUCCEEDED / CANCELED / ABORTED / None (unfinished)
    t_result: float | None = None
    name: str = ""
    plan: list[tuple[float, float]] = field(default_factory=list)
    uuid: str = ""
    # where x/y came from: "goal_pose" (preferred) or "plan" (last pose of the
    # first /plan after the action goal was accepted: the "planned goal")
    pos_source: str = ""

    @property
    def label(self) -> str:
        return self.name or f"Goal {self.index}"


@dataclass
class Event:
    t: float
    kind: str
    text: str
    x: float | None = None
    y: float | None = None


@dataclass
class RunData:
    title: str = "Navigation run"
    bag_path: str = ""
    t0: float = 0.0
    t1: float = 0.0
    path: list[PathSample] = field(default_factory=list)
    speed_actual: list[tuple[float, float]] = field(default_factory=list)
    yaw_actual: list[tuple[float, float]] = field(default_factory=list)
    speed_cmd: list[tuple[float, float]] = field(default_factory=list)
    yaw_cmd: list[tuple[float, float]] = field(default_factory=list)
    cmd_topic: str | None = None
    states: list[StateChange] = field(default_factory=list)
    trusted: list[tuple[float, bool]] = field(default_factory=list)
    map_odom: list[tuple[float, float, float, float]] = field(default_factory=list)
    registrations: list[RegSample] = field(default_factory=list)
    goals: list[Goal] = field(default_factory=list)
    # nav2 feedback.distance_remaining rows: (t, distance_m, goal index)
    goal_distance: list[tuple[float, float, int]] = field(default_factory=list)
    events: list[Event] = field(default_factory=list)
    sources: dict[str, int] = field(default_factory=dict)
    notes: list[str] = field(default_factory=list)
    dropped: dict[str, int] = field(default_factory=dict)
    # Optional simulator ground truth: (t, x, y, yaw) of the robot in the GAZEBO
    # WORLD frame, exactly as recorded. ``gt_info`` says where it came from;
    # ``gt_alignment`` is the world->map alignment (see apply_ground_truth).
    ground_truth: list[tuple[float, float, float, float]] = field(default_factory=list)
    gt_info: dict[str, Any] = field(default_factory=dict)
    gt_alignment: dict[str, Any] | None = None

    # -- serialisation -----------------------------------------------------
    def to_dict(self) -> dict[str, Any]:
        out: dict[str, Any] = {"schema": SCHEMA_VERSION}
        for name in self.__dataclass_fields__:
            value = getattr(self, name)
            if name == "goals":
                out[name] = [_goal_to_dict(g) for g in value]
            elif name == "events":
                out[name] = [
                    {"t": e.t, "kind": e.kind, "text": e.text, "x": e.x, "y": e.y} for e in value
                ]
            elif isinstance(value, list):
                out[name] = [list(item) for item in value]
            elif name in ("gt_info", "gt_alignment"):
                out[name] = deepcopy(value)
            else:
                out[name] = value
        return out

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "RunData":
        if not isinstance(data, dict):
            raise ValueError("run json must be an object")
        schema = data.get("schema", SCHEMA_VERSION)
        if schema != SCHEMA_VERSION:
            raise ValueError(f"unsupported run json schema {schema!r}")
        run = cls()
        for name in ("title", "bag_path", "cmd_topic"):
            if name in data:
                setattr(run, name, data[name])
        run.t0 = _num(data.get("t0"), 0.0)
        run.t1 = _num(data.get("t1"), 0.0)
        run.path = [PathSample(*(_num(v) for v in row)) for row in data.get("path", [])]
        for name in ("speed_actual", "yaw_actual", "speed_cmd", "yaw_cmd"):
            setattr(run, name, [(_num(r[0]), _num(r[1])) for r in data.get(name, [])])
        run.states = [
            StateChange(_num(r[0]), str(r[1]), str(r[2])) for r in data.get("states", [])
        ]
        run.trusted = [(_num(r[0]), bool(r[1])) for r in data.get("trusted", [])]
        run.map_odom = [tuple(_num(v) for v in r[:4]) for r in data.get("map_odom", [])]  # type: ignore[misc]
        run.registrations = [
            RegSample(_num(r[0]), _num(r[1]), bool(r[2]), str(r[3]))
            for r in data.get("registrations", [])
        ]
        run.goals = [_goal_from_dict(g) for g in data.get("goals", [])]
        run.goal_distance = [(_num(r[0]), _num(r[1]), int(r[2])) for r in data.get("goal_distance", [])]
        run.events = [
            Event(
                _num(e.get("t")),
                str(e.get("kind", "")),
                str(e.get("text", "")),
                _opt_num(e.get("x")),
                _opt_num(e.get("y")),
            )
            for e in data.get("events", [])
        ]
        run.sources = {str(k): int(v) for k, v in dict(data.get("sources", {})).items()}
        run.notes = [str(n) for n in data.get("notes", [])]
        run.dropped = {str(k): int(v) for k, v in dict(data.get("dropped", {})).items()}
        run.ground_truth = [tuple(_num(v) for v in r[:4]) for r in data.get("ground_truth", [])]  # type: ignore[misc]
        run.gt_info = dict(data.get("gt_info") or {})
        alignment = data.get("gt_alignment")
        run.gt_alignment = dict(alignment) if isinstance(alignment, dict) else None
        return run

    # -- sanitising --------------------------------------------------------
    def sanitized(self) -> "RunData":
        """Copy with non-finite rows and backwards timestamps dropped (and counted)."""
        out = RunData(
            title=self.title,
            bag_path=self.bag_path,
            cmd_topic=self.cmd_topic,
            sources=dict(self.sources),
            notes=list(self.notes),
            dropped=dict(self.dropped),
        )
        drop = out.dropped
        out.path = [PathSample(*r) for r in clean_rows(self.path, "path", drop)]
        out.speed_actual = clean_rows(self.speed_actual, "speed_actual", drop)
        out.yaw_actual = clean_rows(self.yaw_actual, "yaw_actual", drop)
        out.speed_cmd = clean_rows(self.speed_cmd, "speed_cmd", drop)
        out.yaw_cmd = clean_rows(self.yaw_cmd, "yaw_cmd", drop)
        out.states = [StateChange(*r) for r in clean_rows(self.states, "states", drop)]
        out.trusted = clean_rows(self.trusted, "trusted", drop)
        out.ground_truth = clean_rows(self.ground_truth, "ground_truth", drop)
        out.gt_info = deepcopy(self.gt_info)
        out.gt_alignment = deepcopy(self.gt_alignment)
        out.goal_distance = clean_rows(self.goal_distance, "goal_distance", drop)
        out.map_odom = clean_rows(self.map_odom, "map_odom", drop)
        out.registrations = [
            RegSample(*r) for r in clean_rows(self.registrations, "registrations", drop)
        ]
        goals: list[Goal] = []
        for g in self.goals:
            if not math.isfinite(g.t):
                drop["goals_nonfinite"] = drop.get("goals_nonfinite", 0) + 1
                continue
            copy = Goal(**{k: getattr(g, k) for k in Goal.__dataclass_fields__})
            for attr in ("x", "y", "yaw"):
                v = getattr(copy, attr)
                if v is not None and not math.isfinite(v):
                    setattr(copy, attr, None)
            if copy.x is None or copy.y is None:
                copy.x = copy.y = None
            if copy.t_result is not None and not math.isfinite(copy.t_result):
                copy.t_result = None
            copy.plan = [(px, py) for px, py in copy.plan if math.isfinite(px) and math.isfinite(py)]
            goals.append(copy)
        out.goals = sorted(goals, key=lambda g: g.t)
        events: list[Event] = []
        for e in self.events:
            if not math.isfinite(e.t):
                drop["events_nonfinite"] = drop.get("events_nonfinite", 0) + 1
                continue
            ex, ey = e.x, e.y
            if ex is None or ey is None or not (math.isfinite(ex) and math.isfinite(ey)):
                ex = ey = None
            events.append(Event(e.t, e.kind, e.text, ex, ey))
        out.events = sorted(events, key=lambda e: e.t)
        out.t0, out.t1 = _time_bounds(self, out)
        return out


def _goal_to_dict(g: Goal) -> dict[str, Any]:
    return {
        "index": g.index, "t": g.t, "x": g.x, "y": g.y, "yaw": g.yaw, "result": g.result,
        "t_result": g.t_result, "name": g.name, "plan": [list(p) for p in g.plan],
        "uuid": g.uuid, "pos_source": g.pos_source,
    }


def _goal_from_dict(d: dict[str, Any]) -> Goal:
    return Goal(
        index=int(d.get("index", 0)),
        t=_num(d.get("t")),
        x=_opt_num(d.get("x")),
        y=_opt_num(d.get("y")),
        yaw=_opt_num(d.get("yaw")),
        result=d.get("result"),
        t_result=_opt_num(d.get("t_result")),
        name=str(d.get("name", "")),
        plan=[(_num(p[0]), _num(p[1])) for p in d.get("plan", [])],
        uuid=str(d.get("uuid", "")),
        pos_source=str(d.get("pos_source", "")),
    )


def _num(value: Any, default: float = math.nan) -> float:
    if value is None or isinstance(value, bool):
        return default if value is None else float(value)
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def _opt_num(value: Any) -> float | None:
    return None if value is None else _num(value)


def _is_num(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def clean_rows(rows: list, label: str, dropped: dict[str, int]) -> list:
    """Drop rows with non-finite numbers or a time earlier than the previous kept row."""
    out: list = []
    last = -math.inf
    nonfinite = backwards = 0
    for row in rows:
        if not _is_num(row[0]) or any(_is_num(v) and not math.isfinite(v) for v in row):
            nonfinite += 1
            continue
        if row[0] < last:
            backwards += 1
            continue
        last = row[0]
        out.append(row if isinstance(row, tuple) else tuple(row))
    if nonfinite:
        dropped[f"{label}_nonfinite"] = dropped.get(f"{label}_nonfinite", 0) + nonfinite
    if backwards:
        dropped[f"{label}_nonmonotonic"] = dropped.get(f"{label}_nonmonotonic", 0) + backwards
    return out


def _time_bounds(src: RunData, clean: RunData) -> tuple[float, float]:
    """Bag span: the declared t0/t1 when finite and ordered, else the data extent."""
    if math.isfinite(src.t0) and math.isfinite(src.t1) and src.t1 >= src.t0 and (
        src.t1 > src.t0 or src.t0 != 0.0
    ):
        return src.t0, src.t1
    times: list[float] = []
    for series in (clean.path, clean.speed_actual, clean.speed_cmd, clean.yaw_cmd,
                   clean.states, clean.trusted, clean.map_odom, clean.registrations):
        if series:
            times.extend((series[0][0], series[-1][0]))
    times.extend(g.t for g in clean.goals)
    times.extend(e.t for e in clean.events)
    if not times:
        t0 = src.t0 if math.isfinite(src.t0) else 0.0
        return t0, t0
    return min(times), max(times)


# ---------------------------------------------------------------------------
# geometry helpers
# ---------------------------------------------------------------------------

def quat_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def compose_se2(
    m: tuple[float, float, float], b: tuple[float, float, float]
) -> tuple[float, float, float]:
    """(x, y, yaw) of ``m ∘ b`` (b expressed in m's child frame)."""
    c, s = math.cos(m[2]), math.sin(m[2])
    return (m[0] + c * b[0] - s * b[1], m[1] + s * b[0] + c * b[1], wrap_angle(m[2] + b[2]))


def nearest_index(times: list[float], t: float) -> int:
    """Index of the entry of sorted ``times`` closest to ``t`` (-1 when empty)."""
    if not times:
        return -1
    i = bisect.bisect_left(times, t)
    if i <= 0:
        return 0
    if i >= len(times):
        return len(times) - 1
    return i if times[i] - t < t - times[i - 1] else i - 1


def build_path(
    base: list[tuple[float, float, float, float]],
    map_odom: list[tuple[float, float, float, float]],
    min_dt: float = PATH_MIN_DT,
) -> list[PathSample]:
    """map->base = (map->odom nearest in time) ∘ (odom->base). Speed filled by caller.

    ``base`` rows are (t, x, y, yaw) in the odom frame; ``map_odom`` rows are
    (t, x, y, yaw). An empty ``map_odom`` means identity.
    """
    mo_times = [r[0] for r in map_odom]
    out: list[PathSample] = []
    last_t = -math.inf
    for t, bx, by, byaw in base:
        if t - last_t < min_dt:
            continue
        last_t = t
        if map_odom:
            row = map_odom[nearest_index(mo_times, t)]
            x, y, yaw = compose_se2((row[1], row[2], row[3]), (bx, by, byaw))
        else:
            x, y, yaw = bx, by, byaw
        out.append(PathSample(t, x, y, yaw, bx, by, 0.0))
    return out


def finite_difference_speed(
    samples: list[PathSample], window: float = SPEED_DIFF_WINDOW
) -> list[tuple[float, float]]:
    """Speed from the continuous odom-frame position over >= ``window`` seconds."""
    out: list[tuple[float, float]] = []
    if len(samples) < 2:
        return out
    anchor = samples[0]
    for s in samples[1:]:
        dt = s.t - anchor.t
        if dt >= window:
            out.append((s.t, math.hypot(s.ox - anchor.ox, s.oy - anchor.oy) / dt))
            anchor = s
    return out


def attach_speed(samples: list[PathSample], speed: list[tuple[float, float]]) -> list[PathSample]:
    if not speed:
        return samples
    times = [r[0] for r in speed]
    return [s._replace(speed=speed[nearest_index(times, s.t)][1]) for s in samples]


# ---------------------------------------------------------------------------
# log parsing (small_gicp_relocalization /rosout lines; text is untrusted)
# ---------------------------------------------------------------------------

_FLOAT = r"[-+]?(?:\d+\.?\d*(?:[eE][-+]?\d+)?|nan|inf)"
_RE_STATE = re.compile(r"Localization state (\w+) -> (\w+): ?(.*)", re.S)
_RE_GICP = re.compile(r"GICP (accepted|rejected) \((\w+)\).*?mean_error=(" + _FLOAT + ")", re.S | re.I)
_RE_GLOBAL = re.compile(
    r"global relocalization accepted: candidate kf=(\d+).*?mean_error=(" + _FLOAT + ")"
    r"(?:.*?pose=\((" + _FLOAT + "), (" + _FLOAT + r")\))?",
    re.S,
)
_RE_SEED = re.compile(r"Queued .*seed", re.S | re.I)


@dataclass
class LogInfo:
    kind: str  # state | reg | global_reloc | lio_restart | seed
    text: str
    state_from: str = ""
    state_to: str = ""
    reason: str = ""
    accepted: bool = False
    reg_state: str = ""
    mean_error: float = math.nan
    x: float | None = None
    y: float | None = None


def parse_log_line(text: str) -> LogInfo | None:
    m = _RE_STATE.search(text)
    if m:
        return LogInfo("state", text, m.group(1), m.group(2), m.group(3).strip())
    m = _RE_GICP.search(text)
    if m:
        return LogInfo(
            "reg", text, accepted=m.group(1).lower() == "accepted", reg_state=m.group(2),
            mean_error=float(m.group(3)),
        )
    m = _RE_GLOBAL.search(text)
    if m:
        info = LogInfo("global_reloc", text, mean_error=float(m.group(2)))
        if m.group(3) is not None:
            info.x, info.y = float(m.group(3)), float(m.group(4))
        return info
    if _RE_SEED.search(text):
        kind = "lio_restart" if re.search(r"LIO restart", text, re.I) else "seed"
        return LogInfo(kind, text)
    return None


def parse_state_text(text: str) -> tuple[str, str]:
    """``"STATE: reason [..]"`` -> (STATE, reason)."""
    head, _, rest = text.partition(":")
    return head.strip(), rest.strip()


# ---------------------------------------------------------------------------
# goals
# ---------------------------------------------------------------------------

def build_goals(
    goal_poses: list[tuple[float, float, float, float]],
    status_events: list[tuple[float, str, int]],
    plans: dict[int, list[tuple[float, float]]] | None = None,
    uuid_plans: dict[str, list[tuple[float, float]]] | None = None,
) -> list[Goal]:
    """Pair /goal_pose messages with action goal uuids and their terminal status.

    ``goal_poses``: (t, x, y, yaw). ``status_events``: (t, uuid, status code),
    time-sorted. ``plans`` maps a goal_pose index to the first plan after it;
    ``uuid_plans`` maps an action goal uuid to the first plan after it was
    accepted. /goal_pose is the preferred position source; an action goal
    without one gets the last pose of its plan (the "planned goal"), and
    without a plan an unknown position.
    """
    plans = plans or {}
    uuid_plans = uuid_plans or {}
    goals = [
        Goal(t=t, x=x, y=y, yaw=yaw, plan=list(plans.get(i, [])), pos_source="goal_pose")
        for i, (t, x, y, yaw) in enumerate(goal_poses)
    ]
    first_seen: dict[str, float] = {}
    terminal: dict[str, tuple[float, str]] = {}
    for t, uuid, code in status_events:
        first_seen.setdefault(uuid, t)
        if code in GOAL_RESULT_CODES and uuid not in terminal:
            terminal[uuid] = (t, GOAL_RESULT_CODES[code])
    matched: set[int] = set()
    for uuid, t_u in sorted(first_seen.items(), key=lambda kv: kv[1]):
        pick = None
        for i in range(len(goals) - 1, -1, -1):
            if i in matched or i >= len(goal_poses):
                continue
            if goals[i].t <= t_u + 0.2 and t_u - goals[i].t <= GOAL_MATCH_WINDOW:
                pick = i
                break
        if pick is None:
            goals.append(Goal(t=t_u))
            pick = len(goals) - 1
        matched.add(pick)
        goal = goals[pick]
        goal.uuid = uuid
        planned = uuid_plans.get(uuid) or []
        if not goal.plan and planned:
            goal.plan = list(planned)
        if goal.x is None and len(planned) >= 1:
            goal.x, goal.y = planned[-1]
            goal.pos_source = "plan"
        if uuid in terminal:
            goal.t_result, goal.result = terminal[uuid]
    goals.sort(key=lambda g: g.t)
    for n, g in enumerate(goals, 1):
        g.index = n
    return goals


FEEDBACK_MIN_DT: Final = 0.1  # seconds between kept feedback rows per goal
FEEDBACK_SETTLE: Final = 0.5  # drop exact-0 distances this soon after the first feedback


def goal_feedback_rows(
    goals: list[Goal], feedback: list[tuple[float, str, float, float, float]]
) -> list[tuple[float, float, int]]:
    """nav2 ``distance_remaining`` as (t, distance, goal index), thinned per goal.

    nav2 publishes 0.0 before the first plan exists; those leading zeros are
    dropped so each goal does not start with a fake arrival.
    """
    by_uuid = {g.uuid: g.index for g in goals if g.uuid}
    first: dict[str, float] = {}
    last: dict[str, float] = {}
    rows: list[tuple[float, float, int]] = []
    for t, uuid, dist, _x, _y in feedback:
        index = by_uuid.get(uuid)
        if index is None:
            continue
        first.setdefault(uuid, t)
        if dist == 0.0 and t - first[uuid] < FEEDBACK_SETTLE:
            continue
        if t - last.get(uuid, -math.inf) < FEEDBACK_MIN_DT:
            continue
        last[uuid] = t
        rows.append((t, dist, index))
    return rows


def goal_end_time(goals: list[Goal], i: int, t_end: float) -> float:
    g = goals[i]
    if g.t_result is not None:
        return g.t_result
    return goals[i + 1].t if i + 1 < len(goals) else t_end


def goal_distance_segments(
    run: RunData, skip_goals: frozenset[int] = frozenset()
) -> list[list[tuple[float, float]]]:
    """Straight-line map distance from the robot to the active goal, one segment per
    goal interval. Goals whose ``index`` is in ``skip_goals`` are left out."""
    goals = run.goals
    if not goals or not run.path:
        return []
    starts = [g.t for g in goals]
    segs: dict[int, list[tuple[float, float]]] = {}
    for s in run.path:
        i = bisect.bisect_right(starts, s.t) - 1
        if i < 0 or goals[i].x is None or goals[i].y is None or goals[i].index in skip_goals:
            continue
        if s.t > goal_end_time(goals, i, run.t1):
            continue
        segs.setdefault(i, []).append((s.t, math.hypot(goals[i].x - s.x, goals[i].y - s.y)))
    return [segs[i] for i in sorted(segs)]


def goal_distance_series(run: RunData) -> dict[str, list[list[tuple[float, float]]]]:
    """Distance to the active goal per source.

    ``feedback``: nav2 ``distance_remaining`` for goals that have feedback;
    ``straight``: straight-line distance to the goal position for the others.
    """
    by_goal: dict[int, list[tuple[float, float]]] = {}
    for t, d, index in run.goal_distance:
        by_goal.setdefault(index, []).append((t, d))
    return {
        "feedback": [by_goal[i] for i in sorted(by_goal)],
        "straight": goal_distance_segments(run, frozenset(by_goal)),
    }


# ---------------------------------------------------------------------------
# metrics
# ---------------------------------------------------------------------------

def distance_travelled(path: list[PathSample]) -> float:
    """Length of the continuous odom-frame trajectory (immune to map->odom jumps)."""
    total = 0.0
    for a, b in zip(path, path[1:]):
        total += math.hypot(b.ox - a.ox, b.oy - a.oy)
    return total


def goal_counts(goals: list[Goal]) -> dict[str, int]:
    counts = {"total": len(goals), "succeeded": 0, "aborted": 0, "canceled": 0, "unfinished": 0}
    for g in goals:
        key = {"SUCCEEDED": "succeeded", "ABORTED": "aborted", "CANCELED": "canceled"}.get(
            g.result or "", "unfinished"
        )
        counts[key] += 1
    return counts


def trusted_percent(trusted: list[tuple[float, bool]], t_end: float) -> float | None:
    """Time-weighted % of covered time with pose_trusted true (held between samples)."""
    if not trusted:
        return None
    covered = good = 0.0
    for i, (t, value) in enumerate(trusted):
        nxt = trusted[i + 1][0] if i + 1 < len(trusted) else max(t_end, t)
        dt = max(0.0, nxt - t)
        covered += dt
        if value:
            good += dt
    if covered <= 0.0:
        return 100.0 if trusted[-1][1] else 0.0
    return 100.0 * good / covered


def state_transitions(states: list[StateChange]) -> int:
    return sum(1 for a, b in zip(states, states[1:]) if a.state != b.state)


def map_odom_steps(map_odom: list[tuple[float, float, float, float]]) -> list[tuple[float, float]]:
    return [(b[0], math.hypot(b[1] - a[1], b[2] - a[2])) for a, b in zip(map_odom, map_odom[1:])]


def map_odom_offsets(map_odom: list[tuple[float, float, float, float]]) -> list[tuple[float, float]]:
    if not map_odom:
        return []
    x0, y0 = map_odom[0][1], map_odom[0][2]
    return [(r[0], math.hypot(r[1] - x0, r[2] - y0)) for r in map_odom]


def largest_map_odom_jump(map_odom: list[tuple[float, float, float, float]]) -> float | None:
    steps = map_odom_steps(map_odom)
    if not steps:
        return None
    return max(v for _, v in steps)


def largest_map_odom_jump_at(map_odom: list[tuple[float, float, float, float]]) -> tuple[float, float] | None:
    """(jump in m, bag time of the sample that completed the jump); first one on ties."""
    steps = map_odom_steps(map_odom)
    if not steps:
        return None
    t, v = max(steps, key=lambda s: s[1])
    return v, t


def state_at(states: list[StateChange], t: float) -> StateChange | None:
    i = bisect.bisect_right([s.t for s in states], t) - 1
    return states[i] if i >= 0 else None


def band_segments(
    rows: list[tuple[float, Any]], t_end: float
) -> list[tuple[float, float, Any]]:
    """Step series -> [(t_start, t_end, value)], each held until the next sample."""
    out = []
    for i, row in enumerate(rows):
        end = rows[i + 1][0] if i + 1 < len(rows) else max(t_end, row[0])
        out.append((row[0], end, row[1]))
    return out


def event_position(run: RunData, ev: Event, max_gap: float = 5.0) -> tuple[float, float] | None:
    """Map-frame position of an event: its own, else the robot's at that time."""
    if ev.x is not None and ev.y is not None:
        return ev.x, ev.y
    if not run.path:
        return None
    times = [s.t for s in run.path]
    s = run.path[nearest_index(times, ev.t)]
    return (s.x, s.y) if abs(s.t - ev.t) <= max_gap else None


def summarize(run: RunData) -> dict[str, Any]:
    """Key metrics for regression comparison (full precision, no decimation)."""
    speeds = [v for _, v in run.speed_actual]
    counts = goal_counts(run.goals)
    jump_at = largest_map_odom_jump_at(run.map_odom)
    present = [t for t in EXPECTED_SOURCES if run.sources.get(t, 0) > 0]
    return {
        "title": run.title,
        "bag_path": run.bag_path,
        "start_unix": run.t0,
        "duration_s": max(0.0, run.t1 - run.t0),
        "distance_m": distance_travelled(run.path) if run.path else None,
        "mean_speed_mps": (sum(speeds) / len(speeds)) if speeds else None,
        "max_speed_mps": max(speeds) if speeds else None,
        "goals_total": counts["total"],
        "goals_succeeded": counts["succeeded"],
        "goals_aborted": counts["aborted"],
        "goals_canceled": counts["canceled"],
        "goals_unfinished": counts["unfinished"],
        "pose_trusted_percent": trusted_percent(run.trusted, run.t1),
        "state_transitions": state_transitions(run.states),
        "global_reloc_accepted": sum(1 for e in run.events if e.kind == "global_reloc"),
        "max_map_odom_jump_m": largest_map_odom_jump(run.map_odom),
        "max_map_odom_jump_at_s": None if jump_at is None else jump_at[1] - run.t0,
        "gicp_accepted": sum(1 for r in run.registrations if r.accepted),
        "gicp_rejected": sum(1 for r in run.registrations if not r.accepted),
        "sources_present": present,
        "sources_missing": [t for t in EXPECTED_SOURCES if t not in present],
        "dropped": dict(run.dropped),
        **ground_truth_summary(run),
    }


# ---------------------------------------------------------------------------
# simulator ground truth (optional): world->map alignment and error metrics
# ---------------------------------------------------------------------------
#
# The truth is the robot pose in the Gazebo WORLD frame; the node's estimate is
# in the MAP frame. The two differ by an unknown rigid 2D transform, estimated
# from the first seconds of the run in which the localization is trusted to be
# right (assumption: the node is correct there). ``gt_alignment`` stores the
# pose of the map frame expressed in the world frame (tf "world->map"):
#   p_world = R(yaw) p_map + (x, y)      p_map = R(-yaw) (p_world - (x, y))

GT_ALIGN_WINDOW: Final = 8.0  # seconds of data used for the automatic alignment
GT_MIN_SAMPLES: Final = 20  # paired samples the window needs
GT_MIN_SPAN: Final = 1.0  # seconds the paired samples must cover
GT_MAX_RESIDUAL_M: Final = 0.3  # RMS alignment residual above which the truth is not drawn
GT_ROT_FROM_POSITION_M: Final = 1.5  # window extent needed to take the rotation from positions
GT_MAX_GAP: Final = 0.5  # seconds: no truth interpolation across a larger gap
GT_WRONG_M: Final = 0.5  # "wrong" threshold of the trusted_wrong_percent metric
GT_EVENT_M: Final = 1.0  # a trusted pose this far off the truth raises the TRUSTED BUT WRONG event
GT_ALIGN_SKIP_STATES: Final = ("SUSPECT", "LOST", "INITIALIZING")
GT_NOTE_PREFIX: Final = "Ground truth alignment: "  # notes apply_ground_truth owns
GT_TOPIC: Final = "/sim/ground_truth"  # what nav_record.sh --ground-truth records
GT_DEFAULT_ENTITY: Final = "sentry_robot"
GT_MIN_DT: Final = PATH_MIN_DT  # seconds between kept truth samples
GT_NAMES_SEEN_MAX: Final = 12
GT_MAX_CANDIDATES: Final = 12  # transform indices tried when the bridge delivers no names
GT_EVENT_KIND: Final = "trusted_wrong"


def pose_to_map(alignment: dict[str, Any], x: float, y: float, yaw: float) -> tuple[float, float, float]:
    """World-frame pose -> map-frame pose with a stored alignment (map pose in world)."""
    c, s = math.cos(alignment["yaw"]), math.sin(alignment["yaw"])
    dx, dy = x - alignment["x"], y - alignment["y"]
    return (c * dx + s * dy, -s * dx + c * dy, wrap_angle(yaw - alignment["yaw"]))


def _frame_tail_match(child: str, entity: str) -> bool:
    """``child`` is the entity itself or ends with it as a whole name segment ("world/sentry_robot",
    "sentry_robot" but not "my_sentry_robot" or "sentry_robot/base_link")."""
    child = child.strip().lstrip("/").replace("::", "/")
    return child == entity or child.endswith("/" + entity)


def pick_entity_transform(
    child_frame_ids: list[str], entity: str
) -> tuple[int, str] | None:
    """Which transform of one bridged ``Pose_V``/TFMessage is the robot: (index, how) or None.

    ros_gz_bridge copies a Gazebo pose's *name* into ``child_frame_id`` only in some versions
    (the Jazzy build installed here leaves it empty), so:
      * some child_frame_id is set: take the one that is / ends with ``entity`` (exact match
        first, then the shortest name); several unrelated entities in the message are fine,
        no match -> None;
      * all child_frame_id empty: the robot is the FIRST transform (the dynamic_pose/info of a
        one-robot world lists the model first, as scripts/smoke_sim_navigation.py assumes).
    """
    if not child_frame_ids:
        return None
    named = [c for c in child_frame_ids if c.strip()]
    if not named:
        return 0, "first"
    hits = [i for i, c in enumerate(child_frame_ids) if c.strip() and _frame_tail_match(c, entity)]
    if not hits:
        return None
    best = min(hits, key=lambda i: (child_frame_ids[i].strip().lstrip("/") != entity,
                                    len(child_frame_ids[i]), i))
    return best, "name"


def interpolate_pose(
    rows: list[tuple[float, float, float, float]], times: list[float], t: float, max_gap: float = GT_MAX_GAP
) -> tuple[float, float, float] | None:
    """Linear (x, y) and shortest-arc yaw interpolation; None outside the data or across a gap."""
    if not rows:
        return None
    i = bisect.bisect_left(times, t)
    if i < len(times) and times[i] == t:
        return rows[i][1], rows[i][2], rows[i][3]
    if i == 0 or i == len(times):
        edge = rows[0] if i == 0 else rows[-1]
        return (edge[1], edge[2], edge[3]) if abs(edge[0] - t) <= max_gap / 2 else None
    a, b = rows[i - 1], rows[i]
    if b[0] - a[0] > max_gap:
        return None
    f = (t - a[0]) / (b[0] - a[0])
    return (a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), wrap_angle(a[3] + f * wrap_angle(b[3] - a[3])))


def _fit_rigid(
    gt: list[tuple[float, float, float]], est: list[tuple[float, float, float]], use_positions: bool
) -> tuple[float, float, float]:
    """(theta, tx, ty) with est ~= R(theta) gt + t. Rotation from the point sets (Umeyama
    2D) when they are spread out, else from the mean yaw difference."""
    n = len(gt)
    gx = sum(p[0] for p in gt) / n
    gy = sum(p[1] for p in gt) / n
    ex = sum(p[0] for p in est) / n
    ey = sum(p[1] for p in est) / n
    if use_positions:
        sxx = sum((g[0] - gx) * (e[0] - ex) + (g[1] - gy) * (e[1] - ey) for g, e in zip(gt, est))
        sxy = sum((g[0] - gx) * (e[1] - ey) - (g[1] - gy) * (e[0] - ex) for g, e in zip(gt, est))
        theta = math.atan2(sxy, sxx)
    else:
        theta = math.atan2(sum(math.sin(e[2] - g[2]) for g, e in zip(gt, est)),
                           sum(math.cos(e[2] - g[2]) for g, e in zip(gt, est)))
    c, s = math.cos(theta), math.sin(theta)
    return theta, ex - (c * gx - s * gy), ey - (s * gx + c * gy)


def _residuals(
    gt: list[tuple[float, float, float]], est: list[tuple[float, float, float]], fit: tuple[float, float, float]
) -> list[float]:
    theta, tx, ty = fit
    c, s = math.cos(theta), math.sin(theta)
    return [math.hypot(c * g[0] - s * g[1] + tx - e[0], s * g[0] + c * g[1] + ty - e[1])
            for g, e in zip(gt, est)]


def _alignment_pairs(
    run: RunData, window: float
) -> list[tuple[float, tuple[float, float, float], tuple[float, float, float]]]:
    """(t, truth world pose, estimate map pose) for the first ``window`` seconds in which the
    localization state is not SUSPECT / LOST / INITIALIZING (counted from the first such sample)."""
    times = [r[0] for r in run.ground_truth]
    out = []
    start = None
    for s in run.path:
        st = state_at(run.states, s.t) if run.states else None
        if st is not None and st.state in GT_ALIGN_SKIP_STATES:
            continue
        g = interpolate_pose(run.ground_truth, times, s.t)
        if g is None:
            continue
        if start is None:
            start = s.t
        if s.t - start > window:
            break
        out.append((s.t, g, (s.x, s.y, s.yaw)))
    return out


def estimate_alignment(
    run: RunData, window: float = GT_ALIGN_WINDOW, origin: tuple[float, float, float] | None = None
) -> dict[str, Any]:
    """World->map alignment of ``run.ground_truth``; always returns a dict with ``status``
    ``ok`` or ``refused`` (and ``reason``). ``origin`` = (x, y, yaw) of the map frame in the
    world frame overrides the estimate (the window is then only used for the residual)."""
    pairs = _alignment_pairs(run, window)
    info: dict[str, Any] = {
        "method": "manual" if origin else "auto", "window_s": window, "samples": len(pairs),
        "span_s": (pairs[-1][0] - pairs[0][0]) if pairs else 0.0,
        "residual_m": None, "max_residual_m": None, "yaw_residual_deg": None,
        "x": None, "y": None, "yaw": None, "status": "refused", "reason": "",
    }
    gt = [p[1] for p in pairs]
    est = [p[2] for p in pairs]
    enough = len(pairs) >= GT_MIN_SAMPLES and info["span_s"] >= GT_MIN_SPAN

    def residuals_for(fit: tuple[float, float, float]) -> None:
        res = _residuals(gt, est, fit)
        info["residual_m"] = math.sqrt(sum(r * r for r in res) / len(res))
        info["max_residual_m"] = max(res)
        dy = [wrap_angle(e[2] - g[2] - fit[0]) for g, e in zip(gt, est)]
        info["yaw_residual_deg"] = math.degrees(math.sqrt(sum(d * d for d in dy) / len(dy)))

    if origin is not None:
        mx, my, myaw = origin
        info.update(x=mx, y=my, yaw=myaw, status="ok")
        if pairs:  # the fit that maps world -> map is the inverse of the stored map pose
            c, s = math.cos(-myaw), math.sin(-myaw)
            residuals_for((-myaw, -(c * mx - s * my), -(s * mx + c * my)))
        if info["residual_m"] is not None and info["residual_m"] > GT_MAX_RESIDUAL_M:
            info["reason"] = (f"explicit origin disagrees with the node's own pose by "
                              f"{info['residual_m']:.2f} m RMS in the first {window:g} s "
                              "(either the origin is wrong or the node was already off)")
        return info
    if not enough:
        info["reason"] = (f"too few samples to align: {len(pairs)} paired samples over {info['span_s']:.1f} s "
                          f"in the first {window:g} s with a usable localization state "
                          f"(need >= {GT_MIN_SAMPLES} samples and >= {GT_MIN_SPAN:g} s)")
        return info

    xs, ys = [g[0] for g in gt], [g[1] for g in gt]
    use_positions = math.hypot(max(xs) - min(xs), max(ys) - min(ys)) >= GT_ROT_FROM_POSITION_M
    fit = _fit_rigid(gt, est, use_positions)
    res = _residuals(gt, est, fit)
    cut = max(3.0 * sorted(res)[len(res) // 2], 0.1)  # one robust round: refit without gross outliers
    keep = [i for i, r in enumerate(res) if r <= cut]
    if GT_MIN_SAMPLES <= len(keep) < len(res) and len(keep) >= 0.5 * len(res):
        fit = _fit_rigid([gt[i] for i in keep], [est[i] for i in keep], use_positions)
    residuals_for(fit)
    theta, tx, ty = fit
    c, s = math.cos(-theta), math.sin(-theta)  # invert: pose of the map frame in the world
    info.update(x=-(c * tx - s * ty), y=-(s * tx + c * ty), yaw=wrap_angle(-theta))
    info["rotation_from"] = "positions" if use_positions else "yaw (window nearly stationary)"
    if info["residual_m"] > GT_MAX_RESIDUAL_M:
        info["reason"] = (f"alignment residual {info['residual_m']:.2f} m RMS is above {GT_MAX_RESIDUAL_M:g} m: "
                          f"truth and the node's pose are not one rigid transform apart in the first "
                          f"{window:g} s (wrong entity, node already off, or unsynchronised clocks)")
        return info
    info["status"] = "ok"
    return info


def choose_ground_truth_candidate(
    run: RunData,
    candidates: dict[int, list[tuple[float, float, float, float]]],
    window: float = GT_ALIGN_WINDOW,
    origin: tuple[float, float, float] | None = None,
) -> None:
    """The bridge gave no entity names: every transform index is a candidate for "the robot".
    Pick the index whose motion fits the node's own path best (lowest alignment residual in the
    window); ties within 2 cm go to the lowest index (the model comes before its links).
    Fills ``run.ground_truth`` and the provenance in ``run.gt_info``."""
    scored: dict[int, float] = {}
    for index, rows in sorted(candidates.items()):
        run.ground_truth = [r for r in clean_rows(list(rows), "ground_truth", {})]
        residual = estimate_alignment(run, window, origin).get("residual_m")
        if residual is not None:
            scored[index] = residual
    best = 0
    if scored:
        floor = min(scored.values())
        best = min(i for i, r in scored.items() if r <= floor + 0.02)
    run.ground_truth = list(candidates.get(best, []))
    run.gt_info["picked_index"] = best
    run.gt_info["candidate_residuals"] = {str(i): round(r, 4) for i, r in scored.items()}
    run.notes.append(
        "Ground truth: the bridged TFMessage has no child_frame_id (ros_gz_bridge drops the Gazebo entity name), "
        f"so transform #{best} of every message was used as '{run.gt_info.get('entity', '')}'"
        + (f" (best fit of {len(scored)} candidates by alignment residual: "
           + ", ".join(f"#{i} {r:.2f} m" for i, r in sorted(scored.items())[:6]) + ")." if scored else
           " (no candidate could be scored, kept the first)."))


def trusted_at(trusted: list[tuple[float, bool]], times: list[float], t: float) -> bool | None:
    i = bisect.bisect_right(times, t) - 1
    return trusted[i][1] if i >= 0 else None


def position_errors(run: RunData) -> list[tuple[float, float, float]]:
    """(t, position error m, |yaw error| deg) at every path sample that has truth; [] unless the
    alignment is ``ok``. Estimate and (aligned) truth are both in the map frame."""
    al = run.gt_alignment
    if not run.ground_truth or not run.path or not al or al.get("status") != "ok":
        return []
    times = [r[0] for r in run.ground_truth]
    out = []
    for s in run.path:
        g = interpolate_pose(run.ground_truth, times, s.t)
        if g is None:
            continue
        gx, gy, gyaw = pose_to_map(al, *g)
        out.append((s.t, math.hypot(s.x - gx, s.y - gy), math.degrees(abs(wrap_angle(s.yaw - gyaw)))))
    return out


def ground_truth_map_path(run: RunData) -> list[tuple[float, float, float, float]]:
    """The truth series (t, x, y, yaw) in the map frame; [] unless the alignment is ``ok``."""
    al = run.gt_alignment
    if not run.ground_truth or not al or al.get("status") != "ok":
        return []
    return [(t, *pose_to_map(al, x, y, yaw)) for t, x, y, yaw in run.ground_truth]


class GroundTruthStats(NamedTuple):
    max_error: float | None
    final_error: float | None
    trusted_wrong_percent: float | None
    trusted_seconds: float
    first_wrong: tuple[float, float] | None  # (t, error) first trusted sample above GT_EVENT_M


def ground_truth_stats(run: RunData, errors: list[tuple[float, float, float]] | None = None) -> GroundTruthStats:
    errors = position_errors(run) if errors is None else errors
    if not errors:
        return GroundTruthStats(None, None, None, 0.0, None)
    trusted_times = [r[0] for r in run.trusted]
    dts = sorted(b[0] - a[0] for a, b in zip(errors, errors[1:]) if b[0] > a[0])
    typical = dts[len(dts) // 2] if dts else 0.0
    trusted_s = wrong_s = 0.0
    first_wrong = None
    for i, (t, err, _yaw) in enumerate(errors):
        if not run.trusted or trusted_at(run.trusted, trusted_times, t) is not True:
            continue
        dt = min(errors[i + 1][0] - t, GT_MAX_GAP) if i + 1 < len(errors) else typical
        trusted_s += dt
        if err > GT_WRONG_M:
            wrong_s += dt
        if first_wrong is None and err > GT_EVENT_M:
            first_wrong = (t, err)
    pct = 100.0 * wrong_s / trusted_s if trusted_s > 0 else None
    return GroundTruthStats(max(e[1] for e in errors), errors[-1][1], pct, trusted_s, first_wrong)


def ground_truth_summary(run: RunData) -> dict[str, Any]:
    """The summary.json fields; all None (and ``gt_status`` "none") when the run has no truth."""
    al = run.gt_alignment
    if not run.ground_truth or not al:
        return {"max_position_error_m": None, "final_position_error_m": None,
                "trusted_wrong_percent": None, "gt_alignment_residual_m": None, "gt_status": "none"}
    stats = ground_truth_stats(run)
    return {"max_position_error_m": stats.max_error, "final_position_error_m": stats.final_error,
            "trusted_wrong_percent": stats.trusted_wrong_percent,
            "gt_alignment_residual_m": al.get("residual_m"), "gt_status": al.get("status", "none")}


def apply_ground_truth(
    run: RunData, window: float = GT_ALIGN_WINDOW, origin: tuple[float, float, float] | None = None
) -> None:
    """(Re)compute everything derived from ``run.ground_truth``: the alignment, the notes and the
    TRUSTED BUT WRONG event. Idempotent, so a CLI flag can redo it on loaded JSON."""
    run.events = [e for e in run.events if e.kind != GT_EVENT_KIND]
    run.notes = [n for n in run.notes if not n.startswith(GT_NOTE_PREFIX)]
    if not run.ground_truth:
        run.gt_alignment = None
        return
    al = estimate_alignment(run, window, origin)
    run.gt_alignment = al
    if al["status"] != "ok":
        run.notes.append(f"{GT_NOTE_PREFIX}not drawn: {al['reason']}. Use --gt-origin X Y YAW to give the "
                         "world->map pose explicitly.")
        return
    how = ("explicit --gt-origin" if al["method"] == "manual" else
           f"estimated from {al['samples']} samples over {al['span_s']:.1f} s")
    residual = (f"; residual {al['residual_m']:.3f} m RMS (max {al['max_residual_m']:.3f} m)"
                if al["residual_m"] is not None else "; residual unknown (no usable samples in the window)")
    run.notes.append(
        f"{GT_NOTE_PREFIX}world->map {how}: map frame at ({al['x']:.3f}, {al['y']:.3f}) m, "
        f"yaw {math.degrees(al['yaw']):.2f} deg in the Gazebo world{residual}. "
        "Assumes the node's pose was correct in that window.")
    if al["reason"]:
        run.notes.append(f"{GT_NOTE_PREFIX}warning: {al['reason']}.")
    first = ground_truth_stats(run).first_wrong
    if first is not None:
        t, err = first
        pos = next((s for s in run.path if s.t >= t), None)
        run.events.append(Event(
            t, GT_EVENT_KIND,
            f"pose_trusted is true but the position estimate is {err:.2f} m from the simulator ground truth "
            f"(first time above {GT_EVENT_M:g} m)", pos.x if pos else None, pos.y if pos else None))
        run.events.sort(key=lambda e: e.t)


# ---------------------------------------------------------------------------
# decimation
# ---------------------------------------------------------------------------

def decimate_minmax(points: list[tuple], max_points: int, value_index: int = 1) -> list[tuple]:
    """Min-max per time bucket; result has at most ``max_points`` points.

    First and last point are always kept, spikes inside a bucket survive.
    """
    n = len(points)
    if n <= max_points or max_points < 4:
        return list(points) if n <= max_points else stride_sample(points, max_points)
    t_a, t_b = points[0][0], points[-1][0]
    buckets = (max_points - 2) // 2
    span = t_b - t_a
    if span <= 0:
        return stride_sample(points, max_points)
    lo: dict[int, int] = {}
    hi: dict[int, int] = {}
    for i in range(1, n - 1):
        k = min(buckets - 1, int((points[i][0] - t_a) / span * buckets))
        v = points[i][value_index]
        if k not in lo or v < points[lo[k]][value_index]:
            lo[k] = i
        if k not in hi or v > points[hi[k]][value_index]:
            hi[k] = i
    keep = {0, n - 1}
    for k in lo:
        keep.add(lo[k])
        keep.add(hi[k])
    return [points[i] for i in sorted(keep)]


def stride_sample(points: list[tuple], max_points: int) -> list[tuple]:
    n = len(points)
    if max_points <= 1:
        return list(points[:1])
    idx = sorted({round(i * (n - 1) / (max_points - 1)) for i in range(max_points)})
    return [points[i] for i in idx]


# ---------------------------------------------------------------------------
# assembling a RunData from raw bag content
# ---------------------------------------------------------------------------

@dataclass
class RawRun:
    """Plain lists filled by extract.py (all times are bag seconds)."""

    bag_path: str = ""
    counts: dict[str, int] = field(default_factory=dict)
    t_first: float | None = None
    t_last: float | None = None
    tf_map_odom: list[tuple[float, float, float, float]] = field(default_factory=list)
    tf_map_odom_static: list[tuple[float, float, float, float]] = field(default_factory=list)
    tf_odom_base: list[tuple[float, float, float, float]] = field(default_factory=list)
    tf_map_base: list[tuple[float, float, float, float]] = field(default_factory=list)
    # (t, frame_id, x, y, yaw, speed, yaw_rate)
    odom_msgs: list[tuple[float, str, float, float, float, float, float]] = field(default_factory=list)
    cmd: dict[str, list[tuple[float, float, float]]] = field(default_factory=dict)
    goal_poses: list[tuple[float, float, float, float]] = field(default_factory=list)
    goal_plans: dict[int, list[tuple[float, float]]] = field(default_factory=dict)
    status_events: list[tuple[float, str, int]] = field(default_factory=list)
    # first /plan after each action goal was accepted: uuid -> [(x, y)]
    uuid_plans: dict[str, list[tuple[float, float]]] = field(default_factory=dict)
    # nav2 feedback: (t, goal uuid, distance_remaining, current x, current y)
    feedback: list[tuple[float, str, float, float, float]] = field(default_factory=list)
    states_topic: list[tuple[float, str, str]] = field(default_factory=list)
    trusted: list[tuple[float, bool]] = field(default_factory=list)
    initialposes: list[tuple[float, float, float]] = field(default_factory=list)
    logs: list[tuple[float, str]] = field(default_factory=list)  # already name-filtered
    # simulator truth in the Gazebo world frame (t, x, y, yaw) + provenance, see RunData
    ground_truth: list[tuple[float, float, float, float]] = field(default_factory=list)
    gt_info: dict[str, Any] = field(default_factory=dict)
    gt_window: float = 8.0
    gt_origin: tuple[float, float, float] | None = None
    # entity names unavailable: series of transform index k of every message, k < GT_MAX_CANDIDATES
    gt_candidates: dict[int, list[tuple[float, float, float, float]]] = field(default_factory=dict)


def merge_states(
    topic: list[StateChange], rosout: list[StateChange], tol: float = 1.5
) -> list[StateChange]:
    """Topic samples plus rosout transitions the topic did not show (same state within tol)."""
    merged = list(topic)
    for r in rosout:
        if not any(t.state == r.state and abs(t.t - r.t) <= tol for t in topic):
            merged.append(r)
    merged.sort(key=lambda s: s.t)
    out: list[StateChange] = []
    for s in merged:
        if out and out[-1].state == s.state:
            continue
        out.append(s)
    return out


def assemble_run(raw: RawRun, title: str = "Navigation run") -> RunData:
    notes: list[str] = []
    run = RunData(title=title, bag_path=raw.bag_path)
    run.sources = {t: int(raw.counts.get(t, 0)) for t in EXPECTED_SOURCES}
    run.t0 = raw.t_first if raw.t_first is not None else 0.0
    run.t1 = raw.t_last if raw.t_last is not None else run.t0

    # map->odom
    if raw.tf_map_odom:
        run.map_odom = list(raw.tf_map_odom)
        mo_for_path = run.map_odom
    elif raw.tf_map_odom_static:
        mo_for_path = [raw.tf_map_odom_static[-1]]
        notes.append("map->odom is static (/tf_static only): correction panels have no variation.")
    else:
        mo_for_path = []
        notes.append("map->odom not found in /tf or /tf_static: treated as identity.")

    # trajectory
    odom_base = list(raw.tf_odom_base)
    if odom_base:
        run.path = build_path(odom_base, mo_for_path)
    elif raw.tf_map_base:
        run.path = build_path(raw.tf_map_base, [])
        notes.append("odom->base_link not found: used the map->base_link transform directly.")
    elif raw.odom_msgs:
        rows_map = [(r[0], r[2], r[3], r[4]) for r in raw.odom_msgs if r[1] == "map"]
        rows_odom = [(r[0], r[2], r[3], r[4]) for r in raw.odom_msgs if r[1] != "map"]
        if rows_odom:
            run.path = build_path(rows_odom, mo_for_path)
        else:
            run.path = build_path(rows_map, [])
        notes.append("No odom->base_link TF: trajectory taken from /localization/odometry poses.")

    # speed
    if raw.odom_msgs:
        run.speed_actual = [(r[0], r[5]) for r in raw.odom_msgs]
        run.yaw_actual = [(r[0], r[6]) for r in raw.odom_msgs]
    else:
        run.speed_actual = finite_difference_speed(run.path)
        if run.speed_actual:
            notes.append("No /localization/odometry twist: actual speed is a finite difference of the pose.")
    run.path = attach_speed(run.path, run.speed_actual)

    # commanded velocity: first priority topic that has data
    for topic in CMD_TOPICS:
        rows = raw.cmd.get(topic) or []
        if rows:
            run.cmd_topic = topic
            run.speed_cmd = [(r[0], r[1]) for r in rows]
            run.yaw_cmd = [(r[0], r[2]) for r in rows]
            break

    # goals
    run.goals = build_goals(raw.goal_poses, raw.status_events, raw.goal_plans, raw.uuid_plans)
    run.goal_distance = goal_feedback_rows(run.goals, raw.feedback)
    planned = sum(1 for g in run.goals if g.pos_source == "plan")
    if planned:
        notes.append(
            f"{planned} goal position(s) are 'planned goals': the last pose of the first /plan after the "
            "action goal was accepted (no matching /goal_pose).")
    if any(g.x is None for g in run.goals):
        notes.append("Some goals have no known position (no /goal_pose and no /plan after acceptance).")

    # localization state / trust
    topic_states = [StateChange(t, s, r) for t, s, r in raw.states_topic]
    parsed = [(t, parse_log_line(text)) for t, text in raw.logs]
    rosout_states = [
        StateChange(t, p.state_to, p.reason) for t, p in parsed if p and p.kind == "state"
    ]
    run.states = merge_states(topic_states, rosout_states)
    run.trusted = list(raw.trusted)
    run.registrations = [
        RegSample(t, p.mean_error, p.accepted, p.reg_state)
        for t, p in parsed if p and p.kind == "reg"
    ]

    # events
    events: list[Event] = []
    for t, p in parsed:
        if not p:
            continue
        if p.kind == "state":
            events.append(Event(t, "state", f"{p.state_from} -> {p.state_to}: {p.reason}"))
        elif p.kind == "global_reloc":
            events.append(Event(t, "global_reloc", p.text, p.x, p.y))
        elif p.kind in ("lio_restart", "seed"):
            events.append(Event(t, p.kind, p.text))
    for s in topic_states:
        if s[1] and not any(e.kind == "state" and abs(e.t - s[0]) <= 1.5 and
                            e.text.split(" -> ")[-1].split(":")[0] == s[1] for e in events):
            prev = next((c for c in reversed(run.states) if c.t < s[0]), None)
            events.append(Event(s[0], "state", f"-> {s[1]}: {s[2]}" if prev is None else
                                f"{prev.state} -> {s[1]}: {s[2]}"))
    for g in run.goals:
        if g.x is not None and g.y is not None:
            tag = "planned goal" if g.pos_source == "plan" else "goal_pose"
            where = f"({g.x:.2f}, {g.y:.2f}) [{tag}]"
        else:
            where = "(position unknown)"
        events.append(Event(g.t, "goal", f"{g.label} sent to {where}", g.x, g.y))
        if g.result:
            events.append(Event(g.t_result if g.t_result is not None else g.t, "goal_result",
                                f"{g.label} {g.result}", g.x, g.y))
    for t, x, y in raw.initialposes:
        events.append(Event(t, "initialpose", f"initial pose set to ({x:.2f}, {y:.2f})", x, y))
    events.sort(key=lambda e: e.t)
    run.events = events
    run.notes = notes
    run.ground_truth = list(raw.ground_truth)
    run.gt_info = dict(raw.gt_info)
    if raw.gt_info.get("problem"):
        run.notes.append("Ground truth: " + str(raw.gt_info["problem"]))
    run = run.sanitized()
    if len(raw.gt_candidates) > 1:
        choose_ground_truth_candidate(run, raw.gt_candidates, raw.gt_window, raw.gt_origin)
    apply_ground_truth(run, raw.gt_window, raw.gt_origin)
    return run
