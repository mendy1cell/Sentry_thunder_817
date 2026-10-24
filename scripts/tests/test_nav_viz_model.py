"""Pure tests for nav_viz.model: metrics on hand-computed examples, parsing,
sanitising and decimation. No ROS needed."""

from __future__ import annotations

import json
import math

import pytest

import nav_viz_support as support  # noqa: F401 (puts scripts/ on sys.path)
from nav_viz import model as m


def sample(t, x, y, ox=None, oy=None, speed=0.0):
    return m.PathSample(t, x, y, 0.0, x if ox is None else ox, y if oy is None else oy, speed)


def test_distance_travelled_hand_example():
    path = [sample(0, 0, 0), sample(1, 3, 4), sample(2, 3, 10)]
    assert m.distance_travelled(path) == pytest.approx(5.0 + 6.0)
    assert m.distance_travelled([]) == 0.0
    assert m.distance_travelled(path[:1]) == 0.0


def test_distance_uses_odom_frame_not_map_jumps():
    # map pose jumps 10 m at t=1 (relocalization); the robot moved 1 m in odom.
    path = [sample(0, 0, 0, 0, 0), sample(1, 10, 0, 1, 0)]
    assert m.distance_travelled(path) == pytest.approx(1.0)


def test_largest_map_odom_jump_hand_example():
    rows = [(0, 0.0, 0.0, 0.0), (1, 0.3, 0.4, 0.0), (2, 0.3, 0.4, 0.0), (3, 1.3, 0.4, 0.0)]
    assert [round(v, 6) for _, v in m.map_odom_steps(rows)] == [0.5, 0.0, 1.0]
    assert m.largest_map_odom_jump(rows) == pytest.approx(1.0)
    assert [round(v, 6) for _, v in m.map_odom_offsets(rows)] == [0.0, 0.5, 0.5, 1.360147]  # sqrt(1.3^2 + 0.4^2)
    assert m.largest_map_odom_jump(rows[:1]) is None


def test_trusted_percent_time_weighted():
    # True 0-10, False 10-15, True 15-20 -> 15/20
    assert m.trusted_percent([(0, True), (10, False), (15, True)], 20) == pytest.approx(75.0)
    assert m.trusted_percent([], 20) is None
    assert m.trusted_percent([(5, True)], 5) == 100.0


def test_state_transitions_counts_changes_only():
    states = [m.StateChange(0, "INITIALIZING", ""), m.StateChange(1, "NORMAL", ""),
              m.StateChange(2, "NORMAL", "again"), m.StateChange(3, "LOST", "")]
    assert m.state_transitions(states) == 2


def test_build_goals_pairs_results_and_keeps_action_only_goals():
    poses = [(1.0, 1, 1, 0), (5.0, 2, 2, 0), (9.0, 3, 3, 0)]
    status = [(1.1, "a", 2), (3.0, "a", 4), (5.1, "b", 2), (7.0, "b", 6),
              (9.1, "c", 2), (9.5, "c", 5), (20.0, "d", 2)]
    goals = m.build_goals(poses, status, {1: [(0, 0), (2, 2)]})
    assert [g.index for g in goals] == [1, 2, 3, 4]
    assert [g.result for g in goals] == ["SUCCEEDED", "ABORTED", "CANCELED", None]
    assert goals[3].x is None and goals[3].t == 20.0  # action goal without /goal_pose
    assert goals[1].plan == [(0, 0), (2, 2)]
    counts = m.goal_counts(goals)
    assert counts == {"total": 4, "succeeded": 1, "aborted": 1, "canceled": 1, "unfinished": 1}


def test_goal_without_action_status_is_unfinished():
    goals = m.build_goals([(1.0, 0, 0, 0)], [])
    assert goals[0].result is None
    assert m.goal_counts(goals)["unfinished"] == 1


def test_goal_distance_segments_follow_active_goal():
    run = m.RunData(t0=0, t1=10)
    run.path = [sample(t, float(t), 0.0) for t in range(0, 11)]
    run.goals = [m.Goal(1, 2.0, 5.0, 0.0, result="SUCCEEDED", t_result=6.0),
                 m.Goal(2, 8.0, 10.0, 0.0)]
    segs = m.goal_distance_segments(run)
    assert len(segs) == 2
    assert segs[0][0] == (2, 3.0) and segs[0][-1] == (6, 1.0)  # stops at the result
    assert segs[1][0] == (8, 2.0) and segs[1][-1] == (10, 0.0)


def test_compose_se2_and_build_path_nearest_time():
    x, y, yaw = m.compose_se2((1.0, 2.0, math.pi / 2), (1.0, 0.0, 0.0))
    assert (round(x, 6), round(y, 6), round(yaw, 6)) == (1.0, 3.0, round(math.pi / 2, 6))
    base = [(0.0, 1.0, 0.0, 0.0), (1.0, 2.0, 0.0, 0.0)]
    map_odom = [(0.0, 0.0, 0.0, 0.0), (0.9, 10.0, 0.0, 0.0)]
    path = m.build_path(base, map_odom, min_dt=0.0)
    assert [p.x for p in path] == [1.0, 12.0]  # t=1.0 is nearest to the 0.9 sample
    assert [p.ox for p in path] == [1.0, 2.0]
    assert m.build_path(base, [], min_dt=0.0)[1].x == 2.0  # identity when missing


def test_build_path_thins_to_min_dt():
    base = [(i * 0.001, float(i), 0.0, 0.0) for i in range(1000)]
    assert len(m.build_path(base, [], min_dt=0.02)) <= 51


def test_quat_yaw():
    assert m.quat_yaw(0, 0, math.sin(math.pi / 4), math.cos(math.pi / 4)) == pytest.approx(math.pi / 2)


def test_finite_difference_speed_constant_velocity():
    samples = [sample(i * 0.05, i * 0.05 * 2.0, 0.0) for i in range(41)]
    series = m.finite_difference_speed(samples)
    assert series and all(v == pytest.approx(2.0) for _, v in series)


def test_parse_log_line_kinds():
    st = m.parse_log_line("Localization state NORMAL -> SUSPECT: velocity anomaly")
    assert (st.kind, st.state_from, st.state_to, st.reason) == ("state", "NORMAL", "SUSPECT", "velocity anomaly")
    ok = m.parse_log_line("GICP accepted (NORMAL): converged=1 inliers=900 mean_error=0.012300 rank=3")
    assert ok.kind == "reg" and ok.accepted and ok.reg_state == "NORMAL" and ok.mean_error == pytest.approx(0.0123)
    bad = m.parse_log_line("GICP rejected (LOST): converged=0 inliers=5 mean_error=1.400000 finite=1")
    assert bad.kind == "reg" and not bad.accepted and bad.mean_error == pytest.approx(1.4)
    g = m.parse_log_line("global relocalization accepted: candidate kf=7 dist=1.0 yaw=2.0deg "
                         "mean_error=0.0123 hypotheses=2 time=0.4s pose=(-1.50, 2.25) candidates=3")
    assert g.kind == "global_reloc" and (g.x, g.y) == (-1.5, 2.25) and g.mean_error == pytest.approx(0.0123)
    assert m.parse_log_line("Queued LIO restart recovery seed (last trusted map->base)").kind == "lio_restart"
    assert m.parse_log_line("Queued spawn prior as the initial map->odom seed").kind == "seed"
    assert m.parse_log_line("something unrelated") is None
    assert m.parse_state_text("NORMAL: self map mode [kf=3]") == ("NORMAL", "self map mode [kf=3]")


def test_decimate_minmax_bound_and_spikes():
    pts = [(float(i), 0.0) for i in range(100_000)]
    pts[50_001] = (50_001.0, 9.0)
    pts[70_003] = (70_003.0, -9.0)
    out = m.decimate_minmax(pts, 4000)
    assert len(out) <= 4000
    assert out[0] == pts[0] and out[-1] == pts[-1]
    assert (50_001.0, 9.0) in out and (70_003.0, -9.0) in out
    assert [p[0] for p in out] == sorted(p[0] for p in out)
    assert m.decimate_minmax(pts[:10], 4000) == pts[:10]
    assert len(m.decimate_minmax([(1.0, 1.0)] * 50, 3)) <= 3


def test_sanitized_drops_nonfinite_and_backwards_and_counts():
    run = m.RunData(t0=0.0, t1=10.0)
    run.speed_actual = [(0.0, 1.0), (1.0, math.nan), (2.0, 2.0), (1.5, 3.0), (3.0, math.inf), (4.0, 4.0)]
    run.path = [sample(0, 0, 0), sample(1, math.nan, 0), sample(2, 1, 1)]
    run.goals = [m.Goal(1, math.nan, 1, 1), m.Goal(2, 3.0, math.nan, 1)]
    run.events = [m.Event(math.inf, "x", "t"), m.Event(5.0, "x", "ok", math.nan, 1.0)]
    clean = run.sanitized()
    assert clean.speed_actual == [(0.0, 1.0), (2.0, 2.0), (4.0, 4.0)]
    assert len(clean.path) == 2
    assert clean.dropped["speed_actual_nonfinite"] == 2
    assert clean.dropped["speed_actual_nonmonotonic"] == 1
    assert clean.dropped["path_nonfinite"] == 1
    assert clean.dropped["goals_nonfinite"] == 1 and clean.dropped["events_nonfinite"] == 1
    assert len(clean.goals) == 1 and clean.goals[0].x is None  # NaN y -> position unknown
    assert clean.events[0].x is None
    assert run.speed_actual[1][1] != run.speed_actual[1][1]  # original untouched


def test_runs_json_round_trip():
    run = support.synthetic_run(duration=10.0)
    text = json.dumps(run.to_dict())
    back = m.RunData.from_dict(json.loads(text))
    assert back.path == run.path
    assert back.goals[1].result == "ABORTED" and back.goals[0].plan == run.goals[0].plan
    assert back.states == run.states and back.registrations == run.registrations
    assert back.events[0].text == run.events[0].text
    assert m.summarize(back) == m.summarize(run)
    with pytest.raises(ValueError):
        m.RunData.from_dict({"schema": 99})


def test_summarize_keys_and_values():
    run = support.synthetic_run(duration=20.0)
    s = m.summarize(run)
    assert s["goals_total"] == 3 and s["goals_succeeded"] == 1
    assert s["goals_aborted"] == 1 and s["goals_canceled"] == 1
    assert s["max_map_odom_jump_m"] == pytest.approx(math.hypot(0.6, 0.4))
    assert s["gicp_accepted"] + s["gicp_rejected"] == len(run.registrations)
    assert "/tf" in s["sources_present"] and "/local_plan" in s["sources_missing"]
    json.dumps(s, allow_nan=False)
    empty = m.summarize(m.RunData())
    assert empty["distance_m"] is None and empty["pose_trusted_percent"] is None
    json.dumps(empty, allow_nan=False)


def test_assemble_run_handles_only_tf():
    raw = m.RawRun(bag_path="x", t_first=0.0, t_last=2.0, counts={"/tf": 3})
    raw.tf_odom_base = [(0.0, 0.0, 0.0, 0.0), (1.0, 1.0, 0.0, 0.0), (2.0, 2.0, 0.0, 0.0)]
    run = m.assemble_run(raw, "t")
    assert len(run.path) == 3 and run.speed_actual  # finite difference fallback
    assert any("identity" in n for n in run.notes)
    assert run.speed_cmd == [] and run.goals == [] and run.events == []


def test_assemble_run_prefers_first_command_topic_with_data():
    raw = m.RawRun(t_first=0.0, t_last=1.0)
    raw.cmd = {"/cmd_vel_chassis": [], "/control/nav_cmd_vel": [(0.0, 0.5, 0.1)],
               "/cmd_vel_controller": [(0.0, 0.9, 0.9)]}
    run = m.assemble_run(raw)
    assert run.cmd_topic == "/control/nav_cmd_vel" and run.speed_cmd == [(0.0, 0.5)]


def test_action_only_goal_gets_planned_position_and_goal_pose_stays_preferred():
    status = [(8.5, "aa", 2), (23.0, "aa", 4), (30.0, "bb", 2), (40.0, "bb", 6)]
    plans = {"aa": [(0.0, 0.0), (1.0, 0.5), (2.5, 1.0)], "bb": [(2.0, 2.0), (-2.0, 1.125)]}
    goals = m.build_goals([], status, None, plans)
    assert [(g.x, g.y, g.pos_source, g.uuid) for g in goals] == [
        (2.5, 1.0, "plan", "aa"), (-2.0, 1.125, "plan", "bb")]
    assert goals[0].plan == plans["aa"] and goals[1].result == "ABORTED"
    # a matching /goal_pose wins over the planned goal, but a missing plan is filled from the uuid plan
    both = m.build_goals([(8.4, 9.0, 9.0, 0.0)], status[:2], None, plans)
    assert (both[0].x, both[0].y, both[0].pos_source, both[0].plan) == (9.0, 9.0, "goal_pose", plans["aa"])
    # no plan after acceptance -> position stays unknown
    unknown = m.build_goals([], [(1.0, "zz", 2)], None, {})
    assert unknown[0].x is None and unknown[0].pos_source == ""


def test_goal_feedback_rows_thinning_leading_zero_and_unknown_uuid():
    goals = [m.Goal(index=1, t=0.0, uuid="aa"), m.Goal(index=2, t=50.0, uuid="bb")]
    fb = [(0.00, "aa", 0.0, 0, 0), (0.05, "aa", 0.0, 0, 0),      # nav2 publishes 0.0 before the plan exists
          (0.60, "aa", 5.0, 0, 0), (0.62, "aa", 4.9, 0, 0),      # second one closer than 0.1 s: thinned
          (0.80, "aa", 4.8, 0, 0), (5.00, "aa", 0.0, 0, 0),      # a late 0.0 is a real arrival: kept
          (50.0, "bb", 3.0, 0, 0), (50.0, "other", 1.0, 0, 0)]  # unknown uuid ignored
    rows = m.goal_feedback_rows(goals, fb)
    assert rows == [(0.60, 5.0, 1), (0.80, 4.8, 1), (5.0, 0.0, 1), (50.0, 3.0, 2)]


def test_goal_distance_series_prefers_feedback_and_falls_back_to_straight_line():
    run = m.RunData(t0=0, t1=20)
    run.path = [sample(float(t), float(t), 0.0) for t in range(0, 21)]
    run.goals = [m.Goal(1, 0.0, 10.0, 0.0, t_result=8.0, result="SUCCEEDED"),
                 m.Goal(2, 10.0, 20.0, 0.0)]
    run.goal_distance = [(11.0, 7.5, 2), (12.0, 7.0, 2)]
    series = m.goal_distance_series(run)
    assert series["feedback"] == [[(11.0, 7.5), (12.0, 7.0)]]
    assert len(series["straight"]) == 1  # goal 1 only; goal 2 has feedback
    assert series["straight"][0][0] == (0, 10.0) and series["straight"][0][-1] == (8, 2.0)
    assert m.goal_distance_segments(run, frozenset({1, 2})) == []


def test_largest_jump_time_is_reported():
    rows = [(10.0, 0.0, 0.0, 0.0), (11.0, 0.3, 0.4, 0.0), (12.0, 0.3, 0.4, 0.0), (13.0, 8.3, 0.4, 0.0)]
    assert m.largest_map_odom_jump_at(rows) == (pytest.approx(8.0), 13.0)
    assert m.largest_map_odom_jump_at(rows[:1]) is None
    run = m.RunData(t0=10.0, t1=13.0, map_odom=rows)
    s = m.summarize(run)
    assert s["max_map_odom_jump_m"] == pytest.approx(8.0) and s["max_map_odom_jump_at_s"] == pytest.approx(3.0)
    assert m.summarize(m.RunData())["max_map_odom_jump_at_s"] is None


def test_assemble_run_real_run_shape_action_only_with_feedback():
    raw = m.RawRun(t_first=0.0, t_last=30.0, counts={"/tf": 5})
    raw.tf_odom_base = [(float(i), 0.1 * i, 0.0, 0.0) for i in range(31)]
    raw.status_events = [(5.0, "aa", 2), (20.0, "aa", 4)]
    raw.uuid_plans = {"aa": [(0.0, 0.0), (3.0, 1.0)]}
    raw.feedback = [(5.0, "aa", 0.0, 0, 0), (6.0, "aa", 3.0, 0, 0), (7.0, "aa", 2.5, 0, 0)]
    run = m.assemble_run(raw)
    g = run.goals[0]
    assert (g.x, g.y, g.pos_source, g.result) == (3.0, 1.0, "plan", "SUCCEEDED")
    assert run.goal_distance == [(6.0, 3.0, 1), (7.0, 2.5, 1)]
    assert any("planned goal" in n for n in run.notes)
    sent = next(e for e in run.events if e.kind == "goal")
    assert "[planned goal]" in sent.text and (sent.x, sent.y) == (3.0, 1.0)
    # json round trip keeps the new fields
    back = m.RunData.from_dict(json.loads(json.dumps(run.to_dict())))
    assert back.goal_distance == run.goal_distance
    assert (back.goals[0].uuid, back.goals[0].pos_source) == ("aa", "plan")
