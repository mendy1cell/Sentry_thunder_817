"""Optional simulator ground truth: entity pick, world->map alignment, error metrics, panels, CLI.

Everything except the two bag tests is pure Python (synthetic RunData, no ROS).
"""

from __future__ import annotations

import json
import math
import subprocess
import sys
from pathlib import Path

import pytest

import nav_viz_support as support
from nav_viz import model as m
from nav_viz.render import render_html

SCRIPTS_DIR = Path(__file__).resolve().parents[1]
NAV_REPORT = SCRIPTS_DIR / "nav_report.py"
MAP_IN_WORLD = support.GT_MAP_IN_WORLD

needs_ros = pytest.mark.skipif(not support.ros_available(), reason="rosbag2_py/rclpy not importable (ROS 2 not sourced)")


def run_cli(*args: str) -> subprocess.CompletedProcess[str]:
    return subprocess.run([sys.executable, str(NAV_REPORT), *args], capture_output=True, text=True,
                          timeout=120, check=False)


def expected_wrong_percent(duration: float = 60.0, diverge_at: float = 20.0, trusted_from: float = 1.0,
                           wrong_m: float = 0.5, diverge_m: float = 6.0) -> float:
    """Hand computation: the error ramps 0 -> 6 m over 1 s from diverge_at, trusted from t = 1 s."""
    wrong_from = diverge_at + wrong_m / diverge_m
    return 100.0 * (duration - wrong_from) / (duration - trusted_from)


# ---------------------------------------------------------------------------
# which transform of a TFMessage is the robot
# ---------------------------------------------------------------------------

def test_pick_entity_among_several_names():
    names = ["other_box", "default/sentry_robot", "sentry_robot_clone", "sentry_robot/base_link", "my_sentry_robot"]
    assert m.pick_entity_transform(names, "sentry_robot") == (1, "name")
    assert m.pick_entity_transform(names, "other_box") == (0, "name")
    assert m.pick_entity_transform(names, "sentry_robot/base_link") == (3, "name")


def test_pick_entity_prefers_exact_then_shortest_and_normalises_separators():
    assert m.pick_entity_transform(["world/sentry_robot", "sentry_robot"], "sentry_robot") == (1, "name")
    assert m.pick_entity_transform(["a/b/sentry_robot", "b/sentry_robot"], "sentry_robot") == (1, "name")
    assert m.pick_entity_transform(["/sentry_robot"], "sentry_robot") == (0, "name")
    assert m.pick_entity_transform(["default::sentry_robot"], "sentry_robot") == (0, "name")


def test_pick_entity_no_match_and_unnamed_cases():
    assert m.pick_entity_transform(["a", "b"], "sentry_robot") is None
    assert m.pick_entity_transform([], "sentry_robot") is None
    # the Jazzy ros_gz_bridge leaves child_frame_id empty: the first transform stands in
    assert m.pick_entity_transform(["", "", ""], "sentry_robot") == (0, "first")
    assert m.pick_entity_transform(["  ", ""], "x") == (0, "first")
    # one named, others empty: names are present, so they decide
    assert m.pick_entity_transform(["", "sentry_robot"], "sentry_robot") == (1, "name")
    assert m.pick_entity_transform(["", "other"], "sentry_robot") is None


def test_candidate_choice_picks_the_transform_that_moves_like_the_robot():
    run = support.gt_run(diverge_m=0.0)
    robot = list(run.ground_truth)
    candidates = {
        0: [(t, 9.0, 9.0, 0.0) for t, *_ in robot],  # a static box listed first
        1: robot,
        2: [(t, x, y, yaw) for t, x, y, yaw in robot],  # a link of the model: same x, y
    }
    run.ground_truth = []
    run.gt_info = {"entity": "sentry_robot"}
    m.choose_ground_truth_candidate(run, candidates)
    m.apply_ground_truth(run)
    assert run.gt_info["picked_index"] == 1  # the tie with #2 goes to the lower index
    assert run.gt_alignment["status"] == "ok"
    assert any("transform #1" in n for n in run.notes)
    # nothing can be scored (no path): keep the first transform
    empty = m.RunData()
    m.choose_ground_truth_candidate(empty, candidates)
    assert empty.gt_info["picked_index"] == 0


# ---------------------------------------------------------------------------
# alignment
# ---------------------------------------------------------------------------

def test_alignment_recovers_known_rotation_and_translation_with_noise():
    run = support.gt_run(diverge_m=0.0, noise=0.02, seed=3)
    al = run.gt_alignment
    assert al["status"] == "ok" and al["method"] == "auto" and al["rotation_from"] == "positions"
    assert (al["x"], al["y"]) == pytest.approx(MAP_IN_WORLD[:2], abs=0.03)
    assert al["yaw"] == pytest.approx(MAP_IN_WORLD[2], abs=0.01)
    assert al["residual_m"] < 0.05 and al["samples"] >= 100 and al["span_s"] == pytest.approx(8.0, abs=0.1)
    # with the truth tracking the estimate there is (almost) no error anywhere
    errors = m.position_errors(run)
    assert max(e for _, e, _ in errors) < 0.1
    assert m.ground_truth_stats(run).trusted_wrong_percent == pytest.approx(0.0)
    assert not [e for e in run.events if e.kind == "trusted_wrong"]


def test_alignment_recovers_other_transforms():
    for pose in ((0.0, 0.0, 0.0), (-12.5, 7.0, -2.9), (1.0, 1.0, 3.1)):
        run = support.gt_run(diverge_m=0.0, noise=0.0, map_in_world=pose)
        al = run.gt_alignment
        assert al["status"] == "ok"
        assert (al["x"], al["y"]) == pytest.approx(pose[:2], abs=1e-6)
        assert m.wrap_angle(al["yaw"] - pose[2]) == pytest.approx(0.0, abs=1e-6)


def test_alignment_of_a_stationary_window_takes_the_rotation_from_yaw():
    run = m.RunData(t0=support.T0, t1=support.T0 + 12.0)
    for i in range(241):
        t = support.T0 + i * 0.05
        run.path.append(m.PathSample(t, 1.0, 2.0, 0.3, 1.0, 2.0, 0.0))
        wx, wy, wyaw = m.compose_se2(MAP_IN_WORLD, (1.0, 2.0, 0.3))
        run.ground_truth.append((t, wx, wy, wyaw))
    m.apply_ground_truth(run)
    al = run.gt_alignment
    assert al["status"] == "ok" and al["rotation_from"].startswith("yaw")
    assert al["yaw"] == pytest.approx(MAP_IN_WORLD[2], abs=1e-6)
    assert (al["x"], al["y"]) == pytest.approx(MAP_IN_WORLD[:2], abs=1e-6)


def test_alignment_skips_lost_and_suspect_samples():
    run = support.gt_run(diverge_m=0.0, noise=0.0)
    # truth is garbage while the node is LOST (first 4 s); those samples must not be used
    run.states = [m.StateChange(support.T0, "LOST", "x"), m.StateChange(support.T0 + 4.0, "NORMAL", "ok")]
    run.ground_truth = [(t, x + (50.0 * math.sin(t) if t - support.T0 < 4.0 else 0.0), y, yaw)
                        for t, x, y, yaw in run.ground_truth]
    m.apply_ground_truth(run)
    al = run.gt_alignment
    assert al["status"] == "ok" and al["residual_m"] < 0.01
    assert (al["x"], al["y"], al["yaw"]) == pytest.approx(MAP_IN_WORLD, abs=1e-6)
    # the window starts at the first usable sample (t = 4 s), not at the bag start
    assert al["samples"] == pytest.approx(8.0 * 20 + 1, abs=2)


def test_alignment_refuses_an_inconsistent_window_and_nothing_is_drawn():
    run = support.gt_run(diverge_at=2.0, diverge_m=6.0)  # the truth leaves the node inside the window
    al = run.gt_alignment
    assert al["status"] == "refused" and al["residual_m"] > m.GT_MAX_RESIDUAL_M
    assert "residual" in al["reason"] and "0.3" in al["reason"]
    assert m.position_errors(run) == [] and m.ground_truth_map_path(run) == []
    assert not [e for e in run.events if e.kind == "trusted_wrong"]
    summary = m.summarize(run)
    assert summary["max_position_error_m"] is None and summary["trusted_wrong_percent"] is None
    assert summary["gt_status"] == "refused" and summary["gt_alignment_residual_m"] == al["residual_m"]
    assert any(n.startswith(m.GT_NOTE_PREFIX) and "not drawn" in n for n in run.notes)
    out = render_html(run)
    assert 'class="gt-path"' not in out.split("</style>", 1)[1]  # CSS mentions the class, the page does not use it
    assert "ground truth (sim)" not in out
    assert "alignment refused" in out and "Truth alignment residual" in out
    assert 'id="panel-gterr"' in out and "No data." in out.split('id="panel-gterr"', 1)[1].split("</figure>", 1)[0]


def test_alignment_refuses_when_there_are_too_few_samples():
    run = support.gt_run(duration=0.9, hz=20.0)  # 19 samples, below the 20 needed
    al = run.gt_alignment
    assert al["status"] == "refused" and "too few samples" in al["reason"]
    assert al["residual_m"] is None
    assert m.ground_truth_summary(run)["gt_alignment_residual_m"] is None
    assert "—" in render_html(run)  # tiles show a dash instead of numbers


def test_explicit_origin_overrides_the_estimate_and_flags_a_disagreement():
    run = support.gt_run(diverge_m=0.0, noise=0.0)
    m.apply_ground_truth(run, origin=MAP_IN_WORLD)
    al = run.gt_alignment
    assert al["method"] == "manual" and al["status"] == "ok" and al["residual_m"] < 1e-6 and not al["reason"]
    assert (al["x"], al["y"], al["yaw"]) == MAP_IN_WORLD
    # a wrong origin is still used (the user insisted) but the disagreement is reported
    m.apply_ground_truth(run, origin=(0.0, 0.0, 0.0))
    assert run.gt_alignment["status"] == "ok" and run.gt_alignment["residual_m"] > 1.0
    assert run.gt_alignment["reason"] and any("warning" in n for n in run.notes)
    assert m.ground_truth_stats(run).max_error > 1.0
    # applying again is idempotent: one alignment note, one event at most
    m.apply_ground_truth(run, origin=(0.0, 0.0, 0.0))
    assert sum(n.startswith(m.GT_NOTE_PREFIX) for n in run.notes) == 2
    assert sum(e.kind == "trusted_wrong" for e in run.events) == 1


def test_alignment_window_option_changes_the_samples_used():
    run = support.gt_run(diverge_m=0.0)
    m.apply_ground_truth(run, window=3.0)
    assert run.gt_alignment["window_s"] == 3.0 and run.gt_alignment["samples"] == pytest.approx(61, abs=2)


# ---------------------------------------------------------------------------
# the "diverges by 6 m while pose_trusted stays true" run
# ---------------------------------------------------------------------------

@pytest.fixture(scope="module")
def diverging():
    return support.gt_run()


def test_summary_values_of_the_diverging_run(diverging):
    s = m.summarize(diverging)
    assert s["max_position_error_m"] == pytest.approx(6.0, abs=0.1)
    assert s["final_position_error_m"] == pytest.approx(6.0, abs=0.1)
    assert s["trusted_wrong_percent"] == pytest.approx(expected_wrong_percent(), abs=0.6)
    assert s["gt_alignment_residual_m"] == pytest.approx(0.0, abs=0.05) and s["gt_status"] == "ok"
    assert json.dumps(s, allow_nan=False)  # summary.json must stay strict JSON


def test_trusted_but_wrong_event(diverging):
    events = [e for e in diverging.events if e.kind == "trusted_wrong"]
    assert len(events) == 1
    ev = events[0]
    assert ev.t - support.T0 == pytest.approx(20.0 + 1.0 / 6.0, abs=0.12)  # first time above 1 m
    assert "pose_trusted is true" in ev.text and "ground truth" in ev.text
    pos = next(s for s in diverging.path if s.t >= ev.t)
    assert (ev.x, ev.y) == (pos.x, pos.y)


def test_not_trusted_time_is_not_counted_as_wrongly_trusted():
    run = support.gt_run()
    run.trusted = [(support.T0, False), (support.T0 + 1.0, True), (support.T0 + 30.0, False)]
    m.apply_ground_truth(run)
    pct = m.ground_truth_stats(run).trusted_wrong_percent
    assert pct == pytest.approx(100.0 * (30.0 - 20.0 - 0.5 / 6.0) / 29.0, abs=0.8)
    # untrusted the whole time -> the metric is undefined, and no event can fire
    run.trusted = [(support.T0, False)]
    m.apply_ground_truth(run)
    assert m.ground_truth_stats(run).trusted_wrong_percent is None
    assert not [e for e in run.events if e.kind == "trusted_wrong"]
    # no pose_trusted data at all
    run.trusted = []
    m.apply_ground_truth(run)
    assert m.ground_truth_summary(run)["trusted_wrong_percent"] is None
    html_text = render_html(run)
    assert "needs /localization/pose_trusted" in html_text and "No /localization/pose_trusted" in html_text


def test_report_shows_the_error_panels_tiles_event_and_truth_path(diverging):
    out = render_html(diverging)
    page = out.split("</style>", 1)[1]
    # (c) tiles
    assert "Max position error" in page and "Final position error" in page
    assert "% of trusted time with error &gt; 0.5 m" in page or "% of trusted time with error > 0.5 m" in page
    assert "TRUSTED BUT WRONG" in page
    assert "Truth alignment residual" in page
    assert "67.7" in page  # 67.65 % printed with one decimal
    # (a) trajectory: dashed truth layer, legend entry, end marker
    assert 'class="gt-path"' in page and "ground truth (sim)" in page and 'class="mk-gt-end"' in page
    assert "truth end" in page and 'id="tdot2"' in page
    # (b) error panels
    for text in ('id="panel-gterr"', "Position error vs ground truth", 'id="panel-gtyaw"', "Yaw error vs ground truth",
                 'class="wrong-bg"', 'class="ref"', "0.3 / 0.5 m"):
        assert text in page, text
    err_panel = page.split('id="panel-gterr"', 1)[1].split("</figure>", 1)[0]
    assert "TRUSTED BUT WRONG" in err_panel  # the shaded span carries icon + words
    assert "NOT TRUSTED" in err_panel  # strip legend carries icon + words, never colour alone
    # (d) the event row with icon + label
    events_table = page.split('id="events-table"', 1)[1]
    assert "TRUSTED BUT WRONG" in events_table and "pose_trusted is true" in events_table
    # (e) a table view per chart and the linked crosshair spec
    assert 'data-chart="gterr"' in page and 'data-chart="gtyaw"' in page
    assert "Ground truth path (sim, map frame)" in page
    spec = json.loads(page.split('<script id="viz-data" type="application/json">', 1)[1].split("</script>", 1)[0]
                      .replace("\\u003c", "<").replace("\\u003e", ">").replace("\\u0026", "&"))
    ids = [p["id"] for p in spec["tl"]["panels"]]
    assert "gterr" in ids and "gtyaw" in ids
    gterr = next(p for p in spec["tl"]["panels"] if p["id"] == "gterr")
    assert gterr["kind"] == "line" and gterr["series"][0]["name"] == "position error"
    assert gterr["bands"][0]["label"] == "pose_trusted"
    assert spec["traj"]["gt"] and len(spec["traj"]["samples"][0]) == 8  # + error vs truth at each hover sample
    # no network, and the footer documents the source and the alignment
    assert "http://" not in page and "https://" not in page
    assert "Simulator ground truth" in page and "residual" in page


def test_error_panel_is_a_single_axis_chart(diverging):
    page = render_html(diverging).split("</style>", 1)[1]
    panel = page.split('id="panel-gterr"', 1)[1].split("</figure>", 1)[0]
    # the chart draws exactly one data line (class "ln s2"), the reference lines are dashed rules
    assert panel.count('class="ln s2"') >= 2  # the data path and its legend key, no second series
    assert 'class="ln s1"' not in panel and 'class="ln s3"' not in panel


def test_no_truth_means_nothing_changes():
    run = support.synthetic_run()
    summary = m.summarize(run)
    assert summary["max_position_error_m"] is None and summary["final_position_error_m"] is None
    assert summary["trusted_wrong_percent"] is None and summary["gt_alignment_residual_m"] is None
    assert summary["gt_status"] == "none"
    page = render_html(run).split("</style>", 1)[1]
    body = page.split("<script", 1)[0]  # the page script knows about the truth dot, the markup must not
    for text in ("gterr", "gtyaw", "Position error", "ground truth", "Ground truth", "gt-path", "tdot2",
                 "TRUSTED BUT WRONG", "Simulator ground truth", "Truth alignment"):
        assert text not in body, text
    spec = json.loads(page.split('<script id="viz-data" type="application/json">', 1)[1].split("</script>", 1)[0])
    assert "gt" not in spec["traj"] and all(len(s) == 7 for s in spec["traj"]["samples"])


# ---------------------------------------------------------------------------
# JSON round trip and CLI
# ---------------------------------------------------------------------------

def test_json_round_trip_carries_truth_and_alignment(diverging):
    data = json.loads(json.dumps(diverging.to_dict(), allow_nan=True))
    again = m.RunData.from_dict(data)
    assert len(again.ground_truth) == len(diverging.ground_truth) and again.ground_truth[5] == diverging.ground_truth[5]
    assert again.gt_alignment == diverging.gt_alignment and again.gt_info == diverging.gt_info
    assert m.summarize(again.sanitized()) == m.summarize(diverging.sanitized())
    assert [e.kind for e in again.events if e.kind == "trusted_wrong"] == ["trusted_wrong"]
    # an old json without any ground-truth keys still loads
    old = {k: v for k, v in data.items() if not k.startswith("gt_") and k != "ground_truth"}
    plain = m.RunData.from_dict(old)
    assert plain.ground_truth == [] and plain.gt_alignment is None


def test_cli_from_json_round_trip_and_flags(tmp_path, diverging):
    run_json = tmp_path / "gt.json"
    run_json.write_text(json.dumps(diverging.to_dict()))

    def go(*extra: str) -> tuple[dict, str]:
        out = tmp_path / "r.html"
        result = run_cli("--from-json", str(run_json), "-o", str(out), "--json-out", str(tmp_path / "again.json"), *extra)
        assert result.returncode == 0, result.stderr
        return json.loads(out.with_suffix(".summary.json").read_text()), out.read_text(encoding="utf-8")

    summary, page = go()
    assert summary["max_position_error_m"] == pytest.approx(6.0, abs=0.1) and summary["gt_status"] == "ok"
    assert "ground truth (sim)" in page
    again = json.loads((tmp_path / "again.json").read_text())
    assert again["gt_alignment"]["status"] == "ok" and len(again["ground_truth"]) == len(diverging.ground_truth)

    summary, page = go("--no-gt")
    assert summary["gt_status"] == "none" and summary["max_position_error_m"] is None
    assert "ground truth (sim)" not in page and "TRUSTED BUT WRONG" not in page
    assert json.loads((tmp_path / "again.json").read_text())["ground_truth"] == []

    summary, _ = go("--gt-origin", *(str(v) for v in MAP_IN_WORLD))
    assert summary["max_position_error_m"] == pytest.approx(6.0, abs=0.1)
    assert json.loads((tmp_path / "again.json").read_text())["gt_alignment"]["method"] == "manual"
    summary, _ = go("--gt-origin", "0", "0", "0")  # wrong origin: errors are huge from the very start
    assert summary["trusted_wrong_percent"] > 95.0

    go("--gt-align-window", "4")
    assert json.loads((tmp_path / "again.json").read_text())["gt_alignment"]["window_s"] == 4.0


def test_cli_rejects_bad_gt_arguments(tmp_path):
    for args in (("--gt-align-window", "0"), ("--gt-align-window", "-3"), ("--gt-align-window", "nan"),
                 ("--gt-origin", "1", "2", "inf")):
        result = run_cli("--from-json", str(tmp_path / "x.json"), *args)
        assert result.returncode == 2 and "nav report: FAIL" in result.stderr and "Traceback" not in result.stderr
    result = run_cli("--help")
    for option in ("--gt-align-window", "--gt-origin", "--gt-entity", "--no-gt"):
        assert option in result.stdout


def test_cli_no_gt_on_a_run_without_truth_is_harmless(tmp_path):
    run_json = tmp_path / "plain.json"
    run_json.write_text(json.dumps(support.synthetic_run(duration=10.0).to_dict()))
    result = run_cli("--from-json", str(run_json), "-o", str(tmp_path / "p.html"), "--no-gt", "--gt-origin", "1", "2", "3")
    assert result.returncode == 0, result.stderr
    assert json.loads((tmp_path / "p.summary.json").read_text())["gt_status"] == "none"


# ---------------------------------------------------------------------------
# synthetic rosbag2 with a bridged TFMessage
# ---------------------------------------------------------------------------

@needs_ros
@pytest.mark.parametrize("mode", ["named", "unnamed"])
def test_extract_picks_the_robot_from_a_multi_entity_tfmessage(tmp_path, mode):
    from nav_viz.extract import extract_run

    path = tmp_path / "bag"
    support.write_synthetic_bag(path, ground_truth=mode)
    run = extract_run(str(path))
    assert run.gt_info["topic"] == "/sim/ground_truth" and run.gt_info["messages"] == 201
    assert run.gt_info["match"] == ("name" if mode == "named" else "first")
    assert len(run.ground_truth) > 190
    # the robot moves 0.5 m/s along the world direction GT_MAP_IN_WORLD[2]: not the static box,
    # not the clone that drifts the other way
    (t0, x0, y0, _), (t1, x1, y1, _) = run.ground_truth[0], run.ground_truth[-1]
    assert math.hypot(x1 - x0, y1 - y0) / (t1 - t0) == pytest.approx(0.5, abs=0.02)
    assert (x0, y0) == pytest.approx(MAP_IN_WORLD[:2], abs=1e-6)
    al = run.gt_alignment
    assert al["status"] == "ok" and al["residual_m"] < 0.05
    assert (al["x"], al["y"], al["yaw"]) == pytest.approx(MAP_IN_WORLD, abs=0.05)
    if mode == "unnamed":
        assert run.gt_info["picked_index"] == 1 and any("transform #1" in n for n in run.notes)
    # after the 0.5 m map->odom jump at t = 10 s the truth keeps going: the estimate is 0.5 m off
    s = m.summarize(run)
    assert s["max_position_error_m"] == pytest.approx(0.5, abs=0.05)
    assert s["final_position_error_m"] == pytest.approx(0.5, abs=0.05)
    out = render_html(run)
    assert "ground truth (sim)" in out and "Position error vs ground truth" in out


@needs_ros
def test_extract_reports_unknown_entity_and_ignores_truth_with_use_gt_false(tmp_path):
    from nav_viz.extract import extract_run

    path = tmp_path / "bag"
    support.write_synthetic_bag(path, ground_truth="named")
    run = extract_run(str(path), gt_entity="no_such_robot")
    assert run.ground_truth == [] and run.gt_alignment is None
    assert any("no_such_robot" in n and "names seen" in n for n in run.notes)
    assert "ground truth (sim)" not in render_html(run)
    plain = extract_run(str(path), use_gt=False)
    assert plain.ground_truth == [] and plain.gt_info == {} and plain.gt_alignment is None
    assert not any("Ground truth" in n for n in plain.notes)
    bridged = extract_run(str(path), gt_entity="sentry_robot")  # the default
    assert bridged.gt_alignment["status"] == "ok"


@needs_ros
def test_extract_without_truth_topic_is_unchanged(tmp_path):
    from nav_viz.extract import extract_run

    path = tmp_path / "bag"
    support.write_synthetic_bag(path)
    run = extract_run(str(path))
    assert run.ground_truth == [] and run.gt_info == {} and run.gt_alignment is None
    assert m.summarize(run)["gt_status"] == "none"
