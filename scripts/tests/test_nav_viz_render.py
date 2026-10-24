"""render_html on synthetic RunData: sections, self-containment, escaping of
untrusted text, degenerate inputs, size/decimation bounds, themes, table views."""

from __future__ import annotations

import json
import math
import re
from html.parser import HTMLParser

import pytest

import nav_viz_support as support
from nav_viz import model as m
from nav_viz.map_layers import MapLayer
from nav_viz.render import SECTION_IDS, render_html

VOID = {"meta", "br", "hr", "img", "input", "link", "area", "base", "col", "source", "wbr"}
CHART_IDS = {"trajectory", "speed", "yaw", "state", "mapodom", "registration", "goals", "goaldist"}


class Balanced(HTMLParser):
    """Fails on mismatched/unclosed tags (void elements and self-closing svg excluded)."""

    def __init__(self):
        super().__init__(convert_charrefs=True)
        self.stack: list[str] = []
        self.ids: list[str] = []
        self.errors: list[str] = []

    def handle_starttag(self, tag, attrs):
        self.ids.extend(v for k, v in attrs if k == "id" and v)
        if tag not in VOID:
            self.stack.append(tag)

    def handle_startendtag(self, tag, attrs):
        self.ids.extend(v for k, v in attrs if k == "id" and v)

    def handle_endtag(self, tag):
        if tag in VOID:
            return
        if not self.stack or self.stack[-1] != tag:
            self.errors.append(f"unexpected </{tag}> (open: {self.stack[-3:]})")
            if tag in self.stack:
                while self.stack and self.stack.pop() != tag:
                    pass
            return
        self.stack.pop()


def check_balanced(html_text: str) -> Balanced:
    parser = Balanced()
    parser.feed(html_text)
    parser.close()
    assert not parser.errors, parser.errors[:5]
    assert not parser.stack, f"unclosed: {parser.stack}"
    return parser


def viz_data(html_text: str) -> dict:
    match = re.search(r'<script id="viz-data" type="application/json">(.*?)</script>', html_text, re.S)
    assert match
    return json.loads(match.group(1))


@pytest.fixture(scope="module")
def full_html() -> str:
    return render_html(support.synthetic_run())


def test_every_section_id_present_in_order(full_html):
    parser = check_balanced(full_html)
    positions = [full_html.index(f'id="{sid}"') for sid in SECTION_IDS]
    assert positions == sorted(positions)
    assert set(SECTION_IDS) <= set(parser.ids)
    assert len(parser.ids) == len(set(parser.ids)), "duplicate ids"


def test_self_contained_no_external_urls(full_html):
    assert "http://" not in full_html and "https://" not in full_html
    assert "//cdn" not in full_html and "@import" not in full_html
    assert not re.search(r'(src|href)="(?!data:|#)', full_html)
    assert "@font-face" not in full_html
    assert full_html.lower().count("<script") == 2  # data + code, nothing else


def test_with_map_layer_still_self_contained():
    layer = MapLayer("occupancy", "map <b>x</b>", b"\x89PNG-not-really", -1, -1, 5, 5, 4, 4)
    out = render_html(support.synthetic_run(duration=5.0), [layer])
    check_balanced(out)
    assert 'href="data:image/png;base64,' in out
    assert "http://" not in out and "https://" not in out
    assert "<b>x</b>" not in out and "&lt;b&gt;x&lt;/b&gt;" in out


def test_untrusted_text_is_escaped_everywhere():
    run = support.synthetic_run(duration=20.0)
    evil = "<script>alert(1)</script>"
    run.title = f"T {evil}"
    run.bag_path = f"/bags/{evil}"
    run.goals[0].name = f"goal {evil}"
    run.goals[1].name = '"><img src=x onerror=alert(2)>'
    run.events.append(m.Event(run.t0 + 3, "state", f"x -> LOST: {evil}"))
    run.events.append(m.Event(run.t0 + 4, "other", evil))
    run.states.append(m.StateChange(run.t0 + 50, "NORMAL", evil))
    run.notes.append(evil)
    run.sources[evil] = 3
    run.registrations.append(m.RegSample(run.t0 + 7, 0.5, False, evil))
    out = render_html(run)
    check_balanced(out)
    assert "<script>alert" not in out and "alert(1)</script>" not in out
    assert "<img src=x" not in out
    assert "&lt;script&gt;alert(1)&lt;/script&gt;" in out
    assert out.lower().count("<script") == 2
    data = viz_data(out)  # json inside the script block must not hold a raw '<'
    block = re.search(r'<script id="viz-data" type="application/json">(.*?)</script>', out, re.S).group(1)
    assert "<" not in block and ">" not in block
    assert evil in json.dumps(data)  # but the data itself round-trips


def test_renders_with_all_optional_data_missing():
    out = render_html(m.RunData())
    check_balanced(out)
    for sid in SECTION_IDS:
        assert f'id="{sid}"' in out
    assert out.count("No data.") >= 6  # each empty panel says why
    assert "Needs" in out and "—" in out
    assert viz_data(out)["traj"] is None
    assert out.count('class="table-view"') == out.count("<figure")


def test_renders_with_only_tf():
    raw = m.RawRun(t_first=0.0, t_last=4.0, counts={"/tf": 5})
    raw.tf_odom_base = [(float(i), float(i), 0.0, 0.0) for i in range(5)]
    out = render_html(m.assemble_run(raw))
    check_balanced(out)
    data = viz_data(out)
    assert data["traj"] and data["traj"]["samples"]
    assert "No data. Needs one of /cmd_vel_chassis" in out  # yaw panel explains
    assert 'id="panel-speed"' in out and "legend" not in out.split('id="panel-speed"')[1].split("</figure>")[0]


def test_single_sample():
    run = m.RunData(t0=100.0, t1=100.0)
    run.path = [m.PathSample(100.0, 1.0, 2.0, 0.0, 1.0, 2.0, 0.3)]
    run.speed_actual = [(100.0, 0.3)]
    run.speed_cmd = [(100.0, 0.4)]
    run.states = [m.StateChange(100.0, "NORMAL", "ok")]
    run.trusted = [(100.0, True)]
    run.registrations = [m.RegSample(100.0, 0.01, True, "NORMAL")]
    out = render_html(run)
    check_balanced(out)
    assert "NaN" not in out and "Infinity" not in out
    assert "0.3" in out


def test_nan_and_inf_are_dropped_counted_and_never_emitted():
    run = support.synthetic_run(duration=10.0)
    run.speed_actual[3] = (run.speed_actual[3][0], math.nan)
    run.yaw_cmd[5] = (run.yaw_cmd[5][0], math.inf)
    run.path[7] = run.path[7]._replace(x=math.nan)
    run.speed_cmd[9] = (math.nan, 1.0)
    run.registrations[2] = m.RegSample(run.registrations[2].t, math.nan, True, "NORMAL")
    out = render_html(run)
    check_balanced(out)
    assert "NaN" not in out and "Infinity" not in out
    assert "speed_actual_nonfinite: 1" in out and "yaw_cmd_nonfinite: 1" in out
    assert "path_nonfinite: 1" in out and "registrations_nonfinite: 1" in out
    viz_data(out)  # strict json (allow_nan=False would have raised on NaN)


def test_backwards_timestamps_are_dropped_and_counted():
    run = support.synthetic_run(duration=10.0)
    run.speed_actual[10] = (run.speed_actual[10][0] - 100.0, 1.0)
    out = render_html(run)
    assert "speed_actual_nonmonotonic: 1" in out


def test_huge_series_respect_decimation_and_size_bound():
    n = 200_000
    run = m.RunData(title="huge", t0=0.0, t1=1800.0)
    for i in range(n + 1):
        t = i * 1800.0 / n
        run.path.append(m.PathSample(t, math.sin(t / 50) * 5, math.cos(t / 70) * 5, 0.0,
                                     math.sin(t / 50) * 5, math.cos(t / 70) * 5, 0.5 + 0.5 * math.sin(t)))
    run.speed_actual = [(p.t, p.speed) for p in run.path]
    run.speed_cmd = [(p.t, p.speed * 1.1) for p in run.path]
    run.yaw_cmd = [(p.t, math.sin(p.t / 9)) for p in run.path]
    run.map_odom = [(p.t, 0.0, 0.0, 0.0) for p in run.path[::10]]
    run.registrations = [m.RegSample(i * 0.5, 0.01 + (i % 7) * 0.001, i % 5 != 0, "NORMAL") for i in range(3600)]
    out = render_html(run, max_points=4000)
    check_balanced(out)
    assert len(out) < 5_000_000, len(out)
    data = viz_data(out)
    for panel in data["tl"]["panels"]:
        for s in panel.get("series", []):
            assert len(s["pts"]) <= 4000, (panel["id"], len(s["pts"]))
        assert len(panel.get("pts", [])) <= 8000
    assert len(data["traj"]["samples"]) <= 4000
    # spikes survive min-max decimation: the series still reaches its extremes
    speed = next(p for p in data["tl"]["panels"] if p["id"] == "speed")
    assert max(v for _, v in speed["series"][0]["pts"]) == pytest.approx(1.0, abs=0.01)
    # table views are decimated the same way
    assert out.count("<tr>") < 8 * 4000 + 5000


def test_max_plot_points_changes_output_size():
    run = support.synthetic_run(duration=60.0, hz=50.0)
    small = render_html(run, max_points=200)
    big = render_html(run, max_points=4000)
    assert len(small) < len(big)
    assert all(len(s["pts"]) <= 200 for p in viz_data(small)["tl"]["panels"] for s in p.get("series", []))


def test_light_and_dark_css_and_selected_theme(full_html):
    assert "@media (prefers-color-scheme: dark)" in full_html
    assert ':root[data-theme="dark"]' in full_html and ':root[data-theme="light"]' in full_html
    assert "color-scheme: dark" in full_html and "color-scheme: light" in full_html
    for hexval in ("#fcfcfb", "#1a1a19", "#2a78d6", "#3987e5", "#0ca30c", "#d03b3b"):
        assert hexval in full_html
    assert 'id="theme-toggle"' in full_html


def test_every_chart_has_a_table_view(full_html):
    figures = re.findall(r'<figure class="panel[^"]*" id="panel-(\w+)" data-chart="(\w+)"', full_html)
    assert {c for _, c in figures} == CHART_IDS
    views = re.findall(r'<details class="table-view" data-chart="(\w+)"', full_html)
    assert sorted(views) == sorted(c for _, c in figures)
    assert full_html.count("<table") >= len(CHART_IDS)


def test_legends_status_icons_and_labels(full_html):
    speed = full_html.split('id="panel-speed"')[1].split("</figure>")[0]
    assert 'class="legend"' in speed and ">actual<" in speed and ">commanded<" in speed
    state = full_html.split('id="panel-state"')[1].split("</figure>")[0]
    for label in ("NORMAL", "OBS_DEGRADED", "SUSPECT", "LOST", "INITIALIZING", "TRUSTED", "NOT TRUSTED"):
        assert f">{label}<" in state, label  # legend label next to every status chip
    assert state.count('class="chip-ic') >= 6  # icon + label, never color alone
    # no panel uses a second y axis
    assert "yaxis2" not in full_html and "dual" not in full_html.lower()


def test_trajectory_markers_have_tooltips_and_results(full_html):
    traj = full_html.split('id="panel-trajectory"')[1].split("</figure>")[0]
    for needle in ("SUCCEEDED", "ABORTED", "CANCELED", "STATE SUSPECT", "STATE LOST", "RELOC ACCEPTED", "LIO RESTART"):
        assert needle in traj, needle
    assert traj.count('class="mk ') >= 8 and 'data-tip="' in traj
    assert 'class="goal-num' in traj


def test_footer_lists_sources_and_versions(full_html):
    footer = full_html.split('id="sec-footer"')[1]
    assert "/tf" in footer and "missing" in footer and "nav_viz 1.0.0" in footer
    assert "Generated" in footer and "Dropped samples" in footer


def action_only_run() -> m.RunData:
    """What a real sim run looks like: goals only via the action, positions from /plan."""
    raw = m.RawRun(bag_path="/real/run", t_first=100.0, t_last=160.0, counts={"/tf": 600})
    raw.tf_odom_base = [(100.0 + 0.1 * i, 0.02 * i, 0.01 * i, 0.0) for i in range(601)]
    raw.status_events = [(105.0, "aa", 2), (120.0, "aa", 4), (125.0, "bb", 2), (150.0, "bb", 6), (151.0, "cc", 2)]
    raw.uuid_plans = {"aa": [(0.0, 0.0), (3.0, 1.0)], "bb": [(1.0, 1.0), (-2.0, 1.125)],
                      "cc": [(0.0, 0.0), (-2.0, 1.125)]}  # goals 2 and 3 share a position
    raw.feedback = [(105.0 + 0.5 * k, "aa", 3.0 - 0.1 * k, 0, 0) for k in range(1, 30)]
    raw.map_odom = []
    raw.tf_map_odom = [(100.0, 0.0, 0.0, 0.0), (130.0, 0.0, 0.0, 0.0), (130.1, 8.0, 0.0, 0.0)]
    return m.assemble_run(raw, "real-like")


def test_action_only_goals_render_markers_results_and_source_note():
    out = render_html(action_only_run())
    check_balanced(out)
    traj = out.split('id="panel-trajectory"')[1].split("</figure>")[0]
    assert traj.count('class="goal-num') == 3  # markers exist without /goal_pose
    assert "0 from /goal_pose, 3 planned goals" in traj
    assert "planned goal (last pose of the first /plan after acceptance)" in traj  # tooltip source row
    goals = out.split('id="panel-goals"')[1].split("</figure>")[0]
    for needle in ("#1 SUCCEEDED", "#2 ABORTED", "#3 UNFINISHED", "SUCCEEDED", "ABORTED", "UNFINISHED"):
        assert needle in goals, needle
    assert "planned goal" in goals  # per-segment source in the table view
    assert "[planned goal]" in out  # event table


def test_overlapping_markers_are_fanned_out_in_screen_pixels():
    out = render_html(action_only_run())
    traj = out.split('id="panel-trajectory"')[1].split("</figure>")[0]
    offsets = re.findall(r'class="mk [^"]*" data-bx="[-\d.]+" data-by="[-\d.]+" data-ox="([-\d.]+)" data-oy="([-\d.]+)"', traj)
    assert offsets and any((ox, oy) != ("0.0", "0.0") for ox, oy in offsets)
    moved = [t for t in re.findall(r'data-tip="([^"]*)"', traj) if "drawn offset" in t]
    assert moved and any("Goal 2" in t or "Goal 3" in t for t in moved)


def test_distance_panel_uses_feedback_then_straight_line_and_says_so():
    out = render_html(action_only_run())
    panel = out.split('id="panel-goaldist"')[1].split("</figure>")[0]
    assert "nav2 feedback" in panel and "straight-line" in panel  # both sources -> legend
    assert "feedback.distance_remaining" in panel
    data = viz_data(out)
    dist = next(p for p in data["tl"]["panels"] if p["id"] == "goaldist")
    assert [s["name"] for s in dist["series"]] == ["nav2 feedback", "straight-line"]
    only_pose = render_html(support.synthetic_run())  # feedback only for goal 2
    assert [s["name"] for s in next(p for p in viz_data(only_pose)["tl"]["panels"] if p["id"] == "goaldist")["series"]] == [
        "nav2 feedback", "straight-line"]


def test_goal_markers_without_any_position_are_skipped_without_crashing():
    raw = m.RawRun(t_first=0.0, t_last=10.0)
    raw.tf_odom_base = [(float(i), float(i), 0.0, 0.0) for i in range(11)]
    raw.status_events = [(2.0, "aa", 2)]  # accepted but no /plan and no /goal_pose
    out = render_html(m.assemble_run(raw))
    check_balanced(out)
    assert "position unknown" in out and 'class="goal-num' not in out
    assert "No data" in out.split('id="panel-goaldist"')[1].split("</figure>")[0]


def test_largest_jump_tile_shows_its_time():
    out = render_html(action_only_run())
    tile = out.split("Largest map→odom jump")[1].split("</div></div>")[0]
    assert "8.000" in tile and "at t = 30.1 s" in tile
    assert 'title="Largest step between consecutive map-&gt;odom samples: 8.000 m' in out
    assert "completed at t = 30.100 s" in out
