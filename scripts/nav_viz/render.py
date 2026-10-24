"""RunData -> one self-contained HTML report (inline SVG, CSS, vanilla JS).

Pure: no ROS, no file or network access. Everything that can come from a bag
(log lines, goal names, bag path, title) is HTML-escaped; data handed to the
page script is JSON with ``<``, ``>`` and ``&`` escaped, and the script only
writes it with ``textContent``.
"""

from __future__ import annotations

import json
import math
from datetime import datetime, timezone
from typing import Any, Final

from . import __version__
from .assets import JS, build_css
from .charts import (
    TimeAxis,
    BandRow,
    RESULT_STYLE,
    band_panel,
    chip_svg,
    error_panel,
    esc,
    event_style,
    line_panel,
    marks_panel,
    state_row,
    trusted_row,
    W,
    X0,
    X1,
)
from .map_layers import MapLayer
from .model import (
    EXPECTED_SOURCES,
    GT_EVENT_M,
    GT_WRONG_M,
    RunData,
    distance_travelled,
    goal_counts,
    goal_distance_series,
    goal_end_time,
    ground_truth_stats,
    largest_map_odom_jump_at,
    map_odom_offsets,
    map_odom_steps,
    position_errors,
    state_transitions,
    trusted_percent,
)
from .trajectory import build_trajectory

DEFAULT_MAX_POINTS: Final = 4000
MAX_EVENT_ROWS: Final = 2000
SECTION_IDS: Final = ("sec-summary", "sec-trajectory", "sec-timelines", "sec-events", "sec-footer")


def _start_text(t0: float) -> str:
    try:
        return datetime.fromtimestamp(t0, timezone.utc).strftime("%Y-%m-%d %H:%M:%S UTC") + f" (bag time {t0:.3f} s)"
    except (OverflowError, OSError, ValueError):
        return f"bag time {t0:.3f} s"


def _duration_text(seconds: float) -> str:
    s = int(round(seconds))
    h, rem = divmod(s, 3600)
    m, sec = divmod(rem, 60)
    clock = f"{h}:{m:02d}:{sec:02d}" if h else f"{m}:{sec:02d}"
    return f"{seconds:.1f} s ({clock})"


def _tile(label: str, value: str | None, unit: str = "", sub: str = "", badge: str = "", title: str = "") -> str:
    title_attr = f' title="{esc(title)}"' if title else ""
    shown = "—" if value is None else esc(value)
    unit_html = f" <small>{esc(unit)}</small>" if unit and value is not None else ""
    sub_html = f'<div class="sub">{esc(sub)}</div>' if sub else ""
    return (f'<div class="tile"{title_attr}><div class="lab">{badge}<span>{esc(label)}</span></div>'
            f'<div class="val">{shown}{unit_html}</div>{sub_html}</div>')


def _tiles(run: RunData) -> str:
    speeds = [v for _, v in run.speed_actual]
    counts = goal_counts(run.goals)
    pct = trusted_percent(run.trusted, run.t1)
    jump_at = largest_map_odom_jump_at(run.map_odom)
    jump = jump_at[0] if jump_at else None
    reloc = sum(1 for e in run.events if e.kind == "global_reloc")
    no_odo = "no odometry or odom->base_link TF"
    tiles = [
        _tile("Distance travelled", f"{distance_travelled(run.path):.1f}" if run.path else None, "m",
              "" if run.path else no_odo),
        _tile("Mean speed", f"{sum(speeds) / len(speeds):.2f}" if speeds else None, "m/s",
              "" if speeds else no_odo),
        _tile("Max speed", f"{max(speeds):.2f}" if speeds else None, "m/s", "" if speeds else no_odo),
        _tile("Goals", str(counts["total"]),
              sub=f"{counts['unfinished']} unfinished" if counts["unfinished"] else ""),
        _tile("Goals succeeded", str(counts["succeeded"]), badge=chip_svg("st-good", "ok", 14)),
        _tile("Goals aborted", str(counts["aborted"]), badge=chip_svg("st-crit", "lost", 14)),
        _tile("Goals canceled", str(counts["canceled"]), badge=chip_svg("st-warn", "cancel", 14)),
        _tile("Pose trusted", f"{pct:.1f}" if pct is not None else None, "% of time",
              "" if pct is not None else "no /localization/pose_trusted"),
        _tile("State transitions", str(state_transitions(run.states)) if run.states else None,
              sub="" if run.states else "no localization state data"),
        _tile("Global relocalizations accepted", str(reloc)),
        _tile("Largest map→odom jump", f"{jump:.3f}" if jump is not None else None, "m",
              f"at t = {jump_at[1] - run.t0:.1f} s" if jump_at else "needs ≥ 2 map->odom samples",
              title=(f"Largest step between consecutive map->odom samples: {jump:.3f} m, "
                     f"completed at t = {jump_at[1] - run.t0:.3f} s (bag time {jump_at[1]:.3f})") if jump_at else ""),
    ]
    tiles += _gt_tiles(run)
    return f'<div class="tiles">{"".join(tiles)}</div>'


def _gt_tiles(run: RunData) -> list[str]:
    """Error tiles; empty unless the bag carried simulator truth."""
    al = run.gt_alignment
    if not run.ground_truth or not al:
        return []
    if al.get("status") != "ok":
        why = "alignment refused, see notes"
        return [_tile("Max position error", None, "m", why), _tile("Final position error", None, "m", why),
                _tile(f"% of trusted time with error > {GT_WRONG_M:g} m", None, "%", why),
                _tile("Truth alignment residual", f"{al['residual_m']:.3f}" if al.get("residual_m") is not None else None,
                      "m RMS", "above the 0.3 m limit" if al.get("residual_m") is not None else "too few samples")]
    stats = ground_truth_stats(run)
    pct = stats.trusted_wrong_percent
    if pct is None:
        wrong = _tile(f"% of trusted time with error > {GT_WRONG_M:g} m", None, "%",
                      "needs /localization/pose_trusted" if not run.trusted else "pose never trusted")
    else:
        bad = pct > 0
        wrong = _tile(f"% of trusted time with error > {GT_WRONG_M:g} m", f"{pct:.1f}", "%",
                      "TRUSTED BUT WRONG" if bad else "none",
                      badge=chip_svg("st-crit", "degraded", 14) if bad else chip_svg("st-good", "ok", 14),
                      title="Share of the time with pose_trusted true in which the position estimate was "
                            f"more than {GT_WRONG_M:g} m from the simulator ground truth (time-weighted)")
    res = al.get("residual_m")
    return [
        _tile("Max position error", f"{stats.max_error:.2f}" if stats.max_error is not None else None, "m",
              "vs simulator ground truth"),
        _tile("Final position error", f"{stats.final_error:.2f}" if stats.final_error is not None else None, "m",
              "vs simulator ground truth"),
        wrong,
        _tile("Truth alignment residual", f"{res:.3f}" if res is not None else None, "m RMS",
              f"world→map, {al.get('method', 'auto')}",
              title="RMS distance between the aligned truth and the node's own pose in the alignment window"),
    ]


def _goals_row(run: RunData) -> BandRow:
    sources = {"goal_pose": "goal_pose", "plan": "planned goal"}
    segs = []
    for i, g in enumerate(run.goals):
        end = max(goal_end_time(run.goals, i, run.t1), g.t)
        segs.append((g.t, end, f"#{g.index} {g.result or 'UNFINISHED'}", sources.get(g.pos_source, "position unknown")))

    def style(name: str) -> tuple[str, str, str]:
        word = name.split(" ", 1)[-1]
        cls, ic = RESULT_STYLE.get(word, ("st-neutral", "pending"))
        return cls, ic, word

    return BandRow("goal", segs, style, "position source")


def _events_table(run: RunData) -> str:
    if not run.events:
        return ('<p class="empty"><span class="empty-ic" aria-hidden="true"></span>No events. Needs /rosout '
                '(small_gicp_relocalization), /localization/state, /goal_pose or the NavigateToPose status.</p>')
    shown = run.events[:MAX_EVENT_ROWS]
    rows = []
    for e in shown:
        cls, ic, label = event_style(e.kind, e.text)
        rows.append(
            f'<tr><td>{(e.t - run.t0):.3f}</td>'
            f'<td><span class="kind">{chip_svg(cls, ic, 14)}<span>{esc(label)}</span></span></td>'
            f'<td class="txt">{esc(e.text)}</td></tr>')
    cap = f"{len(run.events)} events" + ("" if len(shown) == len(run.events) else f" (first {len(shown)} shown)")
    return (f'<div class="ev-wrap"><table id="events-table"><caption>{esc(cap)}</caption><thead><tr>'
            '<th scope="col">time (s)</th><th scope="col">kind</th><th scope="col">text</th></tr></thead>'
            f'<tbody>{"".join(rows)}</tbody></table></div>')


def _gt_footer(run: RunData) -> str:
    info, al = run.gt_info, run.gt_alignment
    if not run.ground_truth and not info:
        return ""
    items = []
    if info:
        match = {"name": "child_frame_id ends with the entity name",
                 "first": "first transform of each message (the bridge left child_frame_id empty)"}.get(
            info.get("match", ""), "no match")
        items.append(f"topic {info.get('topic') or '(none)'}, entity '{info.get('entity', '')}': {match}")
        items.append(f"{info.get('messages', 0)} messages, {info.get('used', 0)} samples kept, "
                     f"{info.get('unmatched', 0)} messages without the entity"
                     + (f"; names seen: {', '.join(info['names_seen'])}" if info.get("names_seen") else ""))
    if al:
        if al.get("status") == "ok":
            items.append(f"world→map ({al.get('method')}): map frame at ({al['x']:.3f}, {al['y']:.3f}) m, "
                         f"yaw {math.degrees(al['yaw']):.2f} deg in the Gazebo world")
        else:
            items.append(f"world→map refused: {al.get('reason', '')}")
        if al.get("residual_m") is not None:
            items.append(f"alignment window {al.get('window_s'):g} s, {al.get('samples')} samples over "
                         f"{al.get('span_s', 0):.1f} s, residual {al['residual_m']:.3f} m RMS "
                         f"(max {al['max_residual_m']:.3f} m), yaw residual {al['yaw_residual_deg']:.2f} deg")
    items.append(f"'wrong' means a position error above {GT_WRONG_M:g} m; the TRUSTED BUT WRONG event fires "
                 f"above {GT_EVENT_M:g} m. Valid only if the node was right in the alignment window.")
    return "<h2>Simulator ground truth</h2><ul>" + "".join(f"<li>{esc(i)}</li>" for i in items) + "</ul>"


def _footer(run: RunData, generated_at: datetime, max_points: int, layers: list[MapLayer]) -> str:
    items = []
    for topic in EXPECTED_SOURCES:
        n = run.sources.get(topic, 0)
        if n > 0:
            items.append(f'<li class="found">{chip_svg("st-good", "ok", 12)} {esc(topic)}: {n} messages</li>')
        else:
            items.append(f'<li class="missing">{chip_svg("st-neutral", "cancel", 12)} {esc(topic)}: missing</li>')
    dropped = "".join(f"<li>{esc(k)}: {v}</li>" for k, v in sorted(run.dropped.items())) or "<li>none</li>"
    notes = "".join(f"<li>{esc(n)}</li>" for n in run.notes) or "<li>none</li>"
    layer_txt = "".join(f"<li>{esc(layer.description)}</li>" for layer in layers) or "<li>none</li>"
    return (
        f'<footer id="sec-footer"><h2>About this report</h2>'
        f'<p>Generated {esc(generated_at.strftime("%Y-%m-%d %H:%M:%S UTC"))} by nav_viz {esc(__version__)}. '
        f'Series are decimated (min-max per time bucket) to at most {max_points} points for plotting; '
        f'metrics are computed from the full data.</p>'
        f'<h2>Data sources</h2><ul>{"".join(items)}</ul>'
        f'{_gt_footer(run)}'
        f'<h2>Background layers</h2><ul>{layer_txt}</ul>'
        f'<h2>Dropped samples (non-finite or backwards timestamps)</h2><ul>{dropped}</ul>'
        f'<h2>Notes</h2><ul>{notes}</ul></footer>')


def _json_for_script(data: Any) -> str:
    text = json.dumps(data, separators=(",", ":"), ensure_ascii=True, allow_nan=False)
    return text.replace("<", "\\u003c").replace(">", "\\u003e").replace("&", "\\u0026")


def render_html(
    run: RunData,
    layers: list[MapLayer] | None = None,
    *,
    max_points: int = DEFAULT_MAX_POINTS,
    generated_at: datetime | None = None,
) -> str:
    run = run.sanitized()
    layers = list(layers or [])
    max_points = max(16, int(max_points))
    generated_at = generated_at or datetime.now(timezone.utc)
    axis = TimeAxis(run.t0, run.t1)

    gt_errors = position_errors(run)
    traj_html, traj_spec = build_trajectory(run, layers, max_points, gt_errors)

    cmd_note = f"commanded: {run.cmd_topic}" if run.cmd_topic else ""
    speed_html, speed_spec = line_panel(
        "speed", "Speed: actual vs commanded", "m/s",
        [{"name": "actual", "slot": 1, "segments": [run.speed_actual]},
         {"name": "commanded", "slot": 2, "segments": [run.speed_cmd]}],
        axis, max_points, note=cmd_note,
        empty_why="Needs /localization/odometry or odom->base_link in /tf (actual), and one of "
                  "/cmd_vel_chassis, /control/nav_cmd_vel, /cmd_vel_controller (commanded).")
    yaw_html, yaw_spec = line_panel(
        "yaw", "Yaw rate: commanded", "rad/s",
        [{"name": "commanded", "slot": 2, "segments": [run.yaw_cmd]},
         {"name": "actual", "slot": 1, "segments": [run.yaw_actual]}],
        axis, max_points, note=cmd_note,
        empty_why="Needs one of /cmd_vel_chassis, /control/nav_cmd_vel, /cmd_vel_controller.")
    state_rows = [state_row(run.states, run.t1)] if run.states else []
    if run.trusted:
        state_rows.append(trusted_row(run.trusted, run.t1))
    state_html, state_spec = band_panel(
        "state", "Localization state and pose_trusted", state_rows, axis,
        empty_why="Needs /localization/state, /localization/pose_trusted or Localization state lines in /rosout.")
    goals_html, goals_spec = band_panel(
        "goals", "Goals and results", [_goals_row(run)], axis,
        note="Each segment runs from the goal being sent (or accepted) to its result, or to the next goal.",
        empty_why="Needs /navigate_to_pose/_action/status or /goal_pose.")
    gt_panels: list[str] = []
    gt_specs: list[Any] = []
    if run.ground_truth:
        al = run.gt_alignment or {}
        refused = al.get("status") != "ok"
        err_html, err_spec = error_panel(
            "gterr", "Position error vs ground truth", gt_errors, run.trusted, axis, max_points, wrong_m=GT_WRONG_M,
            note=("Simulator truth aligned to the map frame (assumes the node was right in the first "
                  f"{al.get('window_s', 8):g} s). Red shading: pose_trusted is true while the error exceeds "
                  f"{GT_WRONG_M:g} m."
                  + ("" if run.trusted else " No /localization/pose_trusted in the bag: no trusted analysis.")),
            empty_why=(al.get("reason") or "No overlap between the truth and the path.") if refused else
                      "The truth series does not overlap the estimated path.")
        gt_panels.append(err_html)
        gt_specs.append(err_spec)
        if not refused and gt_errors:
            gtyaw_html, gtyaw_spec = line_panel(
                "gtyaw", "Yaw error vs ground truth", "deg",
                [{"name": "yaw error", "slot": 2, "segments": [[(t, y) for t, _, y in gt_errors]]}],
                axis, max_points, digits=2,
                note="Absolute heading difference between the estimate and the aligned truth (0..180 deg).")
            gt_panels.append(gtyaw_html)
            gt_specs.append(gtyaw_spec)
    offsets = map_odom_offsets(run.map_odom)
    corr_html, corr_spec = line_panel(
        "mapodom", "map→odom correction", "m",
        [{"name": "offset", "slot": 1, "segments": [offsets]},
         {"name": "step", "slot": 3, "segments": [map_odom_steps(run.map_odom)]}],
        axis, max_points,
        note="offset: |Δxy| from the first map->odom value; step: |Δxy| between consecutive samples (jumps show as spikes).",
        digits=3, empty_why="Needs a dynamic map->odom transform in /tf (otherwise treated as identity).")
    acc = [(r.t, r.mean_error, r.state) for r in run.registrations if r.accepted]
    rej = [(r.t, r.mean_error, r.state) for r in run.registrations if not r.accepted]
    reg_html, reg_spec = marks_panel(
        "registration", "Registration mean_error (log scale)", "m", acc, rej, axis, max_points,
        empty_why="Needs 'GICP accepted/rejected ... mean_error=' lines from small_gicp_relocalization in /rosout.")
    dist = goal_distance_series(run)
    goal_html, goal_spec = line_panel(
        "goaldist", "Distance to active goal", "m",
        [{"name": "nav2 feedback", "slot": 1, "segments": dist["feedback"]},
         {"name": "straight-line", "slot": 3, "segments": dist["straight"]}],
        axis, max_points,
        note="nav2 feedback.distance_remaining where the bag has it; otherwise the straight-line map distance "
             "to the goal position (/goal_pose, else the planned goal). One line per goal interval.",
        empty_why="Needs /navigate_to_pose/_action/feedback, or a goal position (/goal_pose or a /plan after the goal).")

    specs = [s for s in (speed_spec, yaw_spec, state_spec, *gt_specs, corr_spec, reg_spec, goals_spec, goal_spec) if s]
    data = {
        "tl": {"span": axis.span, "x0": X0, "x1": X1, "vbw": W, "panels": specs} if specs else None,
        "traj": traj_spec,
    }

    notes = "".join(f'<p class="note">{esc(n)}</p>' for n in run.notes)
    body = f"""<header class="top"><div><h1>{esc(run.title)}</h1>
<p class="meta">Bag: <code>{esc(run.bag_path or "(none)")}</code></p>
<p class="meta">Start: {esc(_start_text(run.t0))} &middot; Duration: {esc(_duration_text(max(0.0, run.t1 - run.t0)))}</p></div>
<button type="button" id="theme-toggle" aria-label="Color theme">Theme: auto</button></header>
<main>
<section id="sec-summary" aria-labelledby="h-summary"><h2 id="h-summary">Summary</h2>{_tiles(run)}{notes}</section>
<section id="sec-trajectory" aria-labelledby="h-traj"><h2 id="h-traj">Trajectory</h2>{traj_html}</section>
<section id="sec-timelines" aria-labelledby="h-tl"><h2 id="h-tl">Timelines</h2>
<p class="note">One shared time axis; hover any panel to link the crosshair across all panels and the trajectory.</p>
{speed_html}{yaw_html}{state_html}{''.join(gt_panels)}{corr_html}{reg_html}{goals_html}{goal_html}
<div class="axis-sticky">{axis.axis_svg()}</div></section>
<section id="sec-events" aria-labelledby="h-ev"><h2 id="h-ev">Events</h2>{_events_table(run)}</section>
</main>
{_footer(run, generated_at, max_points, layers)}
<div id="tip" role="tooltip" hidden></div>
<script id="viz-data" type="application/json">{_json_for_script(data)}</script>
<script>{JS}</script>"""
    return (
        '<!DOCTYPE html>\n<html lang="en"><head><meta charset="utf-8">'
        '<meta name="viewport" content="width=device-width, initial-scale=1">'
        '<meta name="color-scheme" content="light dark">'
        f'<title>{esc(run.title)}</title><style>{build_css()}</style></head>\n<body>{body}</body></html>\n'
    )
