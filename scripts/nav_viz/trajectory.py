"""Top-down trajectory panel: map background, speed-colored path, markers.

The static SVG is complete without JavaScript except the axes (grid + meter
labels), which the page script draws for the current zoom. Colors are CSS
classes only; speed uses a 5-step one-hue ramp (``sp0``..``sp4``).
"""

from __future__ import annotations

import base64
import json
import math
from typing import Any, Final

from .charts import (
    RESULT_STYLE,
    chip_svg,
    esc,
    event_style,
    fmt_val,
    icon,
    n1,
    panel_head,
    table_html,
    table_view,
    empty_panel,
)
from .map_layers import MapLayer
from .model import (
    GT_EVENT_KIND,
    RunData,
    event_position,
    ground_truth_map_path,
    position_errors,
    state_at,
    stride_sample,
)

VIEW_W: Final = 960
MARGIN_L: Final = 46
MARGIN_R: Final = 10
MARGIN_T: Final = 10
MARGIN_B: Final = 30
MAX_PLOT_H: Final = 640
MIN_PLOT_H: Final = 240
SPEED_BUCKETS: Final = 5
MAP_STATES_ON_MAP: Final = ("SUSPECT", "LOST")
LABEL_MIN_DIST: Final = 64.0
MARKER_MIN_DIST: Final = 19.0  # px: markers closer than this are fanned out (vertical first: labels sit to the right)
_FAN: Final = [(dx, dy) for r in (22, 44) for dx, dy in
               ((0, -r), (0, r), (-r, 0), (r, 0), (r, -r), (-r, -r), (r, r), (-r, r))]
POS_SOURCE_TEXT: Final = {
    "goal_pose": "/goal_pose",
    "plan": "planned goal (last pose of the first /plan after acceptance)",
}


def _tip(title: str, rows: list[tuple[str, str]]) -> tuple[str, list[tuple[str, str]]]:
    return title, rows


def _tip_attr(tip: tuple[str, list[tuple[str, str]]], moved: bool) -> str:
    title, rows = tip
    if moved:
        rows = rows + [("note", "drawn offset to avoid overlapping markers")]
    return esc(json.dumps({"title": title, "rows": rows}, ensure_ascii=False))


def build_trajectory(
    run: RunData, layers: list[MapLayer], max_points: int,
    gt_errors: list[tuple[float, float, float]] | None = None,
) -> tuple[str, dict[str, Any] | None]:
    goals_xy = [g for g in run.goals if g.x is not None and g.y is not None]
    gt_full = ground_truth_map_path(run)
    gt_pts = stride_sample(gt_full, max(2, max_points)) if gt_full else []
    gt_errors = position_errors(run) if gt_errors is None and gt_full else (gt_errors or [])
    err_by_t = {t: e for t, e, _ in gt_errors}
    if not run.path and not goals_xy and not layers and not gt_pts:
        return empty_panel(
            "trajectory", "Trajectory",
            "Needs /tf (odom->base_link, optionally map->odom) or /localization/odometry."), None

    pts = stride_sample(run.path, max(2, max_points)) if run.path else []

    # events that get a marker on the map
    ev_marks = []
    for ev in run.events:
        if ev.kind in ("global_reloc", "lio_restart", GT_EVENT_KIND) or (
            ev.kind == "state" and event_style(ev.kind, ev.text)[2].split(" ", 1)[1] in MAP_STATES_ON_MAP
        ):
            pos = event_position(run, ev)
            if pos:
                ev_marks.append((ev, pos))

    # world bounding box
    xs: list[float] = []
    ys: list[float] = []
    for s in pts:
        xs.append(s.x)
        ys.append(s.y)
    for g in goals_xy:
        xs.append(g.x)  # type: ignore[arg-type]
        ys.append(g.y)  # type: ignore[arg-type]
        for px, py in g.plan:
            xs.append(px)
            ys.append(py)
    for _, (x, y) in ev_marks:
        xs.append(x)
        ys.append(y)
    for row in gt_pts:
        xs.append(row[1])
        ys.append(row[2])
    for layer in layers:
        xs.extend((layer.x_min, layer.x_max))
        ys.extend((layer.y_min, layer.y_max))
    if not xs:
        xs, ys = [0.0], [0.0]
    x_lo, x_hi, y_lo, y_hi = min(xs), max(xs), min(ys), max(ys)
    pad = 0.03 * max(x_hi - x_lo, y_hi - y_lo, 2.0)
    x_lo, x_hi, y_lo, y_hi = x_lo - pad, x_hi + pad, y_lo - pad, y_hi + pad
    dx, dy = max(x_hi - x_lo, 1.0), max(y_hi - y_lo, 1.0)

    plot_w = VIEW_W - MARGIN_L - MARGIN_R
    scale = plot_w / dx
    plot_h = scale * dy
    if plot_h > MAX_PLOT_H:
        scale = MAX_PLOT_H / dy
        plot_h = MAX_PLOT_H
    elif plot_h < MIN_PLOT_H:
        plot_h = MIN_PLOT_H
    off_x = MARGIN_L + (plot_w - scale * dx) / 2.0
    off_y = MARGIN_T + (plot_h - scale * dy) / 2.0
    view_h = MARGIN_T + plot_h + MARGIN_B

    def bx(x: float) -> float:
        return off_x + scale * (x - x_lo)

    def by(y: float) -> float:
        return off_y + scale * (y_hi - y)

    # projection for the page script: bx = ox + s*x, by = oy - s*y
    proj = {"ox": off_x - scale * x_lo, "oy": off_y + scale * y_hi, "s": scale}

    # speed colored path (buckets by mean speed of each segment)
    vmax = max((s.speed for s in run.path), default=0.0)
    vmax = vmax if vmax > 1e-9 else 1.0
    buckets: list[list[str]] = [[] for _ in range(SPEED_BUCKETS)]
    for a, b in zip(pts, pts[1:]):
        k = min(SPEED_BUCKETS - 1, int((a.speed + b.speed) / 2 / vmax * SPEED_BUCKETS))
        buckets[k].append(f"M{n1(bx(a.x))} {n1(by(a.y))}L{n1(bx(b.x))} {n1(by(b.y))}")
    world = []
    for layer in layers:
        uri = "data:image/png;base64," + base64.b64encode(layer.png).decode("ascii")
        world.append(
            f'<image class="bg" href="{uri}" x="{n1(bx(layer.x_min))}" y="{n1(by(layer.y_max))}" '
            f'width="{n1(scale * (layer.x_max - layer.x_min))}" '
            f'height="{n1(scale * (layer.y_max - layer.y_min))}" preserveAspectRatio="none"/>')
    for g in goals_xy:
        if len(g.plan) >= 2:
            world.append('<polyline class="plan" points="' + " ".join(
                f"{n1(bx(px))},{n1(by(py))}" for px, py in g.plan) + '"/>')
    for k, segs in enumerate(buckets):
        if segs:
            world.append(f'<path class="pth sp{k}" d="{"".join(segs)}"/>')
    if len(gt_pts) >= 2:  # dashed, drawn over the estimate so a hidden stretch is still visible
        world.append('<path class="gt-path" d="M' + "L".join(f"{n1(bx(r[1]))} {n1(by(r[2]))}" for r in gt_pts) + '"/>')
    if len(pts) == 1:
        world.append(f'<path class="pth sp{min(SPEED_BUCKETS - 1, 0)}" d="M{n1(bx(pts[0].x))} {n1(by(pts[0].y))}h0.01"/>')

    # markers
    marks: list[str] = []
    table_rows: list[tuple[str, str, str, str, str]] = []
    label_pos: list[tuple[float, float]] = []

    placed: list[tuple[float, float]] = []

    def marker(kind: str, mx: float, my: float, tip: tuple[str, list[tuple[str, str]]], body: str,
               label: str = "", cls: str = "") -> None:
        px, py = bx(mx), by(my)
        ox = oy = 0.0
        if any(math.hypot(px - qx, py - qy) < MARKER_MIN_DIST for qx, qy in placed):
            for dx, dy in _FAN:  # screen-pixel offset, kept constant when zooming
                if all(math.hypot(px + dx - qx, py + dy - qy) >= MARKER_MIN_DIST for qx, qy in placed):
                    ox, oy = float(dx), float(dy)
                    break
        placed.append((px + ox, py + oy))
        text = ""
        if label and all(math.hypot(px - lx, py - ly) >= LABEL_MIN_DIST for lx, ly in label_pos):
            label_pos.append((px, py))
            text = f'<text class="mk-label" x="13" y="4">{esc(label)}</text>'
        marks.append(
            f'<g class="mk {cls}" data-bx="{n1(px)}" data-by="{n1(py)}" data-ox="{n1(ox)}" data-oy="{n1(oy)}" '
            f'tabindex="0" role="img" aria-label="{esc(label or kind)}" data-tip="{_tip_attr(tip, bool(ox or oy))}" '
            f'transform="translate({n1(px + ox)} {n1(py + oy)})"><circle class="hit" r="14"/>{body}{text}</g>')

    if pts:
        first, last = run.path[0], run.path[-1]
        marker("start", first.x, first.y,
               _tip("Start", [("t", "0 s"), ("x, y", f"{first.x:.2f}, {first.y:.2f} m")]),
               '<circle class="mk-start" r="6"/>', "start")
        marker("end", last.x, last.y,
               _tip("End", [("t", f"{last.t - run.t0:.1f} s"), ("x, y", f"{last.x:.2f}, {last.y:.2f} m")]),
               '<rect class="mk-end" x="-5" y="-5" width="10" height="10"/>', "end")
        table_rows.append(("start", f"{first.t - run.t0:.3f}", fmt_val(first.x, 3), fmt_val(first.y, 3), ""))
        table_rows.append(("end", f"{last.t - run.t0:.3f}", fmt_val(last.x, 3), fmt_val(last.y, 3), ""))
    if gt_pts:
        gend = gt_pts[-1]
        rows = [("t", f"{gend[0] - run.t0:.1f} s"), ("x, y", f"{gend[1]:.2f}, {gend[2]:.2f} m (map frame, aligned)")]
        if gt_errors:
            rows.append(("position error of the estimate at the end", f"{gt_errors[-1][1]:.2f} m"))
        marker("gt_end", gend[1], gend[2], _tip("Ground truth end (sim)", rows),
               '<path class="mk-gt-end" d="M0 -8L8 0L0 8L-8 0Z"/>', "truth end")
        table_rows.append(("truth end", f"{gend[0] - run.t0:.3f}", fmt_val(gend[1], 3), fmt_val(gend[2], 3),
                           f"error at end {gt_errors[-1][1]:.2f} m" if gt_errors else ""))

    for ev, (x, y) in ev_marks:
        cls, ic, label = event_style(ev.kind, ev.text)
        title = label
        marker(ev.kind, x, y,
               _tip(title, [("t", f"{ev.t - run.t0:.1f} s"), ("x, y", f"{x:.2f}, {y:.2f} m"),
                            ("detail", ev.text[:240])]),
               f'<circle class="fillsh ring" r="9"/>{icon(ic, 0, 0, 5)}', label,
               cls)
        table_rows.append((label, f"{ev.t - run.t0:.3f}", fmt_val(x, 3), fmt_val(y, 3), ev.text[:200]))

    for g in goals_xy:
        cls, ic = RESULT_STYLE.get(g.result or "", ("st-neutral", "pending"))
        result = g.result or "UNFINISHED"
        rows = [("t", f"{g.t - run.t0:.1f} s"), ("x, y", f"{g.x:.2f}, {g.y:.2f} m"), ("result", result),
                ("position source", POS_SOURCE_TEXT.get(g.pos_source, "unknown"))]
        if g.t_result is not None:
            rows.append(("took", f"{g.t_result - g.t:.1f} s"))
        body = (f'<circle class="fillsh ring" r="10"/>'
                f'<text class="goal-num onfill" y="4" text-anchor="middle">{g.index}</text>'
                f'<g transform="translate(9 -9)"><circle class="badge-bg" r="5.5"/>'
                f'{icon(ic, 0, 0, 3.4).replace("onfill", "ink")}</g>')
        marker("goal", g.x, g.y, _tip(g.label, rows), body, "", cls)  # type: ignore[arg-type]
        table_rows.append((f"{g.label} ({result})", f"{g.t - run.t0:.3f}", fmt_val(g.x, 3), fmt_val(g.y, 3),
                           "source: " + POS_SOURCE_TEXT.get(g.pos_source, "unknown")))  # type: ignore[arg-type]

    # hover samples: [bx, by, t_rel, speed, x, y, state_index]
    state_names: list[str] = []
    samples = []
    for s in pts:
        st = state_at(run.states, s.t)
        name = st.state if st else ""
        if name not in state_names:
            state_names.append(name)
        row = [round(bx(s.x), 1), round(by(s.y), 1), round(s.t - run.t0, 3),
               round(s.speed, 3), round(s.x, 3), round(s.y, 3), state_names.index(name)]
        if err_by_t:
            err = err_by_t.get(s.t)
            row.append(None if err is None else round(err, 3))
        samples.append(row)

    # legend
    ramp = "".join(f'<span class="sw sp{k}"></span>' for k in range(SPEED_BUCKETS))
    legend = [f'<li class="cbar"><span class="cb-lab">0</span><span class="cb-ramp">{ramp}</span>'
              f'<span class="cb-lab">{esc(f"{vmax:.2f}")} m/s</span><span class="cb-title">speed</span></li>']
    if goals_xy:
        for res in ("SUCCEEDED", "ABORTED", "CANCELED", None):
            if any(g.result == res for g in goals_xy):
                cls, ic = RESULT_STYLE.get(res or "", ("st-neutral", "pending"))
                legend.append(f'<li>{chip_svg(cls, ic, 16)}<span>goal {esc(res or "UNFINISHED")}</span></li>')
    seen = {}
    for ev, _ in ev_marks:
        cls, ic, label = event_style(ev.kind, ev.text)
        seen.setdefault(label, (cls, ic))
    for label, (cls, ic) in seen.items():
        legend.append(f'<li>{chip_svg(cls, ic, 16)}<span>{esc(label)}</span></li>')
    if len(gt_pts) >= 2:
        legend.append('<li><svg class="key" width="22" height="12" aria-hidden="true">'
                      '<line class="gt-path" x1="2" x2="20" y1="6" y2="6"/></svg><span>ground truth (sim)</span></li>')
    if any(len(g.plan) >= 2 for g in goals_xy):
        legend.append('<li><svg class="key" width="22" height="12" aria-hidden="true">'
                      '<line class="plan" x1="2" x2="20" y1="6" y2="6"/></svg><span>first plan after goal</span></li>')
    for layer in layers:
        legend.append(f'<li><span class="note">{esc(layer.description)}</span></li>')

    gt_dot = '<circle id="tdot2" class="hover-dot gt" r="5" visibility="hidden"/>' if len(gt_pts) >= 2 else ""
    svg = (
        f'<svg id="traj" class="traj-svg" viewBox="0 0 {VIEW_W} {n1(view_h)}" role="group" '
        f'aria-labelledby="h-trajectory" data-plot="{MARGIN_L},{MARGIN_T},{n1(plot_w)},{n1(plot_h)}">'
        f'<defs><clipPath id="tclip"><rect x="{MARGIN_L}" y="{MARGIN_T}" width="{n1(plot_w)}" '
        f'height="{n1(plot_h)}"/></clipPath></defs>'
        f'<rect class="plot-bg" x="{MARGIN_L}" y="{MARGIN_T}" width="{n1(plot_w)}" height="{n1(plot_h)}"/>'
        f'<g clip-path="url(#tclip)"><g id="tgrid"></g><g id="tworld">{"".join(world)}</g>'
        f'<g id="tmarks">{"".join(marks)}</g>{gt_dot}<circle id="tdot" class="hover-dot" r="5" visibility="hidden"/></g>'
        f'<g id="tlabels"></g>'
        f'<text class="axis-title" x="{VIEW_W - MARGIN_R}" y="{n1(view_h - 3)}" text-anchor="end">x [m]</text>'
        f'<text class="axis-title" x="4" y="{MARGIN_T + 10}">y [m]</text></svg>'
    )
    buttons = ('<div class="zoom-btns" role="group" aria-label="Zoom"><button type="button" data-zoom="in" '
               'aria-label="Zoom in">+</button><button type="button" data-zoom="out" aria-label="Zoom out">'
               '&minus;</button><button type="button" data-zoom="fit">Fit</button></div>')

    path_rows = [
        (f"{s.t - run.t0:.3f}", fmt_val(s.x, 3), fmt_val(s.y, 3), fmt_val(s.speed, 3),
         (state_at(run.states, s.t).state if state_at(run.states, s.t) else ""))
        for s in pts
    ]
    cap = "Path samples" + ("" if len(pts) == len(run.path) else f" (decimated {len(run.path)} -> {len(pts)} points)")
    tables = [
        table_html(cap, ["time (s)", "x (m)", "y (m)", "speed (m/s)", "state"], path_rows),
        table_html("Markers", ["marker", "time (s)", "x (m)", "y (m)", "detail"], table_rows),
    ]
    if gt_pts:
        tables.append(table_html(
            "Ground truth path (sim, map frame)" + ("" if len(gt_pts) == len(gt_full) else
                                                    f" (decimated {len(gt_full)} -> {len(gt_pts)} points)"),
            ["time (s)", "x (m)", "y (m)"],
            [(f"{r[0] - run.t0:.3f}", fmt_val(r[1], 3), fmt_val(r[2], 3)) for r in gt_pts]))
    note = "Map frame, equal aspect, meters. Wheel to zoom, drag to pan, double-click to fit."
    n_pose = sum(1 for g in goals_xy if g.pos_source == "goal_pose")
    n_plan = sum(1 for g in goals_xy if g.pos_source == "plan")
    if n_pose or n_plan:
        note += (f" Goal positions: {n_pose} from /goal_pose, {n_plan} planned goals "
                 "(last pose of the first /plan after the action goal was accepted).")
    out = (f'<figure class="panel traj" id="panel-trajectory" data-chart="trajectory">'
           f'{panel_head("trajectory", "Top-down path", "m", note)}'
           f'<ul class="legend traj-legend">{"".join(legend)}</ul>'
           f'<div class="traj-wrap">{svg}{buttons}</div>{table_view("trajectory", tables)}</figure>')
    spec = {"proj": proj, "plot": [MARGIN_L, MARGIN_T, plot_w, plot_h], "samples": samples,
            "states": state_names, "vmax": vmax}
    if gt_pts:
        spec["gt"] = [[round(bx(r[1]), 1), round(by(r[2]), 1), round(r[0] - run.t0, 3)] for r in gt_pts]
    return out, spec
