"""Pure SVG/HTML builders for the report: scales, icons, timeline panels.

Everything here returns strings (plus small JSON-able specs the page script
uses for hover). Colors are CSS classes/variables only, so one SVG serves the
light and dark themes. All text that can originate in a bag goes through
``esc``.
"""

from __future__ import annotations

import bisect
import html
import math
from typing import Any, Callable, Final, NamedTuple, Sequence

from .model import (
    StateChange,
    band_segments,
    decimate_minmax,
)

# Shared timeline geometry (user units of every timeline svg: viewBox width W).
W: Final = 960
ML: Final = 58
MR: Final = 96
X0: Final = ML
X1: Final = W - MR
PLOT_H: Final = 96
PAD_T: Final = 8
PAD_B: Final = 8

SLOT_CLASS: Final = {1: "s1", 2: "s2", 3: "s3"}

STATE_STYLE: Final = {
    "NORMAL": ("st-good", "ok"),
    "OBS_DEGRADED": ("st-warn", "degraded"),
    "SUSPECT": ("st-serious", "suspect"),
    "LOST": ("st-crit", "lost"),
    "INITIALIZING": ("st-neutral", "init"),
}
RESULT_STYLE: Final = {
    "SUCCEEDED": ("st-good", "ok"),
    "ABORTED": ("st-crit", "lost"),
    "CANCELED": ("st-warn", "cancel"),
}
EVENT_STYLE: Final = {
    "global_reloc": ("st-good", "reloc", "RELOC ACCEPTED"),
    "lio_restart": ("st-warn", "bolt", "LIO RESTART"),
    "seed": ("st-neutral", "seed", "SEED"),
    "goal": ("st-neutral", "flag", "GOAL"),
    "initialpose": ("st-neutral", "reloc", "INITIAL POSE"),
    "trusted_wrong": ("st-crit", "degraded", "TRUSTED BUT WRONG"),
}

# Icon strokes in a [-1, 1] box; scaled by the radius, drawn with non-scaling stroke.
_ICONS: Final = {
    "ok": "M-0.55 0.05 L-0.15 0.45 L0.6 -0.45",
    "degraded": "M0 -0.6 L0 0.1 M0 0.55 L0 0.56",
    "suspect": "M-0.4 -0.3 Q-0.4 -0.7 0 -0.7 Q0.4 -0.7 0.4 -0.3 Q0.4 0 0 0.12 L0 0.25 M0 0.62 L0 0.63",
    "lost": "M-0.5 -0.5 L0.5 0.5 M0.5 -0.5 L-0.5 0.5",
    "init": "M0 -0.55 L0 0 L0.4 0.25",
    "cancel": "M-0.55 0 L0.55 0",
    "pending": "M-0.3 0 L-0.29 0 M0 0 L0.01 0 M0.3 0 L0.31 0",
    "reloc": "M0 -0.75 L0 -0.35 M0 0.35 L0 0.75 M-0.75 0 L-0.35 0 M0.35 0 L0.75 0 M0 0 L0.01 0",
    "bolt": "M0.25 -0.75 L-0.35 0.1 L0.35 -0.1 L-0.25 0.75",
    "seed": "M0 -0.6 L0.55 0.45 L-0.55 0.45 Z",
    "flag": "M-0.45 0.75 L-0.45 -0.7 L0.55 -0.35 L-0.45 0.05",
}


def esc(value: object) -> str:
    return html.escape(str(value), quote=True)


def n1(v: float) -> str:
    return f"{v:.1f}"


def fmt_val(v: float, digits: int = 3) -> str:
    """Compact human number: fixed decimals, trailing zeros trimmed."""
    if not math.isfinite(v):
        return "n/a"
    text = f"{v:.{digits}f}".rstrip("0").rstrip(".")
    return "0" if text in ("", "-0") else text


def fmt_tick(v: float) -> str:
    v = round(v, 9)
    if abs(v) >= 1000:
        return f"{v / 1000:g}K"
    return f"{v:g}"


def icon(kind: str, cx: float, cy: float, r: float) -> str:
    d = _ICONS.get(kind, _ICONS["pending"])
    return (f'<path class="ic onfill" d="{d}" '
            f'transform="translate({n1(cx)} {n1(cy)}) scale({n1(r)})"/>')


def chip_svg(style: str, kind: str, size: int = 16) -> str:
    """Small filled badge with the status icon (used in legends, tables, tiles)."""
    c = size / 2
    return (f'<svg class="chip-ic {style}" width="{size}" height="{size}" viewBox="0 0 {size} {size}" '
            f'aria-hidden="true"><circle class="fillsh" cx="{c}" cy="{c}" r="{c}"/>'
            f'{icon(kind, c, c, c * 0.52)}</svg>')


def state_style(state: str) -> tuple[str, str]:
    return STATE_STYLE.get(state, ("st-neutral", "pending"))


def event_style(kind: str, text: str) -> tuple[str, str, str]:
    if kind == "state":
        target = text.split("->")[-1].split(":")[0].strip()
        cls, ic = state_style(target)
        return cls, ic, "STATE " + (target or "?")
    if kind == "goal_result":
        word = text.rsplit(" ", 1)[-1]
        cls, ic = RESULT_STYLE.get(word, ("st-neutral", "pending"))
        return cls, ic, "GOAL " + (word if word in RESULT_STYLE else "RESULT")
    return EVENT_STYLE.get(kind, ("st-neutral", "pending", kind.upper() or "EVENT"))


# ---------------------------------------------------------------------------
# scales
# ---------------------------------------------------------------------------

def nice_num(x: float) -> float:
    if x <= 0 or not math.isfinite(x):
        return 1.0
    e = math.floor(math.log10(x))
    f = x / 10 ** e
    for cand in (1, 2, 5, 10):
        if f <= cand + 1e-9:
            return cand * 10 ** e
    return 10 ** (e + 1)


def nice_range(lo: float, hi: float, n: int = 4) -> tuple[float, float, list[float]]:
    if not (math.isfinite(lo) and math.isfinite(hi)):
        lo, hi = 0.0, 1.0
    if hi - lo < 1e-12:
        hi = lo + 1.0
    step = nice_num((hi - lo) / n)
    lo2 = math.floor(lo / step + 1e-9) * step
    hi2 = math.ceil(hi / step - 1e-9) * step
    ticks = []
    v = lo2
    while v <= hi2 + step * 1e-6:
        ticks.append(round(v, 9))
        v += step
    return lo2, hi2, ticks


def log_range(lo: float, hi: float) -> tuple[float, float, list[float]]:
    lo = max(lo, 1e-9)
    hi = max(hi, lo)
    e0, e1 = math.floor(math.log10(lo)), math.ceil(math.log10(hi))
    if e1 == e0:
        e1 += 1
    return 10.0 ** e0, 10.0 ** e1, [10.0 ** e for e in range(e0, e1 + 1)]


_TIME_STEPS: Final = (0.1, 0.2, 0.5, 1, 2, 5, 10, 15, 30, 60, 120, 300, 600, 900, 1800, 3600, 7200, 14400)


def time_ticks(span: float) -> tuple[float, list[float]]:
    step = next((s for s in _TIME_STEPS if span / s <= 8), _TIME_STEPS[-1])
    ticks = []
    v = 0.0
    while v <= span + 1e-9:
        ticks.append(v)
        v += step
    return step, ticks


def fmt_rel_time(rel: float, step: float) -> str:
    if step >= 60 or rel >= 600:
        s = int(round(rel))
        h, rem = divmod(s, 3600)
        m, sec = divmod(rem, 60)
        return f"{h}:{m:02d}:{sec:02d}" if h else f"{m}:{sec:02d}"
    return f"{rel:g}" if step >= 1 else f"{rel:.1f}"


class TimeAxis:
    """Shared x mapping of every timeline panel."""

    def __init__(self, t0: float, t1: float) -> None:
        self.t0 = t0
        self.span = (t1 - t0) if t1 > t0 else 1.0
        self.t1 = t0 + self.span
        self.step, self.rel_ticks = time_ticks(self.span)

    def x(self, t: float) -> float:
        return X0 + (t - self.t0) / self.span * (X1 - X0)

    def grid(self, top: float, bottom: float) -> str:
        return "".join(
            f'<line class="grid" x1="{n1(self.x(self.t0 + r))}" x2="{n1(self.x(self.t0 + r))}" '
            f'y1="{n1(top)}" y2="{n1(bottom)}"/>' for r in self.rel_ticks
        )

    def axis_svg(self) -> str:
        parts = [f'<svg class="plot axis-only" viewBox="0 0 {W} 34" aria-hidden="true">']
        parts.append(f'<line class="axis" x1="{X0}" x2="{X1}" y1="1" y2="1"/>')
        for r in self.rel_ticks:
            x = n1(self.x(self.t0 + r))
            parts.append(f'<line class="axis" x1="{x}" x2="{x}" y1="1" y2="5"/>'
                         f'<text class="tick" x="{x}" y="19" text-anchor="middle">'
                         f'{esc(fmt_rel_time(r, self.step))}</text>')
        parts.append(f'<text class="axis-title" x="{X1}" y="32" text-anchor="end">'
                     'seconds since start</text></svg>')
        return "".join(parts)


# ---------------------------------------------------------------------------
# table view + panel chrome
# ---------------------------------------------------------------------------

def table_html(caption: str, headers: Sequence[str], rows: Sequence[Sequence[object]]) -> str:
    if not rows:
        return f'<p class="empty small">{esc(caption)}: no rows.</p>'
    head = "".join(f'<th scope="col">{esc(h)}</th>' for h in headers)
    body = "".join("<tr>" + "".join(f"<td>{esc(c)}</td>" for c in row) + "</tr>" for row in rows)
    return (f'<table><caption>{esc(caption)}</caption><thead><tr>{head}</tr></thead>'
            f'<tbody>{body}</tbody></table>')


def table_view(chart_id: str, tables: Sequence[str]) -> str:
    return (f'<details class="table-view" data-chart="{esc(chart_id)}"><summary>Table view</summary>'
            f'<div class="tv-scroll">{"".join(tables)}</div></details>')


def legend_html(items: Sequence[tuple[str, str]]) -> str:
    """items: (svg key markup, name). Present for >= 2 series."""
    if len(items) < 2:
        return ""
    lis = "".join(f'<li><svg class="key" width="22" height="12" viewBox="0 0 22 12" aria-hidden="true">'
                  f'{key}</svg><span>{esc(name)}</span></li>' for key, name in items)
    return f'<ul class="legend">{lis}</ul>'


def line_key(slot: int) -> str:
    return f'<line class="ln {SLOT_CLASS[slot]}" x1="2" x2="20" y1="6" y2="6"/>'


def panel_head(pid: str, title: str, unit: str, note: str = "") -> str:
    unit_html = f' <span class="unit">{esc(unit)}</span>' if unit else ""
    note_html = f'<p class="note">{esc(note)}</p>' if note else ""
    return (f'<div class="ph"><h3 id="h-{esc(pid)}">{esc(title)}{unit_html}</h3>'
            f'<span class="readout" data-readout="{esc(pid)}"></span></div>{note_html}')


def empty_panel(pid: str, title: str, why: str) -> str:
    return (f'<figure class="panel empty-panel" id="panel-{esc(pid)}" data-chart="{esc(pid)}">'
            f'{panel_head(pid, title, "")}'
            f'<p class="empty"><span class="empty-ic" aria-hidden="true"></span>No data. {esc(why)}</p>'
            f'{table_view(pid, [table_html(title, ["time (s)", "value"], [])])}</figure>')


def _rel(t: float, t0: float) -> str:
    return f"{t - t0:.3f}"


# ---------------------------------------------------------------------------
# panels
# ---------------------------------------------------------------------------

def _median_dt(points: Sequence[tuple]) -> float:
    if len(points) < 2:
        return 1.0
    dts = sorted(b[0] - a[0] for a, b in zip(points, points[1:]) if b[0] > a[0])
    return dts[len(dts) // 2] if dts else 1.0


def line_panel(
    pid: str,
    title: str,
    unit: str,
    series: Sequence[dict[str, Any]],
    axis: TimeAxis,
    max_points: int,
    *,
    include_zero: bool = True,
    digits: int = 3,
    note: str = "",
    empty_why: str = "",
) -> tuple[str, dict[str, Any] | None]:
    """series: dicts with name, slot (1..3), segments (list of point lists)."""
    prepared = []
    all_vals: list[float] = []
    for s in series:
        segs = [seg for seg in s["segments"] if seg]
        if not segs:
            continue
        raw_n = sum(len(seg) for seg in segs)
        dec = [decimate_minmax(seg, max(4, max_points // max(1, len(segs)))) for seg in segs]
        flat_raw = [p for seg in segs for p in seg]
        prepared.append({
            "name": s["name"], "slot": s["slot"], "segs": dec, "raw_n": raw_n,
            "tol": min(10.0, max(0.5, 5 * _median_dt(flat_raw))),
        })
        all_vals.extend(p[1] for seg in segs for p in seg)
    if not prepared:
        return empty_panel(pid, title, empty_why), None

    lo, hi = min(all_vals), max(all_vals)
    if include_zero:
        lo, hi = min(lo, 0.0), max(hi, 0.0)
    ylo, yhi, yticks = nice_range(lo, hi)
    top, ph = PAD_T, PLOT_H
    bottom = top + ph

    def ypx(v: float) -> float:
        return top + (1 - (v - ylo) / (yhi - ylo)) * ph

    parts = [f'<svg class="plot" viewBox="0 0 {W} {bottom + PAD_B}" data-panel="{esc(pid)}" '
             f'role="img" aria-labelledby="h-{esc(pid)}" tabindex="0">']
    parts.append(axis.grid(top, bottom))
    for tv in yticks:
        y = n1(ypx(tv))
        parts.append(f'<line class="grid" x1="{X0}" x2="{X1}" y1="{y}" y2="{y}"/>'
                     f'<text class="tick" x="{X0 - 8}" y="{n1(ypx(tv) + 4)}" text-anchor="end">'
                     f'{esc(fmt_tick(tv))}</text>')
    parts.append(f'<line class="axis" x1="{X0}" x2="{X1}" y1="{bottom}" y2="{bottom}"/>')
    ends = []
    spec_series = []
    tables = []
    for s in prepared:
        cls = SLOT_CLASS[s["slot"]]
        d_parts = []
        for seg in s["segs"]:
            if len(seg) == 1:
                x, y = axis.x(seg[0][0]), ypx(seg[0][1])
                d_parts.append(f"M{n1(x)} {n1(y)}h0.01")
            else:
                d_parts.append("M" + "L".join(f"{n1(axis.x(t))} {n1(ypx(v))}" for t, v in seg))
        parts.append(f'<path class="ln {cls}" d="{"".join(d_parts)}"/>')
        last = s["segs"][-1][-1]
        ends.append((s, axis.x(last[0]), ypx(last[1])))
        flat = [[round(t - axis.t0, 3), round(v, 5)] for seg in s["segs"] for t, v in seg]
        spec_series.append({"name": s["name"], "slot": s["slot"], "pts": flat, "tol": round(s["tol"], 2)})
        rows = [(_rel(t, axis.t0), fmt_val(v, digits + 2)) for seg in s["segs"] for t, v in seg]
        shown = sum(len(seg) for seg in s["segs"])
        cap = f'{title} - {s["name"]}' + ("" if shown == s["raw_n"] else
                                          f" (decimated {s['raw_n']} -> {shown} points)")
        tables.append(table_html(cap, ["time (s)", f"value ({unit})" if unit else "value"], rows))
    label_ok = len(ends) >= 2 and all(
        abs(a[2] - b[2]) >= 14 for i, a in enumerate(ends) for b in ends[i + 1:]
    ) and all(len(s["name"]) * 6.4 + 24 <= MR - 4 for s, _, _ in ends)
    for s, x, y in ends:
        parts.append(f'<circle class="dot {SLOT_CLASS[s["slot"]]}" cx="{n1(x)}" cy="{n1(y)}" r="4"/>')
        if label_ok:
            parts.append(f'<line class="ln {SLOT_CLASS[s["slot"]]}" x1="{X1 + 10}" x2="{X1 + 20}" '
                         f'y1="{n1(y)}" y2="{n1(y)}"/>'
                         f'<text class="dlabel" x="{X1 + 24}" y="{n1(y + 4)}">{esc(s["name"])}</text>')
    parts.append(f'<line class="xh" y1="{top}" y2="{bottom}" x1="0" x2="0" visibility="hidden"/></svg>')
    legend = legend_html([(line_key(s["slot"]), s["name"]) for s in prepared])
    html_out = (f'<figure class="panel" id="panel-{esc(pid)}" data-chart="{esc(pid)}">'
                f'{panel_head(pid, title, unit, note)}{legend}{"".join(parts)}'
                f'{table_view(pid, tables)}</figure>')
    spec = {"id": pid, "kind": "line", "unit": unit, "digits": digits,
            "y": {"lo": ylo, "hi": yhi, "top": top, "ph": ph, "log": False}, "series": spec_series}
    return html_out, spec


def marks_panel(
    pid: str,
    title: str,
    unit: str,
    accepted: Sequence[tuple[float, float, str]],
    rejected: Sequence[tuple[float, float, str]],
    axis: TimeAxis,
    max_points: int,
    *,
    note: str = "",
    empty_why: str = "",
) -> tuple[str, dict[str, Any] | None]:
    """Registration mean_error markers on a log scale: accepted circle, rejected cross."""
    if not accepted and not rejected:
        return empty_panel(pid, title, empty_why), None
    shown = []
    for rows in (accepted, rejected):
        rows = list(rows)
        if len(rows) > max_points:
            step = len(rows) / max_points
            rows = [rows[int(i * step)] for i in range(max_points)]
        shown.append(rows)
    acc, rej = shown
    vals = [max(v, 1e-6) for _, v, _ in list(accepted) + list(rejected)]
    ylo, yhi, yticks = log_range(min(vals), max(vals))
    top, ph = PAD_T, PLOT_H
    bottom = top + ph

    def ypx(v: float) -> float:
        v = max(v, 1e-6)
        return top + (1 - (math.log10(v) - math.log10(ylo)) / (math.log10(yhi) - math.log10(ylo))) * ph

    parts = [f'<svg class="plot" viewBox="0 0 {W} {bottom + PAD_B}" data-panel="{esc(pid)}" '
             f'role="img" aria-labelledby="h-{esc(pid)}" tabindex="0">', axis.grid(top, bottom)]
    for tv in yticks:
        y = ypx(tv)
        parts.append(f'<line class="grid" x1="{X0}" x2="{X1}" y1="{n1(y)}" y2="{n1(y)}"/>'
                     f'<text class="tick" x="{X0 - 8}" y="{n1(y + 4)}" text-anchor="end">{esc(f"{tv:g}")}</text>')
    parts.append(f'<line class="axis" x1="{X0}" x2="{X1}" y1="{bottom}" y2="{bottom}"/>')
    for t, v, _ in rej:
        x, y = axis.x(t), ypx(v)
        parts.append(f'<path class="mk-x s2" d="M{n1(x - 4)} {n1(y - 4)}L{n1(x + 4)} {n1(y + 4)}'
                     f'M{n1(x + 4)} {n1(y - 4)}L{n1(x - 4)} {n1(y + 4)}"/>')
    for t, v, _ in acc:
        parts.append(f'<circle class="dot s1" cx="{n1(axis.x(t))}" cy="{n1(ypx(v))}" r="4"/>')
    parts.append(f'<line class="xh" y1="{top}" y2="{bottom}" x1="0" x2="0" visibility="hidden"/></svg>')
    key_acc = '<circle class="dot s1" cx="11" cy="6" r="4"/>'
    key_rej = '<path class="mk-x s2" d="M7 2L15 10M15 2L7 10"/>'
    legend = legend_html([(key_acc, "accepted"), (key_rej, "rejected")])
    # the hover spec holds the plotted (decimated) marks only
    pts = sorted([[round(t - axis.t0, 3), round(v, 6), 1, st] for t, v, st in acc] +
                 [[round(t - axis.t0, 3), round(v, 6), 0, st] for t, v, st in rej])
    tables = []
    for name, rows, full in (("accepted", acc, accepted), ("rejected", rej, rejected)):
        cap = f"{title} - {name}" + ("" if len(rows) == len(full) else
                                     f" (decimated {len(full)} -> {len(rows)} points)")
        tables.append(table_html(cap, ["time (s)", "mean_error (m)", "state"],
                                 [(_rel(t, axis.t0), fmt_val(v, 5), st) for t, v, st in rows]))
    html_out = (f'<figure class="panel" id="panel-{esc(pid)}" data-chart="{esc(pid)}">'
                f'{panel_head(pid, title, unit, note)}{legend}{"".join(parts)}'
                f'{table_view(pid, tables)}</figure>')
    spec = {"id": pid, "kind": "marks", "unit": unit,
            "y": {"lo": ylo, "hi": yhi, "top": top, "ph": ph, "log": True}, "pts": pts}
    return html_out, spec


# ---------------------------------------------------------------------------
# error vs simulator ground truth
# ---------------------------------------------------------------------------

ERR_REFS: Final = (0.3, 0.5)  # metres: reference lines (0.5 = the "wrong" threshold of the tile)
STRIP_H: Final = 16
STRIP_GAP: Final = 8


def wrong_spans(
    errors: Sequence[tuple[float, float, float]],
    trusted: Sequence[tuple[float, bool]],
    threshold: float,
    t_end: float,
) -> list[tuple[float, float]]:
    """Time ranges where pose_trusted is true while the position error exceeds ``threshold``."""
    if not errors or not trusted:
        return []
    times = [r[0] for r in trusted]
    spans: list[list[float]] = []
    for i, (t, err, _yaw) in enumerate(errors):
        j = bisect.bisect_right(times, t) - 1
        bad = err > threshold and j >= 0 and trusted[j][1]
        end = errors[i + 1][0] if i + 1 < len(errors) else min(t_end, t + 0.1)
        if not bad:
            continue
        if spans and t - spans[-1][1] <= 0.5:  # bridge sampling gaps up to the interpolation limit
            spans[-1][1] = max(end, spans[-1][1])
        else:
            spans.append([t, max(end, t)])
    return [(a, b) for a, b in spans]


def error_panel(
    pid: str,
    title: str,
    errors: Sequence[tuple[float, float, float]],
    trusted: Sequence[tuple[float, bool]],
    axis: TimeAxis,
    max_points: int,
    *,
    wrong_m: float,
    note: str = "",
    empty_why: str = "",
) -> tuple[str, dict[str, Any] | None]:
    """Position error (m) of the estimate vs simulator truth. One series, no dual axis.

    Drawn on top of the plot: 0.3 m / 0.5 m reference lines and red shading wherever
    pose_trusted is true while the error exceeds ``wrong_m`` ("trusted but wrong", labelled
    with an icon and words). Below it a pose_trusted strip (icon + text per segment).
    """
    if not errors:
        return empty_panel(pid, title, empty_why), None
    pts = [(t, e) for t, e, _ in errors]
    dec = decimate_minmax(pts, max_points)
    ymax = max(max(e for _, e in pts), ERR_REFS[-1] * 1.2)
    ylo, yhi, yticks = nice_range(0.0, ymax)
    top, ph = PAD_T, PLOT_H
    bottom = top + ph
    strip_top = bottom + STRIP_GAP
    height = (strip_top + STRIP_H + PAD_B) if trusted else (bottom + PAD_B)

    def ypx(v: float) -> float:
        return top + (1 - (v - ylo) / (yhi - ylo)) * ph

    spans = wrong_spans(errors, trusted, wrong_m, axis.t1)
    parts = [f'<svg class="plot" viewBox="0 0 {W} {height}" data-panel="{esc(pid)}" '
             f'role="img" aria-labelledby="h-{esc(pid)}" tabindex="0">', axis.grid(top, bottom)]
    for a, b in spans:
        x0, x1 = axis.x(a), axis.x(b)
        parts.append(f'<rect class="wrong-bg" x="{n1(x0)}" y="{top}" width="{n1(max(x1 - x0, 2.0))}" height="{ph}"/>')
    for tv in yticks:
        y = n1(ypx(tv))
        parts.append(f'<line class="grid" x1="{X0}" x2="{X1}" y1="{y}" y2="{y}"/>'
                     f'<text class="tick" x="{X0 - 8}" y="{n1(ypx(tv) + 4)}" text-anchor="end">{esc(fmt_tick(tv))}</text>')
    parts.append(f'<line class="axis" x1="{X0}" x2="{X1}" y1="{bottom}" y2="{bottom}"/>')
    ref_y = [ypx(v) for v in ERR_REFS if v < yhi]
    for y in ref_y:
        parts.append(f'<line class="ref" x1="{X0}" x2="{X1}" y1="{n1(y)}" y2="{n1(y)}"/>')
    shown = [v for v in ERR_REFS if v < yhi]
    if len(shown) == 2 and abs(ypx(shown[0]) - ypx(shown[1])) < 13:  # labels would collide: one joint label
        parts.append(f'<text class="dlabel" x="{X1 + 6}" y="{n1((ypx(shown[0]) + ypx(shown[1])) / 2 + 4)}">'
                     f'{ERR_REFS[0]:g} / {ERR_REFS[1]:g} m</text>')
    else:
        for v in shown:
            parts.append(f'<text class="dlabel" x="{X1 + 6}" y="{n1(ypx(v) + 4)}">{v:g} m</text>')
    if spans:
        sx = axis.x(spans[0][0])
        parts.append(icon("degraded", sx + 10, top + 11, 5).replace("onfill", "ink"))
        if X1 - sx >= 150:  # the words fit to the right of the first span, else to its left, else icon only
            parts.append(f'<text class="dlabel strong" x="{n1(sx + 20)}" y="{n1(top + 15)}">TRUSTED BUT WRONG</text>')
        elif sx - X0 >= 150:
            parts.append(f'<text class="dlabel strong" text-anchor="end" x="{n1(sx - 4)}" y="{n1(top + 15)}">TRUSTED BUT WRONG</text>')
    parts.append(f'<path class="ln s2" d="M{"L".join(f"{n1(axis.x(t))} {n1(ypx(v))}" for t, v in dec)}'
                 f'{"h0.01" if len(dec) == 1 else ""}"/>')
    last = dec[-1]
    parts.append(f'<circle class="dot s2" cx="{n1(axis.x(last[0]))}" cy="{n1(ypx(last[1]))}" r="4"/>')

    band_spec = []
    tables = []
    chips: dict[str, tuple[str, str]] = {}
    if trusted:
        segs = [(a, b, "TRUSTED" if v else "NOT TRUSTED") for a, b, v in band_segments(list(trusted), axis.t1)]
        parts.append(f'<text class="tick" x="{X0 - 8}" y="{n1(strip_top + STRIP_H / 2 + 4)}" text-anchor="end">trusted</text>')
        for a, b, name in segs:
            style, ic = ("st-good", "ok") if name == "TRUSTED" else ("st-crit", "lost")
            chips.setdefault(name, (style, ic))
            x0, x1 = axis.x(a), axis.x(b)
            w = max(x1 - x0, 2.0)
            g = [f'<g class="{style}"><rect class="fillsh seg" x="{n1(x0)}" y="{strip_top}" width="{n1(w)}" '
                 f'height="{STRIP_H}" rx="2"/>']
            if w >= 20:
                g.append(icon(ic, x0 + 10, strip_top + STRIP_H / 2, 5))
            if w >= 22 + 6.6 * len(name) + 6:
                g.append(f'<text class="seg-text onfill" x="{n1(x0 + 20)}" y="{n1(strip_top + STRIP_H / 2 + 4)}">{esc(name)}</text>')
            g.append("</g>")
            parts.append("".join(g))
        band_spec = [{"label": "pose_trusted", "detail": "", "segs": [
            [round(a - axis.t0, 3), round(b - axis.t0, 3), name, ""] for a, b, name in segs]}]
    parts.append(f'<line class="xh" y1="{top}" y2="{height - PAD_B}" x1="0" x2="0" visibility="hidden"/></svg>')

    tl = [t for t, _ in trusted]
    rows = []
    for t, v in dec:
        j = bisect.bisect_right(tl, t) - 1
        rows.append((_rel(t, axis.t0), fmt_val(v, 4), "—" if j < 0 else ("yes" if trusted[j][1] else "no")))
    cap = f"{title}" + ("" if len(dec) == len(pts) else f" (decimated {len(pts)} -> {len(dec)} points)")
    tables.append(table_html(cap, ["time (s)", "position error (m)", "pose_trusted"], rows))
    if spans:
        tables.append(table_html(f"{title} - trusted but error > {wrong_m:g} m", ["start (s)", "end (s)"],
                                 [(_rel(a, axis.t0), _rel(b, axis.t0)) for a, b in spans]))

    legend = [f'<li><svg class="key" width="22" height="12" viewBox="0 0 22 12" aria-hidden="true">{line_key(2)}</svg>'
              '<span>position error</span></li>',
              '<li><svg class="key" width="22" height="12" viewBox="0 0 22 12" aria-hidden="true">'
              '<line class="ref" x1="2" x2="20" y1="6" y2="6"/></svg>'
              f'<span>{ERR_REFS[0]:g} m and {ERR_REFS[1]:g} m reference</span></li>']
    if spans or trusted:
        legend.append(f'<li><svg class="key" width="22" height="12" viewBox="0 0 22 12" aria-hidden="true">'
                      '<rect class="wrong-bg key-bg" x="1" y="0" width="20" height="12"/></svg>'
                      f'{chip_svg("st-crit", "degraded", 14)}<span>trusted but error &gt; {wrong_m:g} m</span></li>')
    legend += [f'<li>{chip_svg(st, ic, 14)}<span>{esc(name)}</span></li>' for name, (st, ic) in chips.items()]
    html_out = (f'<figure class="panel" id="panel-{esc(pid)}" data-chart="{esc(pid)}">'
                f'{panel_head(pid, title, "m", note)}<ul class="legend">{"".join(legend)}</ul>{"".join(parts)}'
                f'{table_view(pid, tables)}</figure>')
    spec = {"id": pid, "kind": "line", "unit": "m", "digits": 3,
            "y": {"lo": ylo, "hi": yhi, "top": top, "ph": ph, "log": False},
            "series": [{"name": "position error", "slot": 2,
                        "pts": [[round(t - axis.t0, 3), round(v, 5)] for t, v in dec],
                        "tol": round(min(10.0, max(0.5, 5 * _median_dt(pts))), 2)}],
            "bands": band_spec}
    return html_out, spec


class BandRow(NamedTuple):
    """One status band: segments are (start, end, name, detail)."""

    label: str
    segs: Sequence[tuple[float, float, str, str]]
    style: Callable[[str], tuple[str, str, str]]  # name -> (css class, icon, legend label)
    detail_label: str = "reason"


def state_row(states: Sequence[StateChange], t_end: float) -> BandRow:
    segs = [(a, b, v.state, v.reason) for a, b, v in _state_segs(states, t_end)]
    return BandRow("state", segs, lambda n: (*state_style(n), n))


def trusted_row(trusted: Sequence[tuple[float, bool]], t_end: float) -> BandRow:
    segs = [(a, b, "TRUSTED" if v else "NOT TRUSTED", "") for a, b, v in band_segments(list(trusted), t_end)]
    return BandRow("trusted", segs, lambda n: (("st-good", "ok", n) if n == "TRUSTED" else ("st-crit", "lost", n)))


def band_panel(
    pid: str,
    title: str,
    rows: Sequence[BandRow],
    axis: TimeAxis,
    *,
    note: str = "",
    empty_why: str = "",
) -> tuple[str, dict[str, Any] | None]:
    """Status bands on the shared time axis (icon + label in every segment, never color alone)."""
    rows = [r for r in rows if r.segs]
    if not rows:
        return empty_panel(pid, title, empty_why), None
    row_h, gap, top = 24, 10, 6
    height = top * 2 + len(rows) * row_h + (len(rows) - 1) * gap
    parts = [f'<svg class="plot band" viewBox="0 0 {W} {height}" data-panel="{esc(pid)}" '
             f'role="img" aria-labelledby="h-{esc(pid)}" tabindex="0">', axis.grid(0, height)]
    spec_rows, tables = [], []
    chips: dict[str, tuple[str, str]] = {}
    for r, row in enumerate(rows):
        y = top + r * (row_h + gap)
        parts.append(f'<text class="tick" x="{X0 - 8}" y="{n1(y + row_h / 2 + 4)}" text-anchor="end">{esc(row.label)}</text>')
        spec_segs = []
        for a, b, name, detail in row.segs:
            style, ic, legend = row.style(name)
            chips.setdefault(legend, (style, ic))
            x0, x1 = axis.x(a), axis.x(b)
            w = max(x1 - x0, 2.0)
            g = [f'<g class="{style}"><rect class="fillsh seg" x="{n1(x0)}" y="{y}" width="{n1(w)}" '
                 f'height="{row_h}" rx="2"/>']
            if w >= 24:
                g.append(icon(ic, x0 + 12, y + row_h / 2, 6))
            if w >= 24 + 6.6 * len(name) + 6:
                g.append(f'<text class="seg-text onfill" x="{n1(x0 + 24)}" y="{n1(y + row_h / 2 + 4)}">{esc(name)}</text>')
            g.append("</g>")
            parts.append("".join(g))
            spec_segs.append([round(a - axis.t0, 3), round(b - axis.t0, 3), name, detail])
        spec_rows.append({"label": row.label, "detail": row.detail_label, "segs": spec_segs})
        tables.append(table_html(
            f"{title} - {row.label}", ["start (s)", "end (s)", row.label, row.detail_label],
            [(_rel(a, axis.t0), _rel(b, axis.t0), name, detail) for a, b, name, detail in row.segs]))
    parts.append(f'<line class="xh" y1="0" y2="{height}" x1="0" x2="0" visibility="hidden"/></svg>')
    legend_items = "".join(f'<li>{chip_svg(st, ic, 14)}<span>{esc(name)}</span></li>' for name, (st, ic) in chips.items())
    html_out = (f'<figure class="panel" id="panel-{esc(pid)}" data-chart="{esc(pid)}">'
                f'{panel_head(pid, title, "", note)}<ul class="legend">{legend_items}</ul>{"".join(parts)}'
                f'{table_view(pid, tables)}</figure>')
    return html_out, {"id": pid, "kind": "band", "rows": spec_rows}


def _state_segs(states: Sequence[StateChange], t_end: float):
    for i, s in enumerate(states):
        end = states[i + 1].t if i + 1 < len(states) else max(t_end, s.t)
        yield (s.t, end, s)
