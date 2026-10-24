"""CSS and JavaScript of the report (static strings; no external requests).

Palette (dataviz reference palette, validated with scripts/validate_palette.js):

  categorical, first three slots (small multiples => --pairs all, series cap 3)
    light  #2a78d6 #eb6834 #1baf7a   surface #fcfcfb
      all-pairs: lightness PASS, chroma PASS, CVD PASS (worst #1baf7a<->#eb6834
      dE 9.2 deutan), normal-vision PASS (worst dE 24.0), contrast WARN
      (#1baf7a 2.74:1 -> relief: direct labels, legend, table view on every chart)
    dark   #3987e5 #d95926 #199e70   surface #1a1a19
      all-pairs: ALL PASS (worst CVD dE 9.4, normal-vision dE 20.9, contrast >= 3:1)
  full eight (adjacent pairs), both modes: ALL CHECKS PASS
    light worst adjacent CVD dE 9.1, normal 19.6; dark CVD 8.4, normal 19.3
  sequential speed ramp: blue, 5 steps (ordinal checks need adjacent dL >= 0.06,
    i.e. every other palette step), run with --ordinal:
    light #86b6ef #5598e7 #2a78d6 #1c5cab #104281 (steps 250/350/450/550/650, low=light)
    dark  #184f95 #256abf #3987e5 #6da7ec #9ec5f4 (steps 600/500/400/300/200, anchor flipped)
    validate_palette.js --ordinal: light ALL CHECKS PASS (monotone L, adjacent dL >= 0.06,
    light end #86b6ef 2.06:1, hue spread 3 deg); dark ALL CHECKS PASS (light end #184f95
    2.15:1, hue spread 3 deg)
  status (fixed, never themed, always icon + label):
    good #0ca30c  warning #fab219  serious #ec835a  critical #d03b3b
  chrome: light grid #e1e0d9 axis #c3c2b7 ink #0b0b0b/#52514e/#898781
          dark  grid #2c2c2a axis #383835 ink #f0efec/#c3c2b7/#898781
"""

from __future__ import annotations

from typing import Final

LIGHT_VARS: Final = """
  color-scheme: light;
  --page:#f9f9f7; --surface:#fcfcfb; --ink:#0b0b0b; --ink2:#52514e; --muted:#898781;
  --grid:#e1e0d9; --axis:#c3c2b7; --border:rgba(11,11,11,.10);
  --s1:#2a78d6; --s2:#eb6834; --s3:#1baf7a;
  --sp0:#86b6ef; --sp1:#5598e7; --sp2:#2a78d6; --sp3:#1c5cab; --sp4:#104281;
  --st-good:#0ca30c; --st-warn:#fab219; --st-serious:#ec835a; --st-crit:#d03b3b;
  --neutral-fill:#c3c2b7; --neutral-on:#0b0b0b;
"""
DARK_VARS: Final = """
  color-scheme: dark;
  --page:#0d0d0d; --surface:#1a1a19; --ink:#f0efec; --ink2:#c3c2b7; --muted:#898781;
  --grid:#2c2c2a; --axis:#383835; --border:rgba(255,255,255,.10);
  --s1:#3987e5; --s2:#d95926; --s3:#199e70;
  --sp0:#184f95; --sp1:#256abf; --sp2:#3987e5; --sp3:#6da7ec; --sp4:#9ec5f4;
  --st-good:#0ca30c; --st-warn:#fab219; --st-serious:#ec835a; --st-crit:#d03b3b;
  --neutral-fill:#4a4945; --neutral-on:#f0efec;
"""

_BODY_CSS: Final = """
*{box-sizing:border-box}
html{background:var(--page)}
body{margin:0;background:var(--page);color:var(--ink);font:14px/1.45 system-ui,-apple-system,"Segoe UI",sans-serif}
main,header.top,footer{max-width:1040px;margin:0 auto;padding:0 16px}
header.top{padding-top:20px;padding-bottom:4px;display:flex;justify-content:space-between;gap:16px;align-items:flex-start}
h1{font-size:22px;margin:0 0 4px;font-weight:600}
h2{font-size:17px;margin:28px 0 10px;font-weight:600}
h3{font-size:14px;margin:0;font-weight:600}
.meta{color:var(--ink2);font-size:13px;margin:0}
.meta code{font-family:ui-monospace,SFMono-Regular,Menlo,monospace;font-size:12px;word-break:break-all}
button{font:inherit;color:var(--ink);background:var(--surface);border:1px solid var(--axis);border-radius:6px;padding:3px 10px;cursor:pointer}
button:hover{background:var(--grid)}
button:focus-visible,summary:focus-visible,.plot:focus-visible,.mk:focus-visible .hit{outline:2px solid var(--ink);outline-offset:2px}
.tiles{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:8px}
.tile{background:var(--surface);border:1px solid var(--border);border-radius:8px;padding:10px 12px}
.tile .lab{color:var(--ink2);font-size:12px;display:flex;align-items:center;gap:6px}
.tile .val{font-size:24px;font-weight:600;margin-top:2px}
.tile .val small{font-size:12px;font-weight:400;color:var(--ink2)}
.tile .sub{color:var(--ink2);font-size:11px}
.panel{background:var(--surface);border:1px solid var(--border);border-radius:8px;padding:10px 14px 6px;margin:0 0 10px}
.ph{display:flex;justify-content:space-between;align-items:baseline;gap:12px;flex-wrap:wrap}
.unit{color:var(--ink2);font-weight:400}
.note{color:var(--ink2);font-size:12px;margin:2px 0 0}
.readout{color:var(--ink2);font-size:12px;font-variant-numeric:tabular-nums;min-height:1.4em}
.legend{display:flex;flex-wrap:wrap;gap:4px 16px;list-style:none;margin:6px 0 2px;padding:0;font-size:12px;color:var(--ink)}
.legend li{display:flex;align-items:center;gap:6px}
.legend .note{margin:0}
.plot{width:100%;height:auto;display:block;touch-action:pan-y}
.grid{stroke:var(--grid);stroke-width:1;fill:none}
.axis{stroke:var(--axis);stroke-width:1}
.tick{fill:var(--muted);font-size:11px;font-variant-numeric:tabular-nums}
.axis-title{fill:var(--muted);font-size:11px}
.dlabel{fill:var(--ink2);font-size:12px}
.ln{fill:none;stroke-width:2;stroke-linejoin:round;stroke-linecap:round}
.ln.s1{stroke:var(--s1)} .ln.s2{stroke:var(--s2)} .ln.s3{stroke:var(--s3)}
.dot{stroke:var(--surface);stroke-width:2}
.dot.s1{fill:var(--s1)} .dot.s2{fill:var(--s2)} .dot.s3{fill:var(--s3)}
.mk-x{fill:none;stroke-width:2;stroke-linecap:round}
.mk-x.s2{stroke:var(--s2)}
.xh{stroke:var(--ink2);stroke-width:1;pointer-events:none}
.cur-dot{stroke:var(--surface);stroke-width:2;pointer-events:none}
.cur-dot.s1{fill:var(--s1)} .cur-dot.s2{fill:var(--s2)} .cur-dot.s3{fill:var(--s3)}
.cur-ring{fill:none;stroke:var(--ink);stroke-width:1.5;pointer-events:none}
.st-good{--fill:var(--st-good);--on:#fff}
.st-warn{--fill:var(--st-warn);--on:#0b0b0b}
.st-serious{--fill:var(--st-serious);--on:#fff}
.st-crit{--fill:var(--st-crit);--on:#fff}
.st-neutral{--fill:var(--neutral-fill);--on:var(--neutral-on)}
.fillsh{fill:var(--fill)}
.seg{stroke:var(--surface);stroke-width:2}
.ring{stroke:var(--surface);stroke-width:2}
.ic{fill:none;stroke-width:1.8;stroke-linecap:round;stroke-linejoin:round;vector-effect:non-scaling-stroke}
.ic.onfill{stroke:var(--on)}
.ic.ink{stroke:var(--ink)}
text.onfill{fill:var(--on);stroke:none}
.seg-text{font-size:11px;font-weight:600}
.chip-ic{flex:none;display:inline-block;vertical-align:middle}
.tk{display:inline-block;width:12px;height:2px;vertical-align:middle;margin-right:6px}
.tk.s1{background:var(--s1)} .tk.s2{background:var(--s2)} .tk.s3{background:var(--s3)}
.traj-wrap{position:relative}
.traj-svg{width:100%;height:auto;display:block;cursor:grab;touch-action:none;user-select:none}
.traj-svg:active{cursor:grabbing}
.plot-bg{fill:var(--surface);stroke:var(--grid)}
.bg{image-rendering:pixelated}
.pth{fill:none;stroke-width:2;stroke-linecap:round;stroke-linejoin:round;vector-effect:non-scaling-stroke}
.pth.sp0{stroke:var(--sp0)} .pth.sp1{stroke:var(--sp1)} .pth.sp2{stroke:var(--sp2)} .pth.sp3{stroke:var(--sp3)}
.pth.sp4{stroke:var(--sp4)}
.plan{fill:none;stroke:var(--muted);stroke-width:1.5;vector-effect:non-scaling-stroke;opacity:.85}
.mk{cursor:pointer;outline:none}
.mk .hit{fill:transparent}
.mk:hover .fillsh,.mk:focus .fillsh{filter:brightness(1.12)}
.mk-start{fill:var(--surface);stroke:var(--ink);stroke-width:2.5}
.mk-end{fill:var(--ink);stroke:var(--surface);stroke-width:2}
.mk-label{fill:var(--ink2);font-size:11px;paint-order:stroke;stroke:var(--surface);stroke-width:3px;stroke-linejoin:round;pointer-events:none}
.goal-num{font-size:11px;font-weight:600}
.badge-bg{fill:var(--surface);stroke:var(--ink);stroke-width:1}
.hover-dot{fill:var(--ink);stroke:var(--surface);stroke-width:2;pointer-events:none}
.hover-dot.gt{fill:var(--s2)}
.gt-path{fill:none;stroke:var(--s2);stroke-width:2.2;stroke-dasharray:7 4;stroke-linejoin:round;vector-effect:non-scaling-stroke}
.mk-gt-end{fill:var(--s2);stroke:var(--surface);stroke-width:2}
.ref{stroke:var(--muted);stroke-width:1;stroke-dasharray:4 3;fill:none}
.wrong-bg{fill:var(--st-crit);opacity:.16}
.key-bg{opacity:.4}
.dlabel.strong{font-weight:600;fill:var(--ink)}
.zoom-btns{position:absolute;right:14px;top:14px;display:flex;gap:4px}
.cbar{gap:8px}
.cb-ramp{display:inline-flex;gap:2px}
.sw{width:22px;height:10px;display:inline-block}
.sw.sp0{background:var(--sp0)} .sw.sp1{background:var(--sp1)} .sw.sp2{background:var(--sp2)} .sw.sp3{background:var(--sp3)}
.sw.sp4{background:var(--sp4)}
.cb-lab{color:var(--ink2)}
.cb-title{color:var(--ink)}
.axis-sticky{position:sticky;bottom:0;background:var(--page);border-top:1px solid var(--grid);z-index:5;padding:0 14px}
.empty{color:var(--ink2);font-size:13px;margin:8px 0;display:flex;align-items:center;gap:8px}
.empty.small{font-size:12px}
.empty-ic{width:10px;height:10px;border:2px solid var(--muted);border-radius:50%;display:inline-block;flex:none}
details.table-view{margin-top:4px}
details.table-view summary{cursor:pointer;color:var(--ink2);font-size:12px;padding:6px 0;width:max-content}
.tv-scroll{max-height:320px;overflow:auto;margin-bottom:8px}
table{border-collapse:collapse;width:100%;font-size:12px}
caption{text-align:left;color:var(--ink2);padding:4px 0}
th,td{padding:3px 8px;text-align:left;border-bottom:1px solid var(--grid);vertical-align:top}
td{font-variant-numeric:tabular-nums}
thead th{position:sticky;top:0;background:var(--surface);color:var(--ink2);font-weight:600}
td.txt{word-break:break-word;white-space:pre-wrap;font-variant-numeric:normal}
.kind{display:flex;align-items:center;gap:6px;white-space:nowrap}
.ev-wrap{background:var(--surface);border:1px solid var(--border);border-radius:8px;padding:6px 10px;max-height:560px;overflow:auto}
footer{padding-top:8px;padding-bottom:40px;color:var(--ink2);font-size:12px}
footer h2{font-size:14px}
footer ul{margin:4px 0 12px;padding-left:18px}
footer li.missing{color:var(--ink2)}
#tip{position:fixed;z-index:20;pointer-events:none;background:var(--surface);color:var(--ink);border:1px solid var(--axis);border-radius:6px;padding:6px 9px;font-size:12px;box-shadow:0 2px 10px rgba(0,0,0,.18);max-width:340px}
#tip[hidden]{display:none}
#tip .tt{font-weight:600;margin-bottom:3px;word-break:break-word}
#tip .tr{display:flex;gap:10px;justify-content:space-between;align-items:baseline}
#tip .tv{font-weight:600;font-variant-numeric:tabular-nums;word-break:break-word}
#tip .tl{color:var(--ink2)}
@media (max-width:700px){header.top{flex-direction:column}.tile .val{font-size:20px}.panel{overflow-x:auto}.plot,.traj-svg{min-width:640px}}
@media print{.zoom-btns,#theme-toggle{display:none}details.table-view[open]{break-inside:auto}}
"""


def build_css() -> str:
    return (
        ":root{" + LIGHT_VARS + "}\n"
        "@media (prefers-color-scheme: dark){:root:where(:not([data-theme=\"light\"])){" + DARK_VARS + "}}\n"
        ":root[data-theme=\"dark\"]{" + DARK_VARS + "}\n"
        ":root[data-theme=\"light\"]{" + LIGHT_VARS + "}\n"
        + _BODY_CSS
    )


JS: Final = r"""
(function () {
'use strict';
var D = JSON.parse(document.getElementById('viz-data').textContent);
var NS = 'http:' + '//www.w3.org/2000/svg'; /* SVG namespace id, not a request */
var tipEl = document.getElementById('tip');

function mk(tag, cls, text) {
  var e = document.createElement(tag);
  if (cls) e.className = cls;
  if (text !== undefined) e.textContent = text;
  return e;
}
function fmt(v, d) {
  if (v === null || v === undefined || !isFinite(v)) return '—';
  var s = v.toFixed(d === undefined ? 3 : d);
  return s.indexOf('.') >= 0 ? s.replace(/0+$/, '').replace(/\.$/, '') : s;
}
function showTip(title, rows, cx, cy) {
  tipEl.textContent = '';
  tipEl.appendChild(mk('div', 'tt', title));
  rows.forEach(function (r) {
    var row = mk('div', 'tr');
    var val = mk('span', 'tv');
    if (r.slot) { val.appendChild(mk('span', 'tk s' + r.slot)); }
    val.appendChild(document.createTextNode(r.v));
    row.appendChild(val);
    row.appendChild(mk('span', 'tl', r.k));
    tipEl.appendChild(row);
  });
  tipEl.hidden = false;
  var w = tipEl.offsetWidth, h = tipEl.offsetHeight;
  var x = cx + 14, y = cy + 14;
  if (x + w > window.innerWidth - 4) x = Math.max(4, cx - w - 14);
  if (y + h > window.innerHeight - 4) y = Math.max(4, cy - h - 14);
  tipEl.style.left = x + 'px';
  tipEl.style.top = y + 'px';
}
function hideTip() { tipEl.hidden = true; }

/* theme: auto (OS) / light / dark */
var tb = document.getElementById('theme-toggle');
if (tb) {
  var modes = ['auto', 'light', 'dark'], cur = 0;
  tb.addEventListener('click', function () {
    cur = (cur + 1) % 3;
    if (modes[cur] === 'auto') document.documentElement.removeAttribute('data-theme');
    else document.documentElement.setAttribute('data-theme', modes[cur]);
    tb.textContent = 'Theme: ' + modes[cur];
  });
}

/* ---------- timelines: one time axis, linked crosshair ---------- */
var TL = D.tl, cursorT = null;
var panels = (TL && TL.panels) || [];
panels.forEach(function (p) {
  p.svg = document.querySelector('svg[data-panel="' + p.id + '"]');
  p.xh = p.svg.querySelector('.xh');
  p.ro = document.querySelector('[data-readout="' + p.id + '"]');
  p.marks = [];
});
function xOfT(t) { return TL.x0 + t / TL.span * (TL.x1 - TL.x0); }
function tOfX(u) { return (u - TL.x0) / (TL.x1 - TL.x0) * TL.span; }
function yOf(p, v) {
  var y = p.y, f;
  if (y.log) f = (Math.log(Math.max(v, 1e-6)) - Math.log(y.lo)) / (Math.log(y.hi) - Math.log(y.lo));
  else f = (v - y.lo) / (y.hi - y.lo);
  return y.top + (1 - f) * y.ph;
}
function nearest(pts, t) {
  var lo = 0, hi = pts.length - 1;
  if (hi < 0) return -1;
  while (hi - lo > 1) { var m = (lo + hi) >> 1; if (pts[m][0] < t) lo = m; else hi = m; }
  return Math.abs(pts[lo][0] - t) <= Math.abs(pts[hi][0] - t) ? lo : hi;
}
function markNode(p, key, cls, r) {
  if (!p.marks[key]) {
    var c = document.createElementNS(NS, 'circle');
    c.setAttribute('class', cls); c.setAttribute('r', r); c.setAttribute('visibility', 'hidden');
    p.svg.appendChild(c); p.marks[key] = c;
  }
  return p.marks[key];
}
function panelRows(p, t) {
  var rows = [], text = [];
  if (p.kind === 'line') {
    p.series.forEach(function (s, i) {
      var j = nearest(s.pts, t), node = markNode(p, i, 'cur-dot s' + s.slot, 4);
      if (j >= 0 && Math.abs(s.pts[j][0] - t) <= s.tol) {
        var v = s.pts[j][1];
        rows.push({k: s.name + (p.unit ? ' (' + p.unit + ')' : ''), v: fmt(v, p.digits), slot: s.slot});
        text.push(s.name + ' ' + fmt(v, p.digits));
        node.setAttribute('cx', xOfT(s.pts[j][0])); node.setAttribute('cy', yOf(p, v));
        node.setAttribute('visibility', 'visible');
      } else {
        rows.push({k: s.name, v: '—'}); node.setAttribute('visibility', 'hidden');
      }
    });
    (p.bands || []).forEach(function (b) {
      var hit = null;
      b.segs.forEach(function (sg) { if (t >= sg[0] && t <= sg[1] && !hit) hit = sg; });
      rows.push({k: b.label, v: hit ? hit[2] : '—'});
    });
    return {rows: rows, text: text.join(' · ') + (text.length && p.unit ? ' ' + p.unit : '')};
  }
  if (p.kind === 'marks') {
    var j = nearest(p.pts, t), node = markNode(p, 0, 'cur-ring', 8);
    if (j >= 0 && Math.abs(p.pts[j][0] - t) <= TL.span * 0.02) {
      var m = p.pts[j];
      rows.push({k: 'mean_error (m)', v: fmt(m[1], 5)});
      rows.push({k: 'result', v: m[2] ? 'accepted' : 'rejected'});
      rows.push({k: 'state', v: m[3] || '—'});
      rows.push({k: 'at', v: fmt(m[0], 2) + ' s'});
      text.push((m[2] ? 'accepted ' : 'rejected ') + fmt(m[1], 5) + ' m');
      node.setAttribute('cx', xOfT(m[0])); node.setAttribute('cy', yOf(p, m[1]));
      node.setAttribute('visibility', 'visible');
    } else { rows.push({k: 'registration', v: '—'}); node.setAttribute('visibility', 'hidden'); }
    return {rows: rows, text: text.join('')};
  }
  p.rows.forEach(function (r) {
    var hit = null;
    r.segs.forEach(function (sg) { if (t >= sg[0] && t <= sg[1] && !hit) hit = sg; });
    rows.push({k: r.label, v: hit ? hit[2] : '—'});
    if (hit && hit[3]) rows.push({k: r.detail || 'reason', v: hit[3]});
    text.push(r.label + ' ' + (hit ? hit[2] : '—'));
  });
  return {rows: rows, text: text.join(' · ')};
}
function clearCursor() {
  cursorT = null;
  panels.forEach(function (p) {
    p.xh.setAttribute('visibility', 'hidden');
    if (p.ro) p.ro.textContent = '';
    Object.keys(p.marks).forEach(function (k) { p.marks[k].setAttribute('visibility', 'hidden'); });
  });
  hideTip();
  var d = document.getElementById('tdot'); if (d) d.setAttribute('visibility', 'hidden');
  var d2 = document.getElementById('tdot2'); if (d2) d2.setAttribute('visibility', 'hidden');
}
function setCursor(t, source, cx, cy) {
  t = Math.max(0, Math.min(TL.span, t)); cursorT = t;
  var x = xOfT(t);
  panels.forEach(function (p) {
    p.xh.setAttribute('x1', x); p.xh.setAttribute('x2', x); p.xh.setAttribute('visibility', 'visible');
    var r = panelRows(p, t);
    if (p.ro) p.ro.textContent = r.text;
    if (p.id === source) showTip('t = ' + fmt(t, 2) + ' s', r.rows, cx, cy);
  });
  if (source !== 'traj') trajAt(t);
}
panels.forEach(function (p) {
  function move(e) {
    var r = p.svg.getBoundingClientRect();
    var u = (e.clientX - r.left) / r.width * TL.vbw;
    if (u < TL.x0 - 4 || u > TL.x1 + 4) { clearCursor(); return; }
    setCursor(tOfX(u), p.id, e.clientX, e.clientY);
  }
  p.svg.addEventListener('pointermove', move);
  p.svg.addEventListener('pointerleave', clearCursor);
  p.svg.addEventListener('blur', clearCursor);
  p.svg.addEventListener('focus', function () {
    var r = p.svg.getBoundingClientRect();
    setCursor(cursorT === null ? 0 : cursorT, p.id, r.left + r.width / 2, r.top);
  });
  p.svg.addEventListener('keydown', function (e) {
    var step = TL.span / 200 * (e.shiftKey ? 10 : 1), t = cursorT === null ? 0 : cursorT;
    if (e.key === 'ArrowRight') t += step; else if (e.key === 'ArrowLeft') t -= step;
    else if (e.key === 'Home') t = 0; else if (e.key === 'End') t = TL.span; else return;
    e.preventDefault();
    var r = p.svg.getBoundingClientRect();
    setCursor(t, p.id, r.left + r.width * (xOfT(Math.max(0, Math.min(TL.span, t))) / TL.vbw), r.top);
  });
});

/* ---------- trajectory ---------- */
var T = D.traj, view = {k: 1, tx: 0, ty: 0};
var tsvg = document.getElementById('traj');
var tworld, tmarks = [], tgrid, tlabels, tdot, tdot2, P, VB;
function gtDotAt(t) {
  if (!tdot2) return;
  var g = T.gt || [], lo = 0, hi = g.length - 1;
  if (hi < 1) { tdot2.setAttribute('visibility', 'hidden'); return; }
  while (hi - lo > 1) { var m = (lo + hi) >> 1; if (g[m][2] < t) lo = m; else hi = m; }
  var i = Math.abs(g[lo][2] - t) <= Math.abs(g[hi][2] - t) ? lo : hi;
  if (Math.abs(g[i][2] - t) > Math.max(5, TL ? TL.span * 0.05 : 5)) { tdot2.setAttribute('visibility', 'hidden'); return; }
  tdot2.setAttribute('cx', g[i][0] * view.k + view.tx);
  tdot2.setAttribute('cy', g[i][1] * view.k + view.ty);
  tdot2.setAttribute('visibility', 'visible');
}
function trajAt(t) {
  if (!T || !tdot || !T.samples.length) return;
  gtDotAt(t);
  var s = T.samples, lo = 0, hi = s.length - 1;
  while (hi - lo > 1) { var m = (lo + hi) >> 1; if (s[m][2] < t) lo = m; else hi = m; }
  var i = Math.abs(s[lo][2] - t) <= Math.abs(s[hi][2] - t) ? lo : hi;
  if (Math.abs(s[i][2] - t) > Math.max(5, TL ? TL.span * 0.05 : 5)) { tdot.setAttribute('visibility', 'hidden'); return; }
  tdot.setAttribute('cx', s[i][0] * view.k + view.tx);
  tdot.setAttribute('cy', s[i][1] * view.k + view.ty);
  tdot.setAttribute('visibility', 'visible');
}
if (T && tsvg) {
  tworld = document.getElementById('tworld'); tgrid = document.getElementById('tgrid');
  tlabels = document.getElementById('tlabels'); tdot = document.getElementById('tdot');
  tdot2 = document.getElementById('tdot2');
  tmarks = [].slice.call(tsvg.querySelectorAll('#tmarks .mk'));
  P = T.plot; VB = tsvg.viewBox.baseVal;
  var mkSvg = function (tag, attrs, text) {
    var e = document.createElementNS(NS, tag);
    Object.keys(attrs).forEach(function (k) { e.setAttribute(k, attrs[k]); });
    if (text !== undefined) e.textContent = text;
    return e;
  };
  var niceStep = function (r) {
    var e = Math.pow(10, Math.floor(Math.log10(r))), f = r / e;
    return (f <= 1 ? 1 : f <= 2 ? 2 : f <= 5 ? 5 : 10) * e;
  };
  var drawAxes = function () {
    tgrid.textContent = ''; tlabels.textContent = '';
    var pr = T.proj, k = view.k;
    var bxl = (P[0] - view.tx) / k, bxr = (P[0] + P[2] - view.tx) / k;
    var byt = (P[1] - view.ty) / k, byb = (P[1] + P[3] - view.ty) / k;
    var x0 = (bxl - pr.ox) / pr.s, x1 = (bxr - pr.ox) / pr.s;
    var yT = (pr.oy - byt) / pr.s, yB = (pr.oy - byb) / pr.s;
    var step = niceStep((x1 - x0) / 9), dec = Math.max(0, -Math.floor(Math.log10(step)));
    var v, sx, sy;
    for (v = Math.ceil(x0 / step) * step; v <= x1; v += step) {
      sx = (pr.ox + pr.s * v) * k + view.tx;
      tgrid.appendChild(mkSvg('line', {'class': 'grid', x1: sx, x2: sx, y1: P[1], y2: P[1] + P[3]}));
      tlabels.appendChild(mkSvg('text', {'class': 'tick', x: sx, y: P[1] + P[3] + 14, 'text-anchor': 'middle'}, v.toFixed(dec)));
    }
    for (v = Math.ceil(yB / step) * step; v <= yT; v += step) {
      sy = (pr.oy - pr.s * v) * k + view.ty;
      tgrid.appendChild(mkSvg('line', {'class': 'grid', x1: P[0], x2: P[0] + P[2], y1: sy, y2: sy}));
      tlabels.appendChild(mkSvg('text', {'class': 'tick', x: P[0] - 6, y: sy + 4, 'text-anchor': 'end'}, v.toFixed(dec)));
    }
  };
  var apply = function () {
    var k = view.k;
    view.tx = Math.min(P[0] * (1 - k), Math.max((P[0] + P[2]) * (1 - k), view.tx));
    view.ty = Math.min(P[1] * (1 - k), Math.max((P[1] + P[3]) * (1 - k), view.ty));
    tworld.setAttribute('transform', 'translate(' + view.tx + ' ' + view.ty + ') scale(' + k + ')');
    tmarks.forEach(function (m) {
      m.setAttribute('transform', 'translate(' + (+m.dataset.bx * k + view.tx + +m.dataset.ox) + ' ' + (+m.dataset.by * k + view.ty + +m.dataset.oy) + ')');
    });
    drawAxes();
    if (cursorT !== null) trajAt(cursorT);
    else { tdot.setAttribute('visibility', 'hidden'); if (tdot2) tdot2.setAttribute('visibility', 'hidden'); }
  };
  var toView = function (e) {
    var r = tsvg.getBoundingClientRect();
    return [(e.clientX - r.left) / r.width * VB.width, (e.clientY - r.top) / r.height * VB.height];
  };
  var zoomAt = function (px, py, factor) {
    var nk = Math.max(1, Math.min(60, view.k * factor)), bx = (px - view.tx) / view.k, by = (py - view.ty) / view.k;
    view.k = nk; view.tx = px - bx * nk; view.ty = py - by * nk; apply();
  };
  tsvg.addEventListener('wheel', function (e) {
    e.preventDefault(); hideTip(); var p = toView(e); zoomAt(p[0], p[1], Math.exp(-e.deltaY * 0.0015));
  }, {passive: false});
  var drag = null;
  tsvg.addEventListener('pointerdown', function (e) {
    if (e.button !== 0) return;
    var p = toView(e); drag = {x: p[0], y: p[1], tx: view.tx, ty: view.ty, moved: false};
    tsvg.setPointerCapture(e.pointerId);
  });
  tsvg.addEventListener('pointerup', function (e) { drag = null; try { tsvg.releasePointerCapture(e.pointerId); } catch (x) {} });
  tsvg.addEventListener('dblclick', function () { hideTip(); view.k = 1; view.tx = 0; view.ty = 0; apply(); });
  tsvg.addEventListener('pointermove', function (e) {
    var p = toView(e);
    if (drag) {
      view.tx = drag.tx + (p[0] - drag.x); view.ty = drag.ty + (p[1] - drag.y); drag.moved = true; hideTip(); apply(); return;
    }
    if (e.target.closest && e.target.closest('.mk')) return;
    var bx = (p[0] - view.tx) / view.k, by = (p[1] - view.ty) / view.k, best = -1, bd = 1e30;
    T.samples.forEach(function (s, i) { var d = (s[0] - bx) * (s[0] - bx) + (s[1] - by) * (s[1] - by); if (d < bd) { bd = d; best = i; } });
    if (best < 0 || Math.sqrt(bd) * view.k > 40 || p[0] < P[0] || p[0] > P[0] + P[2] || p[1] < P[1] || p[1] > P[1] + P[3]) {
      hideTip(); tdot.setAttribute('visibility', 'hidden'); if (tdot2) tdot2.setAttribute('visibility', 'hidden'); return;
    }
    var s = T.samples[best];
    tdot.setAttribute('cx', s[0] * view.k + view.tx); tdot.setAttribute('cy', s[1] * view.k + view.ty);
    tdot.setAttribute('visibility', 'visible');
    gtDotAt(s[2]);
    if (TL) setCursor(s[2], 'traj', e.clientX, e.clientY);
    var trows = [
      {k: 'speed (m/s)', v: fmt(s[3], 3)}, {k: 'x, y (m)', v: fmt(s[4], 2) + ', ' + fmt(s[5], 2)},
      {k: 'state', v: T.states[s[6]] || '—'}];
    if (s[7] !== null && s[7] !== undefined) trows.push({k: 'error vs truth (m)', v: fmt(s[7], 2)});
    showTip('t = ' + fmt(s[2], 2) + ' s', trows, e.clientX, e.clientY);
  });
  tsvg.addEventListener('pointerleave', function () {
    if (!drag) { hideTip(); tdot.setAttribute('visibility', 'hidden'); if (tdot2) tdot2.setAttribute('visibility', 'hidden'); }
  });
  [].forEach.call(document.querySelectorAll('.zoom-btns button'), function (b) {
    b.addEventListener('click', function () {
      var c = [P[0] + P[2] / 2, P[1] + P[3] / 2], a = b.getAttribute('data-zoom');
      hideTip();
      if (a === 'fit') { view.k = 1; view.tx = 0; view.ty = 0; apply(); }
      else zoomAt(c[0], c[1], a === 'in' ? 1.6 : 1 / 1.6);
    });
  });
  tmarks.forEach(function (m) {
    var show = function (cx, cy) {
      var d = JSON.parse(m.getAttribute('data-tip'));
      showTip(d.title, d.rows.map(function (r) { return {k: r[0], v: r[1]}; }), cx, cy);
    };
    m.addEventListener('pointerenter', function (e) { show(e.clientX, e.clientY); });
    m.addEventListener('pointermove', function (e) { show(e.clientX, e.clientY); });
    m.addEventListener('pointerleave', hideTip);
    m.addEventListener('focus', function () { var r = m.getBoundingClientRect(); show(r.right, r.top); });
    m.addEventListener('blur', hideTip);
  });
  apply();
}
})();
"""
