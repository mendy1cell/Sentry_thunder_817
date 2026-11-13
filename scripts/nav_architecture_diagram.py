#!/usr/bin/env python3
"""Draw the sentry navigation architecture as a square, grid-aligned SVG.

Graphviz lays the graph out automatically and the result is never square;
this script places every box on a fixed grid (one row per layer, equal-width
columns) and routes every edge orthogonally. Node and topic names come from
the launch files, configs and sources (see docs/deployment/nav_architecture.md).

    python3 scripts/nav_architecture_diagram.py            # writes the SVG
    python3 scripts/nav_architecture_diagram.py --png      # also a PNG (needs chromium)
"""

from __future__ import annotations

import argparse
import html
import shutil
import subprocess
import sys
import tempfile
from dataclasses import dataclass
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
OUT_DIR = REPO / "docs" / "deployment"

# Canvas and grid --------------------------------------------------------
W = 1400
MARGIN = 40
COL_GAP = 40
COLS = 4
COL_W = (W - 2 * MARGIN - (COLS - 1) * COL_GAP) / COLS  # 300
BOX_H = 64
FONT = "'Noto Sans CJK SC', 'Noto Sans', sans-serif"
MONO = "'DejaVu Sans Mono', monospace"

INK = "#1f2328"
INK2 = "#57606a"
LINE = "#8c959f"

# Layer colours: (band fill, band border, box border)
LAYERS = {
    "sensor": ("#f6f8fa", "#d0d7de", "#57606a"),
    "loc": ("#eef5ff", "#b6d4fe", "#0969da"),
    "env": ("#effbf3", "#b4e6c4", "#1a7f37"),
    "nav2": ("#f5f0ff", "#d8c6fb", "#8250df"),
    "chassis": ("#fff1f1", "#f5c2c2", "#cf222e"),
}


def col_x(col: float) -> float:
    return MARGIN + col * (COL_W + COL_GAP)


@dataclass
class Box:
    key: str
    col: float
    row_y: float
    title: str
    sub: str
    layer: str
    span: float = 1.0
    dashed: bool = False
    strong: bool = False

    @property
    def x(self) -> float:
        return col_x(self.col)

    @property
    def w(self) -> float:
        return self.span * COL_W + (self.span - 1) * COL_GAP

    @property
    def cx(self) -> float:
        return self.x + self.w / 2

    @property
    def top(self) -> float:
        return self.row_y

    @property
    def bottom(self) -> float:
        return self.row_y + BOX_H

    @property
    def cy(self) -> float:
        return self.row_y + BOX_H / 2


# Rows (y of the box top) -------------------------------------------------
BAND_PAD = 34   # band title height above the boxes
ROW_GAP = 96    # vertical space between bands (edge labels live here)
Y0 = 92
R_SENSOR = Y0 + BAND_PAD
R_LOC = R_SENSOR + BOX_H + ROW_GAP + BAND_PAD
R_ENV = R_LOC + BOX_H + ROW_GAP + BAND_PAD
R_NAV1 = R_ENV + BOX_H + ROW_GAP + BAND_PAD
R_NAV2 = R_NAV1 + BOX_H + 70
R_NAV3 = R_NAV2 + BOX_H + 70
R_CH = R_NAV3 + BOX_H + ROW_GAP + BAND_PAD
H = R_CH + BOX_H + 30 + 150

#   col 0 (x 40..340)   col 1 (380..680)   col 2 (720..1020)   col 3 (1060..1360)
# Main path: col 1 carries costmap -> planner -> smoother -> controller,
# col 3 carries decision -> bt_navigator -> behaviors -> velocity smoother
# -> fake_vel_transform. Every main edge is one straight segment.
BOXES = [
    Box("lidar", 0, R_SENSOR, "Livox MID-360", "livox_ros_driver2", "sensor", span=1.25),
    Box("prior", 3, R_SENSOR, "先验地图", "prior.pcd + map_bundle/", "sensor", dashed=True),
    Box("lio", 0, R_LOC, "LIO 前端", "small_point_lio | super_lio · TF odom→base_link", "loc", span=1.25),
    Box("reloc", 1.5, R_LOC, "small_gicp_relocalization",
        "3-DoF GICP 跟踪 · 状态机 · Scan Context 全局重定位 · 自建地图 · TF map→odom",
        "loc", span=2.5, strong=True),
    Box("dogmap", 0, R_ENV, "dog_map_node", "实时占据 → /rog_map/inf_occ", "env"),
    Box("costmap", 1, R_ENV, "global / local costmap", "static + fast + inflation", "env"),
    Box("mapsrv", 2, R_ENV, "map_server", "静态栅格 → /map", "env"),
    Box("bt", 3, R_ENV, "行为树决策", "decision/bt (RMUL_26_11_13.xml)", "env"),
    Box("planner", 1, R_NAV1, "planner_server", "SmacPlanner2D (2D A*)", "nav2"),
    Box("btnav", 3, R_NAV1, "bt_navigator", "NavigateToPose action", "nav2"),
    Box("smoother", 1, R_NAV2, "smoother_server", "pb_minco/MincoSmoother", "nav2"),
    Box("behav", 3, R_NAV2, "behavior_server", "BackUpFreeSpace / DriveOnHeading", "nav2"),
    Box("ctrl", 1, R_NAV3, "controller_server", "HeroMpcController (MPC)", "nav2"),
    Box("velsm", 3, R_NAV3, "velocity_smoother", "Nav2 速度平滑", "nav2"),
    Box("gz", 0, R_CH, "仿真：Gazebo 底盘", "/cmd_vel_chassis", "chassis", dashed=True),
    Box("hwb", 1, R_CH, "sentry_hardware_bridge", "串口 → 下位机 MCU", "chassis"),
    Box("fvt", 3, R_CH, "fake_vel_transform", "限幅 · 超时停车 · 小陀螺", "chassis"),
]
B = {b.key: b for b in BOXES}

BANDS = [  # (layer, title, first row y, last row y)
    ("sensor", "传感器 · 离线输入", R_SENSOR, R_SENSOR),
    ("loc", "定位", R_LOC, R_LOC),
    ("env", "环境建图 · 决策", R_ENV, R_ENV),
    ("nav2", "Nav2 导航栈", R_NAV1, R_NAV3),
    ("chassis", "底盘控制", R_CH, R_CH),
]

# Column headers inside the Nav2 band, so the two vertical chains read as lanes.
LANES = [(1, "规划 → 跟踪"), (3, "任务 → 输出")]


# Edges: list of points (orthogonal polyline) + label ------------------------
@dataclass
class Edge:
    pts: list[tuple[float, float]]
    label: str = ""
    label_at: tuple[float, float] | None = None
    anchor: str = "start"
    color: str = LINE
    width: float = 1.4
    dash: str = ""


def down(a: Box, b: Box, ax: float | None = None, bx: float | None = None) -> list:
    """a bottom -> b top with one horizontal jog in the gap."""
    x1 = a.cx if ax is None else ax
    x2 = b.cx if bx is None else bx
    ym = (a.bottom + b.top - BAND_PAD) / 2 if b.top - a.bottom > 80 else (a.bottom + b.top) / 2
    if abs(x1 - x2) < 0.5:
        return [(x1, a.bottom), (x2, b.top)]
    return [(x1, a.bottom), (x1, ym), (x2, ym), (x2, b.top)]


def right(a: Box, b: Box) -> list:
    return [(a.x + a.w, a.cy), (b.x, b.cy)]


def left(a: Box, b: Box) -> list:
    return [(a.x, a.cy), (b.x + b.w, b.cy)]


BLUE = "#0969da"
RED = "#cf222e"

lio, reloc, prior = B["lio"], B["reloc"], B["prior"]
cm, mapsrv, dogmap, bt = B["costmap"], B["mapsrv"], B["dogmap"], B["bt"]
planner, smoother, ctrl = B["planner"], B["smoother"], B["ctrl"]
btnav, behav, velsm = B["btnav"], B["behav"], B["velsm"]
fvt, hwb, gz = B["fvt"], B["hwb"], B["gz"]


def vmid(a: Box, b: Box, band_below: bool = True) -> float:
    """Label y in the gap between a and b (b's band title excluded)."""
    top = b.top - (BAND_PAD if band_below else 0)
    return (a.bottom + top) / 2 + 4


GAP_LE = (reloc.bottom + cm.top - BAND_PAD) / 2  # y of the jog lines loc -> env
GAP_NC = (velsm.bottom + fvt.top - BAND_PAD) / 2  # y of the jog line nav2 -> chassis
lidar = B["lidar"]

EDGES = [
    # sensor -> LIO and offline prior -> relocalization: straight down
    Edge([(lidar.cx, lidar.bottom), (lio.cx, lio.top)], "/sensors/lidar · /sensors/imu",
         (lio.cx + 10, vmid(lidar, lio))),
    Edge([(prior.cx, prior.bottom), (prior.cx, reloc.top)], "prior_pcd · map_bundle",
         (prior.cx + 10, vmid(prior, reloc)), dash="5 4"),
    # LIO -> reloc: horizontal in the localization band
    Edge(right(lio, reloc), "", None),
    # LIO -> dog_map: straight down column 0
    Edge([(dogmap.cx, lio.bottom), (dogmap.cx, dogmap.top)], "/localization/cloud_registered",
         (dogmap.cx + 10, GAP_LE - 4)),
    # reloc -> costmap: TF map->odom (one jog)
    Edge([(reloc.x + 120, reloc.bottom), (reloc.x + 120, GAP_LE + 14), (cm.cx + 50, GAP_LE + 14),
          (cm.cx + 50, cm.top)], "TF map→odom", (cm.cx + 60, GAP_LE + 30), color=BLUE, width=2),
    # reloc -> decision: not wired yet
    Edge([(bt.cx, reloc.bottom), (bt.cx, bt.top)], "pose_trusted / state", (bt.cx + 10, GAP_LE - 4),
         color=RED, dash="6 4"),
    # environment row: dog_map -> costmap <- map_server
    Edge(right(dogmap, cm), "", None),
    Edge(left(mapsrv, cm), "", None),
    # column 1: costmap -> planner -> smoother -> controller
    Edge([(cm.cx, cm.bottom), (planner.cx, planner.top)], "global costmap",
         (cm.cx + 10, vmid(cm, planner)), dash="2 3"),
    # local costmap -> controller: leaves the costmap box on its left side and
    # runs down the empty column 0 of the Nav2 band, never through a box.
    Edge([(cm.x + 40, cm.bottom), (cm.x + 40, cm.bottom + 44), (col_x(0) + COL_W / 2, cm.bottom + 44),
          (col_x(0) + COL_W / 2, ctrl.cy), (ctrl.x, ctrl.cy)], "local costmap",
         (col_x(0) + COL_W / 2 + 10, (planner.cy + smoother.cy) / 2), dash="2 3"),
    Edge([(planner.cx, planner.bottom), (smoother.cx, smoother.top)], "/plan",
         (planner.cx + 10, vmid(planner, smoother, False))),
    Edge([(smoother.cx, smoother.bottom), (ctrl.cx, ctrl.top)], "minco trajectory",
         (smoother.cx + 10, vmid(smoother, ctrl, False))),
    # column 3: decision -> bt_navigator -> behaviors -> velocity smoother
    Edge([(bt.cx, bt.bottom), (btnav.cx, btnav.top)], "NavigateToPose", (bt.cx + 10, vmid(bt, btnav))),
    Edge([(btnav.cx, btnav.bottom), (behav.cx, behav.top)], "恢复行为",
         (btnav.cx + 10, vmid(btnav, behav, False)), dash="2 3"),
    Edge([(behav.cx, behav.bottom), (velsm.cx, velsm.top)], "cmd_vel_controller",
         (behav.cx + 10, vmid(behav, velsm, False))),
    # cross links between the columns (horizontal)
    Edge(left(btnav, planner), "ComputePathToPose", ((planner.x + planner.w + btnav.x) / 2, planner.cy - 9),
         anchor="middle"),
    Edge(right(ctrl, velsm), "cmd_vel_controller", ((ctrl.x + ctrl.w + velsm.x) / 2, ctrl.cy - 9),
         anchor="middle"),
    # command chain: velocity smoother -> fake_vel_transform -> hardware bridge
    Edge([(velsm.cx, velsm.bottom), (fvt.cx, fvt.top)], "/control/nav_cmd_vel",
         (velsm.cx + 10, vmid(velsm, fvt)), color=RED, width=2.2),
    Edge(left(fvt, hwb), "/control/chassis_cmd_vel", ((hwb.x + hwb.w + fvt.x) / 2, fvt.cy - 9),
         anchor="middle", color=RED, width=2.2),
    # sim relay: from the same output, dashed, to the Gazebo chassis
    Edge([(velsm.x + 40, velsm.bottom), (velsm.x + 40, GAP_NC), (gz.cx, GAP_NC), (gz.cx, gz.top)],
         "仿真：relay /control/nav_cmd_vel", (gz.cx + 10, GAP_NC - 8), dash="5 4"),
]

# Odometry feeds (controller, fake_vel_transform) as a side bus on the left.
BUS_X = MARGIN - 18
ODOM_NOTE = "/localization/odometry → controller_server, fake_vel_transform"


def esc(text: str) -> str:
    return html.escape(text, quote=True)


def svg() -> str:
    out: list[str] = []
    out.append(
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" '
        f'viewBox="0 0 {W} {H}" font-family="{FONT}">')
    out.append('<defs>')
    for name, color in (("g", LINE), ("b", BLUE), ("r", RED)):
        out.append(
            f'<marker id="a{name}" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" '
            f'markerHeight="7" orient="auto-start-reverse"><path d="M0,0 L10,5 L0,10 z" '
            f'fill="{color}"/></marker>')
    out.append('</defs>')
    out.append(f'<rect width="{W}" height="{H}" fill="#ffffff"/>')
    out.append(f'<text x="{W / 2}" y="44" text-anchor="middle" font-size="24" '
               f'font-weight="600" fill="{INK}">哨兵导航架构</text>')
    out.append(f'<text x="{W / 2}" y="70" text-anchor="middle" font-size="13" fill="{INK2}">'
               '实车链路 · 虚线 = 仿真替代或可选 · 红色虚线 = 尚未接入</text>')

    # Bands
    for layer, title, y_first, y_last in BANDS:
        fill, border, _ = LAYERS[layer]
        y = y_first - BAND_PAD
        h = y_last + BOX_H + 18 - y
        out.append(f'<rect x="{MARGIN - 14}" y="{y}" width="{W - 2 * MARGIN + 28}" height="{h}" '
                   f'rx="10" fill="{fill}" stroke="{border}"/>')
        out.append(f'<text x="{MARGIN}" y="{y + 22}" font-size="14" font-weight="600" '
                   f'fill="{INK2}">{esc(title)}</text>')
    # Lane captions sit left of the box centre so the vertical edge into the
    # first box of the lane does not cross them.
    for col, title in LANES:
        out.append(f'<text x="{col_x(col) + 14:.1f}" y="{R_NAV1 - 10}" '
                   f'font-size="12" fill="{INK2}">{esc(title)}</text>')

    # Edges under the boxes
    for e in EDGES:
        mid = {"#8c959f": "g", BLUE: "b", RED: "r"}[e.color]
        pts = " ".join(f"{x:.1f},{y:.1f}" for x, y in e.pts)
        dash = f' stroke-dasharray="{e.dash}"' if e.dash else ""
        out.append(f'<polyline points="{pts}" fill="none" stroke="{e.color}" '
                   f'stroke-width="{e.width}"{dash} marker-end="url(#a{mid})"/>')

    # Boxes
    for b in BOXES:
        _, _, border = LAYERS[b.layer]
        stroke = LINE if b.dashed else border
        dash = ' stroke-dasharray="6 4"' if b.dashed else ""
        sw = 2.4 if b.strong else 1.5
        out.append(f'<rect x="{b.x:.1f}" y="{b.top:.1f}" width="{b.w:.1f}" height="{BOX_H}" '
                   f'rx="8" fill="#ffffff" stroke="{stroke}" stroke-width="{sw}"{dash}/>')
        out.append(f'<text x="{b.cx:.1f}" y="{b.top + 26:.1f}" text-anchor="middle" '
                   f'font-size="15" font-weight="600" fill="{INK}">{esc(b.title)}</text>')
        out.append(f'<text x="{b.cx:.1f}" y="{b.top + 47:.1f}" text-anchor="middle" '
                   f'font-size="12" fill="{INK2}">{esc(b.sub)}</text>')

    # Edge labels on top (white halo for legibility)
    for e in EDGES:
        if not e.label or e.label_at is None:
            continue
        x, y = e.label_at
        color = e.color if e.color != LINE else INK2
        out.append(f'<text x="{x:.1f}" y="{y:.1f}" text-anchor="{e.anchor}" font-size="11.5" '
                   f'font-family="{MONO}" fill="{color}" stroke="#ffffff" stroke-width="4" '
                   f'paint-order="stroke">{esc(e.label)}</text>')

    # Footer: odometry and tools
    fy = R_CH + BOX_H + 60
    out.append(f'<line x1="{MARGIN}" y1="{fy - 24}" x2="{W - MARGIN}" y2="{fy - 24}" '
               f'stroke="#d0d7de"/>')
    notes = [
        ("里程计", ODOM_NOTE),
        ("离线工具", "onsite_map / prepare_map → prior.pcd + map_bundle/ ；"
                     "nav_record.sh + nav_report.py → 单文件 HTML 报告"),
        ("TF 链", "map →(small_gicp_relocalization 或静态恒等)→ odom →(LIO)→ base_link"),
    ]
    for i, (k, v) in enumerate(notes):
        y = fy + i * 26
        out.append(f'<text x="{MARGIN}" y="{y}" font-size="13" font-weight="600" '
                   f'fill="{INK2}">{esc(k)}</text>')
        out.append(f'<text x="{MARGIN + 80}" y="{y}" font-size="13" fill="{INK}">{esc(v)}</text>')
    out.append('</svg>')
    return "\n".join(out)


def render_png(svg_path: Path, png_path: Path) -> None:
    chromium = shutil.which("chromium") or shutil.which("chromium-browser")
    if not chromium:
        raise SystemExit("chromium not found: only the SVG was written")
    # The snap chromium can only read files under $HOME.
    with tempfile.TemporaryDirectory(dir=Path.home()) as tmp:
        page = Path(tmp) / "diagram.html"
        page.write_text(
            '<!doctype html><meta charset="utf-8"><style>html,body{margin:0;background:#fff}</style>'
            + svg_path.read_text(encoding="utf-8"), encoding="utf-8")
        shot = Path(tmp) / "diagram.png"
        subprocess.run(
            [chromium, "--headless=new", "--no-sandbox", "--disable-gpu", "--hide-scrollbars",
             "--force-device-scale-factor=2", f"--window-size={W},{H}",
             f"--screenshot={shot}", page.as_uri()],
            check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=120)
        shutil.copyfile(shot, png_path)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out-dir", type=Path, default=OUT_DIR)
    parser.add_argument("--png", action="store_true", help="also render a PNG with chromium")
    args = parser.parse_args()
    args.out_dir.mkdir(parents=True, exist_ok=True)
    svg_path = args.out_dir / "nav_architecture.svg"
    svg_path.write_text(svg(), encoding="utf-8")
    print(f"wrote {svg_path} ({W}x{H})")
    if args.png:
        png_path = args.out_dir / "nav_architecture.png"
        render_png(svg_path, png_path)
        print(f"wrote {png_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
