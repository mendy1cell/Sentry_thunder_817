#!/usr/bin/env python3
"""Build a Nav2 static map (trinary PGM + YAML) from an arena STL mesh.

The 2D map answers "can the robot stand here", not "is there geometry here".
Per grid cell the mesh gives one or more upward surfaces. A surface is
drivable when it is no steeper than --max-slope and has at least
--robot-height of free space above it. Drivable surfaces of neighbouring
cells connect when their heights differ by at most --max-step (slopes pass,
steps do not), and a flood fill from the spawn point keeps what the robot can
actually reach. Everything else is occupied: walls, step and platform tops,
tunnels too low for the robot, and everything outside the arena.

The output frame is the robot's map frame, i.e. world minus the spawn pose:
the LIO and small_gicp put the map origin at base_link at spawn.

Output follows the nav2 map_server convention, as pcd2pgm does: trinary PGM
(occupied 0, free 254) plus a YAML with resolution and origin. The YAML also
records how it was generated, so a test can catch a world or spawn change
that was not followed by a regeneration.

Usage (RMUL 2027 sim arena):
    python3 scripts/stl_to_nav_map.py \\
        --world-sdf common/gz_livox_simulation/worlds/rmul_2027.sdf \\
        --spawn 6.5 6.6 0 \\
        --out navigation/hero2025_nav_bringup/maps/rmul_2027 \\
        --preview /tmp/rmul_2027_preview.png
"""
from __future__ import annotations

import argparse
import json
import math
import struct
import sys
import xml.etree.ElementTree as ET
import zlib
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]

# Cell categories (preview colours in PREVIEW_RGB). Only FREE_* are free.
FREE_FLAT = 1       # reachable, flat
FREE_SLOPE = 2      # reachable, sloped (ramp)
LOW_CLEARANCE = 3   # a ceiling closer than robot_height above the floor (tunnel)
UNREACHABLE = 4     # drivable surface the robot cannot get to (step/platform top)
WALL = 5            # geometry without a usable surface (walls, steep faces)
OUTSIDE = 6         # no geometry at all
LEVEL_EDGE = 7      # reachable cell next to a reachable cell at another level

CATEGORY_NAMES = {
    FREE_FLAT: 'free flat', FREE_SLOPE: 'free slope', LOW_CLEARANCE: 'low clearance',
    UNREACHABLE: 'unreachable surface', WALL: 'wall / steep', OUTSIDE: 'outside',
    LEVEL_EDGE: 'level edge',
}
PREVIEW_RGB = {
    FREE_FLAT: (235, 235, 235), FREE_SLOPE: (130, 200, 130), LOW_CLEARANCE: (230, 130, 30),
    UNREACHABLE: (110, 120, 190), WALL: (70, 70, 70), OUTSIDE: (15, 15, 15),
    LEVEL_EDGE: (210, 40, 40),
}
PGM_OCCUPIED = 0
PGM_FREE = 254


@dataclass
class MapParams:
    resolution: float = 0.05
    robot_height: float = 0.6
    max_slope_deg: float = 20.0
    max_step: float = 0.05
    padding: float = 0.5
    seed_z: float | None = None
    flat_slope_deg: float = 3.0      # below this a reachable cell counts as flat
    min_ceiling_gap: float = 0.05    # a ceiling closer than this is a wall, not a tunnel


@dataclass
class MapResult:
    params: MapParams
    origin: tuple[float, float]
    cols: int
    rows: int
    category: np.ndarray             # (rows, cols) uint8, row 0 = min y
    free_height: np.ndarray          # (rows, cols) reachable surface height, nan elsewhere
    overhead_clearance: np.ndarray   # (rows, cols) tunnel clearance, nan elsewhere
    surface_top: np.ndarray          # (rows, cols) highest drivable surface, nan elsewhere
    stats: dict = field(default_factory=dict)

    @property
    def occupied(self) -> np.ndarray:
        return ~np.isin(self.category, (FREE_FLAT, FREE_SLOPE))

    def cell_of(self, x: float, y: float) -> tuple[int, int]:
        """(row, col) of a map-frame point."""
        return (int(math.floor((y - self.origin[1]) / self.params.resolution)),
                int(math.floor((x - self.origin[0]) / self.params.resolution)))


# ---- mesh input --------------------------------------------------------------

def load_stl(path: Path) -> np.ndarray:
    """Triangles of a binary or ASCII STL as an (n, 3, 3) float64 array."""
    data = path.read_bytes()
    if len(data) >= 84:
        count = struct.unpack_from('<I', data, 80)[0]
        if len(data) == 84 + 50 * count:
            records = np.frombuffer(data, dtype=np.uint8, count=50 * count, offset=84)
            records = records.reshape(count, 50)
            return np.frombuffer(records[:, 12:48].tobytes(), dtype='<f4').reshape(
                count, 3, 3).astype(np.float64)
    vertices = [line.split()[1:4] for line in data.decode('ascii', errors='replace').splitlines()
                if line.strip().startswith('vertex')]
    if not vertices or len(vertices) % 3:
        raise ValueError(f'{path}: not a binary or ASCII STL')
    return np.array(vertices, dtype=np.float64).reshape(-1, 3, 3)


def _floats(text: str | None, count: int, default: float) -> np.ndarray:
    if text is None or not text.strip():
        return np.full(count, default)
    values = [float(v) for v in text.split()]
    if len(values) != count:
        raise ValueError(f'expected {count} numbers, got {text!r}')
    return np.array(values)


def parse_world_sdf(sdf_path: Path) -> tuple[Path, np.ndarray, np.ndarray]:
    """(stl path, mesh scale, model pose) of the single STL collision mesh in a world.

    Only the model pose is honoured; a non-zero link or collision pose is
    rejected rather than silently ignored.
    """
    root = ET.parse(sdf_path).getroot()
    found = []
    for model in root.iter('model'):
        model_pose = _floats(model.findtext('pose'), 6, 0.0)
        for link in model.iter('link'):
            for collision in link.iter('collision'):
                mesh = collision.find('geometry/mesh')
                uri = (mesh.findtext('uri') or '').strip() if mesh is not None else ''
                if not uri.lower().endswith('.stl'):
                    continue
                for owner, name in ((link, 'link'), (collision, 'collision')):
                    if np.any(_floats(owner.findtext('pose'), 6, 0.0) != 0.0):
                        raise ValueError(f'{sdf_path}: non-zero {name} pose is not supported')
                found.append((uri, _floats(mesh.findtext('scale'), 3, 1.0), model_pose))
    if len(found) != 1:
        raise ValueError(f'{sdf_path}: expected exactly one STL collision mesh, found {len(found)}')
    uri, scale, pose = found[0]
    if uri.startswith('model://'):
        raise ValueError(f'{sdf_path}: model:// URIs are not resolved; pass --stl instead')
    stl = Path(uri.removeprefix('file://'))
    if not stl.is_absolute():
        stl = (sdf_path.parent / stl).resolve()
    return stl, scale, pose


def rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """SDF/URDF fixed-axis roll-pitch-yaw: R = Rz(yaw) Ry(pitch) Rx(roll)."""
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch),
                              math.sin(pitch), math.cos(yaw), math.sin(yaw))
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def place_mesh(triangles: np.ndarray, scale: np.ndarray, pose: np.ndarray) -> np.ndarray:
    """Mesh coordinates -> world, as Gazebo applies <scale> then the model <pose>."""
    rotation = rpy_matrix(*pose[3:6])
    return (triangles * np.asarray(scale)) @ rotation.T + np.asarray(pose[:3])


def world_to_map(triangles: np.ndarray, spawn: tuple[float, float, float]) -> np.ndarray:
    """World -> map frame, the map origin being the spawn pose (x, y, yaw)."""
    x0, y0, yaw = spawn
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = triangles[..., 0] - x0, triangles[..., 1] - y0
    out = triangles.copy()
    out[..., 0] = c * dx + s * dy
    out[..., 1] = -s * dx + c * dy
    return out


# ---- classification -----------------------------------------------------------

def sample_triangles(triangles: np.ndarray, spacing: float) -> tuple[np.ndarray, np.ndarray]:
    """Points on every triangle no further than `spacing` apart, plus their triangle index."""
    e1 = triangles[:, 1] - triangles[:, 0]
    e2 = triangles[:, 2] - triangles[:, 0]
    longest = np.max(np.stack([np.linalg.norm(e1, axis=1), np.linalg.norm(e2, axis=1),
                               np.linalg.norm(triangles[:, 2] - triangles[:, 1], axis=1)]), axis=0)
    steps = np.maximum(1, np.ceil(longest / spacing)).astype(int)
    points, owners = [], []
    for k in np.unique(steps):
        tri_ids = np.nonzero(steps == k)[0]
        i, j = np.meshgrid(np.arange(k + 1), np.arange(k + 1), indexing='ij')
        keep = i + j <= k
        u, v = i[keep] / k, j[keep] / k
        chunks = max(1, len(tri_ids) * len(u) // 2_000_000 + 1)
        for chunk in np.array_split(tri_ids, chunks):
            p = (triangles[chunk, 0][:, None, :] + u[None, :, None] * e1[chunk][:, None, :]
                 + v[None, :, None] * e2[chunk][:, None, :])
            points.append(p.reshape(-1, 3))
            owners.append(np.repeat(chunk, len(u)))
    return np.concatenate(points), np.concatenate(owners)


def _label(mask: np.ndarray) -> list[np.ndarray]:
    """4-connected components of a boolean grid, as arrays of (row, col)."""
    seen = np.zeros_like(mask, dtype=bool)
    regions = []
    rows, cols = mask.shape
    for r0, c0 in zip(*np.nonzero(mask)):
        if seen[r0, c0]:
            continue
        seen[r0, c0] = True
        queue, cells = deque([(r0, c0)]), []
        while queue:
            r, c = queue.popleft()
            cells.append((r, c))
            for rn, cn in ((r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1)):
                if 0 <= rn < rows and 0 <= cn < cols and mask[rn, cn] and not seen[rn, cn]:
                    seen[rn, cn] = True
                    queue.append((rn, cn))
        regions.append(np.array(cells))
    return regions


def build_map(triangles: np.ndarray, params: MapParams) -> MapResult:
    """Classify every cell of a map-frame mesh; the spawn point is (0, 0)."""
    res = params.resolution
    if params.max_step < res * math.tan(math.radians(params.max_slope_deg)):
        raise ValueError('max_step is smaller than one cell of the steepest allowed slope; '
                         'ramps would be cut into steps')
    normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    double_area = np.linalg.norm(normals, axis=1)
    keep = double_area > 1e-12
    triangles, normals, double_area = triangles[keep], normals[keep], double_area[keep]
    nz = normals[:, 2] / double_area
    if np.abs(triangles[..., 2]).max() > 400.0:
        raise ValueError('mesh z beyond +-400 m; wrong scale?')

    lo, hi = triangles.reshape(-1, 3).min(axis=0), triangles.reshape(-1, 3).max(axis=0)
    ox = math.floor((lo[0] - params.padding) / res) * res
    oy = math.floor((lo[1] - params.padding) / res) * res
    cols = int(math.ceil((hi[0] + params.padding - ox) / res))
    rows = int(math.ceil((hi[1] + params.padding - oy) / res))
    n_cells = rows * cols

    points, owner = sample_triangles(triangles, res / 2.0)
    cx = np.clip(np.floor((points[:, 0] - ox) / res).astype(int), 0, cols - 1)
    cy = np.clip(np.floor((points[:, 1] - oy) / res).astype(int), 0, rows - 1)
    cell, z, pnz = cy * cols + cx, points[:, 2], nz[owner]

    # Surfaces: per cell, clusters of samples from walkable (gentle, upward) faces.
    tol = max(0.02, 1.5 * res * math.tan(math.radians(params.max_slope_deg)))
    walk = pnz >= math.cos(math.radians(params.max_slope_deg))
    wc, wz, wn = cell[walk], z[walk], pnz[walk]
    order = np.lexsort((wz, wc))
    wc, wz, wn = wc[order], wz[order], wn[order]
    new = np.ones(len(wc), dtype=bool)
    new[1:] = (wc[1:] != wc[:-1]) | (wz[1:] - wz[:-1] > tol)
    sid = np.cumsum(new) - 1
    s_cell = wc[new]
    s_top = np.full(len(s_cell), -np.inf)
    np.maximum.at(s_top, sid, wz)
    s_nz = np.full(len(s_cell), 2.0)
    np.minimum.at(s_nz, sid, wn)

    # Clearance: the nearest geometry above each surface top, in the same cell.
    order = np.lexsort((z, cell))
    sc, sz, snz = cell[order], z[order], pnz[order]
    key = sc * 1000.0 + (sz + 500.0)
    pos = np.searchsorted(key, s_cell * 1000.0 + (s_top + tol + 500.0), side='right')
    clearance = np.full(len(s_cell), np.inf)
    above_nz = np.zeros(len(s_cell))
    valid = pos < len(key)
    same = np.zeros(len(s_cell), dtype=bool)
    same[valid] = sc[pos[valid]] == s_cell[valid]
    clearance[same] = sz[pos[same]] - s_top[same]
    above_nz[same] = snz[pos[same]]
    drivable = clearance >= params.robot_height

    # Flood fill over drivable surfaces from the spawn cell.
    cell_start = np.searchsorted(s_cell, np.arange(n_cells + 1))
    seed_row = int(math.floor(-oy / res))
    seed_col = int(math.floor(-ox / res))
    if not (0 <= seed_row < rows and 0 <= seed_col < cols):
        raise ValueError('the spawn point (map origin) lies outside the mesh; wrong --spawn?')
    seed_cell = seed_row * cols + seed_col
    candidates = [s for s in range(cell_start[seed_cell], cell_start[seed_cell + 1]) if drivable[s]]
    if not candidates:
        raise ValueError('no drivable surface at the spawn point (map origin)')
    if params.seed_z is None:
        seed = max(candidates, key=lambda s: s_top[s])
    else:
        seed = min(candidates, key=lambda s: abs(s_top[s] - params.seed_z))
    reached = np.zeros(len(s_cell), dtype=bool)
    reached[seed] = True
    queue = deque([seed])
    while queue:
        s = queue.popleft()
        row, col = divmod(int(s_cell[s]), cols)
        for rn, cn in ((row + 1, col), (row - 1, col), (row, col + 1), (row, col - 1)):
            if not (0 <= rn < rows and 0 <= cn < cols):
                continue
            neighbour = rn * cols + cn
            for t in range(cell_start[neighbour], cell_start[neighbour + 1]):
                if drivable[t] and not reached[t] and abs(s_top[t] - s_top[s]) <= params.max_step:
                    reached[t] = True
                    queue.append(t)

    # Categories, lowest priority first.
    category = np.full(n_cells, OUTSIDE, dtype=np.uint8)
    category[np.unique(cell)] = WALL
    unreachable = drivable & ~reached
    category[s_cell[unreachable]] = UNREACHABLE
    tunnel = (~drivable & (above_nz < -0.3) & (clearance >= params.min_ceiling_gap))
    category[s_cell[tunnel]] = LOW_CLEARANCE
    overhead = np.full(n_cells, np.nan)
    np.fmin.at(overhead, s_cell[tunnel], clearance[tunnel])
    flat_nz = math.cos(math.radians(params.flat_slope_deg))
    category[s_cell[reached & (s_nz < flat_nz)]] = FREE_SLOPE
    category[s_cell[reached & (s_nz >= flat_nz)]] = FREE_FLAT

    free_height = np.full(n_cells, np.nan)
    np.fmax.at(free_height, s_cell[reached], s_top[reached])
    surface_top = np.full(n_cells, np.nan)
    np.fmax.at(surface_top, s_cell[drivable], s_top[drivable])
    multi_level = int((np.bincount(s_cell[reached], minlength=n_cells) > 1).sum())

    category = category.reshape(rows, cols)
    free_height = free_height.reshape(rows, cols)

    # Two reachable levels side by side (a drop the fill did not cross) must
    # not look like open floor in 2D: occupy both sides of the edge.
    edge = np.zeros((rows, cols), dtype=bool)
    for a, b in (((slice(1, None), slice(None)), (slice(None, -1), slice(None))),
                 ((slice(None), slice(1, None)), (slice(None), slice(None, -1)))):
        jump = np.abs(free_height[a] - free_height[b]) > params.max_step
        edge[a] |= jump
        edge[b] |= jump
    category[edge] = LEVEL_EDGE
    free_height[edge] = np.nan

    reached_angles = np.degrees(np.arccos(np.clip(s_nz[reached], -1.0, 1.0)))
    result = MapResult(params, (ox, oy), cols, rows, category, free_height,
                       overhead.reshape(rows, cols), surface_top.reshape(rows, cols))
    result.stats = {
        'cells': n_cells,
        'area_m2': {CATEGORY_NAMES[c]: round(float((category == c).sum()) * res * res, 2)
                    for c in CATEGORY_NAMES},
        'seed_height': round(float(s_top[seed]), 3),
        'steepest_reached_deg': round(float(reached_angles.max()), 1),
        'multi_level_cells': multi_level,
        'up_vs_down_area': (round(float(double_area[nz > 0.3].sum() / 2), 1),
                            round(float(double_area[nz < -0.3].sum() / 2), 1)),
        'slopes_deg': _slope_histogram(nz, double_area, params),
    }
    return result


def _slope_histogram(nz: np.ndarray, double_area: np.ndarray, params: MapParams) -> list:
    """[(degrees, m^2)] of upward non-flat faces, to show which ramps pass."""
    angle = np.degrees(np.arccos(np.clip(nz, -1.0, 1.0)))
    ramp = (nz > 0) & (angle > params.flat_slope_deg) & (angle < 60.0)
    bins = np.round(angle[ramp]).astype(int)
    area = np.bincount(bins, weights=double_area[ramp] / 2.0) if bins.size else np.array([])
    return [(int(d), round(float(a), 2)) for d, a in enumerate(area) if a >= 0.05]


def describe_regions(result: MapResult, min_area: float = 0.15) -> list[str]:
    """One line per tunnel and per unreachable region, map frame.

    Regions under min_area (for example slots inside a wall frame, occupied
    either way) are only counted, so the report stays readable.
    """
    res, (ox, oy) = result.params.resolution, result.origin
    lines = []
    for cat, label in ((LOW_CLEARANCE, 'tunnel'), (UNREACHABLE, 'unreachable')):
        small, small_area = 0, 0.0
        for cells in _label(result.category == cat):
            if len(cells) * res * res < min_area:
                small += 1
                small_area += len(cells) * res * res
                continue
            r, c = cells[:, 0], cells[:, 1]
            if cat == LOW_CLEARANCE:
                extra = 'clearance %.2f m' % np.nanmedian(result.overhead_clearance[r, c])
            else:
                extra = 'surface z %.2f m' % np.nanmedian(result.surface_top[r, c])
            lines.append('%-11s x %6.2f..%6.2f  y %6.2f..%6.2f  %6.2f m2  %s' % (
                label, ox + c.min() * res, ox + (c.max() + 1) * res,
                oy + r.min() * res, oy + (r.max() + 1) * res, len(cells) * res * res, extra))
        if small:
            lines.append('%-11s %d smaller regions, %.2f m2 total (not listed)' % (label, small, small_area))
    return lines


# ---- output --------------------------------------------------------------------

def write_map(result: MapResult, out_stem: Path, generator: dict) -> tuple[Path, Path]:
    """Write <stem>.pgm and <stem>.yaml for nav2 map_server."""
    out_stem.parent.mkdir(parents=True, exist_ok=True)
    pgm_path, yaml_path = out_stem.with_suffix('.pgm'), out_stem.with_suffix('.yaml')
    pixels = np.where(result.occupied, PGM_OCCUPIED, PGM_FREE).astype(np.uint8)[::-1]
    header = b'P5\n%d %d\n255\n' % (result.cols, result.rows)
    pgm_path.write_bytes(header + pixels.tobytes())
    yaml_path.write_text(
        '# Generated by scripts/stl_to_nav_map.py; regenerate instead of editing.\n'
        f'# generator: {json.dumps(generator, sort_keys=True)}\n'
        f'image: {pgm_path.name}\n'
        'mode: trinary\n'
        f'resolution: {result.params.resolution}\n'
        f'origin: [{result.origin[0]:.4f}, {result.origin[1]:.4f}, 0.0]\n'
        'negate: 0\n'
        'occupied_thresh: 0.65\n'
        'free_thresh: 0.25\n', encoding='utf-8')
    return pgm_path, yaml_path


def read_generator(yaml_path: Path) -> dict:
    """The generator record written by write_map."""
    for line in yaml_path.read_text(encoding='utf-8').splitlines():
        if line.startswith('# generator: '):
            return json.loads(line[len('# generator: '):])
    raise ValueError(f'{yaml_path}: no generator record')


def write_preview(result: MapResult, path: Path, scale: int = 3) -> None:
    """Category image (top = max y), spawn marked in red; plain PNG, no deps."""
    rgb = np.zeros((result.rows, result.cols, 3), dtype=np.uint8)
    for cat, colour in PREVIEW_RGB.items():
        rgb[result.category == cat] = colour
    rgb = np.repeat(np.repeat(rgb[::-1], scale, axis=0), scale, axis=1)
    row, col = result.cell_of(0.0, 0.0)
    pr, pc = (result.rows - 1 - row) * scale + scale // 2, col * scale + scale // 2
    for d in range(-3 * scale, 3 * scale + 1):
        for rr, cc in ((pr + d, pc), (pr, pc + d)):
            if 0 <= rr < rgb.shape[0] and 0 <= cc < rgb.shape[1]:
                rgb[rr, cc] = (255, 0, 0)
    raw = b''.join(b'\x00' + rgb[r].tobytes() for r in range(rgb.shape[0]))

    def chunk(tag: bytes, data: bytes) -> bytes:
        return struct.pack('>I', len(data)) + tag + data + struct.pack('>I', zlib.crc32(tag + data))

    path.write_bytes(b'\x89PNG\r\n\x1a\n'
                     + chunk(b'IHDR', struct.pack('>IIBBBBB', rgb.shape[1], rgb.shape[0], 8, 2, 0, 0, 0))
                     + chunk(b'IDAT', zlib.compress(raw, 9)) + chunk(b'IEND', b''))


def _repo_relative(path: Path) -> str:
    try:
        return str(path.resolve().relative_to(REPO_ROOT))
    except ValueError:
        return str(path.resolve())


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--world-sdf', type=Path, help='world with one STL collision mesh')
    source.add_argument('--stl', type=Path, help='STL file (use with --scale/--pose)')
    parser.add_argument('--scale', type=float, nargs=3, default=(1.0, 1.0, 1.0))
    parser.add_argument('--pose', type=float, nargs=6, default=(0, 0, 0, 0, 0, 0),
                        metavar=('X', 'Y', 'Z', 'ROLL', 'PITCH', 'YAW'))
    parser.add_argument('--spawn', type=float, nargs=3, required=True, metavar=('X', 'Y', 'YAW'),
                        help='robot spawn in world = map origin (sim: gz_simulation.launch.py)')
    parser.add_argument('--out', type=Path, required=True, help='output stem, writes .pgm and .yaml')
    parser.add_argument('--preview', type=Path, help='category PNG for checking by eye')
    defaults = MapParams()
    parser.add_argument('--resolution', type=float, default=defaults.resolution)
    parser.add_argument('--robot-height', type=float, default=defaults.robot_height)
    parser.add_argument('--max-slope', type=float, default=defaults.max_slope_deg, help='degrees')
    parser.add_argument('--max-step', type=float, default=defaults.max_step,
                        help='largest height change between neighbouring cells the robot drives over')
    parser.add_argument('--padding', type=float, default=defaults.padding)
    parser.add_argument('--seed-z', type=float, help='pick the spawn surface nearest this height')
    args = parser.parse_args(argv)

    if args.world_sdf:
        stl, scale, pose = parse_world_sdf(args.world_sdf)
        source_name = _repo_relative(args.world_sdf)
    else:
        stl, scale, pose = args.stl, np.array(args.scale), np.array(args.pose)
        source_name = _repo_relative(stl)
    params = MapParams(args.resolution, args.robot_height, args.max_slope, args.max_step,
                       args.padding, args.seed_z)
    triangles = world_to_map(place_mesh(load_stl(stl), scale, pose), tuple(args.spawn))
    result = build_map(triangles, params)
    generator = {
        'source': source_name, 'mesh': _repo_relative(stl),
        'mesh_scale': [float(v) for v in scale], 'mesh_pose': [float(v) for v in pose],
        'spawn': [float(v) for v in args.spawn], 'resolution': params.resolution,
        'robot_height': params.robot_height, 'max_slope_deg': params.max_slope_deg,
        'max_step': params.max_step,
    }
    pgm, yaml_file = write_map(result, args.out, generator)
    if args.preview:
        write_preview(result, args.preview)

    s = result.stats
    print(f'map {result.cols} x {result.rows} cells at {params.resolution} m, '
          f'origin ({result.origin[0]:.2f}, {result.origin[1]:.2f}); spawn surface z {s["seed_height"]}')
    for name, area in s['area_m2'].items():
        print(f'  {name:<20} {area:8.2f} m2')
    print(f'  upward faces steeper than {params.flat_slope_deg:g} deg (deg: m2): {s["slopes_deg"]}; '
          f'steepest reached {s["steepest_reached_deg"]} deg (limit {params.max_slope_deg:g})')
    up, down = s['up_vs_down_area']
    if down > 0 and not 0.5 < up / down < 2.0:
        print(f'  WARNING: upward {up} m2 vs downward {down} m2 faces; inconsistent winding?')
    if s['multi_level_cells']:
        print(f'  WARNING: {s["multi_level_cells"]} cells have two reachable levels (shown as free)')
    for line in describe_regions(result):
        print('  ' + line)
    print(f'wrote {pgm} and {yaml_file}' + (f', preview {args.preview}' if args.preview else ''))
    return 0


if __name__ == '__main__':
    sys.exit(main())
