#!/usr/bin/env python3
"""Build a Nav2 static map (trinary PGM + YAML) from a LIO point-cloud map.

Companion of stl_to_nav_map.py for fields without an arena mesh: the input is
the prior.pcd written by prepare_map (or any xyz PCD in the map frame).

The floor is estimated locally (a low z percentile per --floor-cell, bilinear
in between), so a floor that is not one plane (ramps, platforms, slow LIO z
drift) does not turn into a wall. A cell is occupied when at least
--min-points points lie between --min-obstacle and --robot-height above the
local floor. Free space is observed floor (points within --min-obstacle of the
local floor, small holes closed) reachable from the spawn; everything else
(walls, unobserved area, outside the arena) is occupied.

Output follows the nav2 map_server convention, as stl_to_nav_map.py does.

Usage:
    python3 scripts/pcd_to_nav_map.py --pcd ~/maps/field/prior.pcd \\
        --out ~/maps/field/nav_map --preview /tmp/nav_map.png
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np
from scipy import ndimage

PGM_OCCUPIED = 0
PGM_FREE = 254
PCD_TYPES = {'F': 'f', 'U': 'u', 'I': 'i'}


def load_pcd(path: Path) -> np.ndarray:
    """xyz (N x 3 float64) of an ascii or binary PCD."""
    with path.open('rb') as stream:
        header: dict[str, list[str]] = {}
        while True:
            line = stream.readline()
            if not line:
                raise ValueError(f'{path}: no DATA line')
            key, _, rest = line.decode('ascii').strip().partition(' ')
            if key and not key.startswith('#'):
                header[key] = rest.split()
            if key == 'DATA':
                break
        fields = header['FIELDS']
        if not {'x', 'y', 'z'} <= set(fields):
            raise ValueError(f'{path}: needs x y z fields, has {fields}')
        count = int(header['POINTS'][0])
        data = header['DATA'][0]
        if data == 'ascii':
            table = np.loadtxt(stream, ndmin=2)
            return table[:, [fields.index(axis) for axis in 'xyz']].astype(np.float64)
        if data != 'binary':
            raise ValueError(f'{path}: DATA {data} not supported (save as binary)')
        sizes = header['SIZE']
        counts = header.get('COUNT', ['1'] * len(fields))
        dtype = np.dtype([(f'{name}_{i}', f'<{PCD_TYPES[kind]}{size}', (int(n),))
                          for i, (name, kind, size, n)
                          in enumerate(zip(fields, header['TYPE'], sizes, counts))])
        records = np.frombuffer(stream.read(dtype.itemsize * count), dtype=dtype, count=count)
    columns = [records[f'{axis}_{fields.index(axis)}'][:, 0] for axis in 'xyz']
    return np.stack(columns, axis=1).astype(np.float64)


def local_floor(points: np.ndarray, origin: np.ndarray, cell: float,
                percentile: float, min_points: int) -> tuple[np.ndarray, np.ndarray]:
    """Floor height at every point: low z percentile per cell, bilinear in between."""
    ij = np.floor((points[:, :2] - origin) / cell).astype(np.int64)
    shape = ij.max(axis=0) + 1
    flat = ij[:, 0] * shape[1] + ij[:, 1]
    order = np.lexsort((points[:, 2], flat))
    flat_sorted, z_sorted = flat[order], points[order, 2]
    starts = np.flatnonzero(np.r_[True, np.diff(flat_sorted) != 0])
    lengths = np.diff(np.r_[starts, len(flat_sorted)])
    grid = np.full(shape[0] * shape[1], np.nan)
    valid = lengths >= min_points
    picks = starts + np.floor((lengths - 1) * percentile / 100.0).astype(np.int64)
    grid[flat_sorted[starts[valid]]] = z_sorted[picks[valid]]
    grid = grid.reshape(shape)
    missing = np.isnan(grid)
    if missing.all():
        raise ValueError('no floor cell has enough points')
    nearest = ndimage.distance_transform_edt(missing, return_distances=False, return_indices=True)
    grid = grid[tuple(nearest)]
    # Cell centres sit at (i + 0.5) * cell; map_coordinates samples index space.
    coords = ((points[:, :2] - origin) / cell - 0.5).T
    floor = ndimage.map_coordinates(grid, coords, order=1, mode='nearest')
    return floor, grid


def build_map(points: np.ndarray, args: argparse.Namespace) -> dict:
    res = args.resolution
    lo = points[:, :2].min(axis=0) - args.padding
    hi = points[:, :2].max(axis=0) + args.padding
    cols, rows = np.ceil((hi - lo) / res).astype(int)
    floor, floor_grid = local_floor(points, lo, args.floor_cell, args.floor_percentile,
                                    args.floor_min_points)
    height = points[:, 2] - floor
    cx = np.floor((points[:, 0] - lo[0]) / res).astype(np.int64)
    cy = np.floor((points[:, 1] - lo[1]) / res).astype(np.int64)

    def count(mask: np.ndarray) -> np.ndarray:
        grid = np.zeros((rows, cols), dtype=np.int32)
        np.add.at(grid, (cy[mask], cx[mask]), 1)
        return grid

    obstacle = (height > args.min_obstacle) & (height < args.robot_height)
    occupied = count(obstacle) >= args.min_points
    floor_seen = count(np.abs(height) <= args.min_obstacle) > 0
    radius = max(1, int(round(args.close_radius / res)))
    disk = np.hypot(*np.mgrid[-radius:radius + 1, -radius:radius + 1]) <= radius
    floor_seen = ndimage.binary_closing(floor_seen, structure=disk, border_value=0)
    candidate = floor_seen & ~occupied

    labels, _ = ndimage.label(candidate)
    sx, sy = (np.floor((np.asarray(args.spawn) - lo) / res)).astype(int)
    seed = labels[sy, sx] if 0 <= sx < cols and 0 <= sy < rows else 0
    if seed == 0:
        ys, xs = np.nonzero(candidate)
        if len(xs) == 0:
            raise ValueError('no free cell at all')
        d = np.hypot(xs - sx, ys - sy)
        if d.min() * res > 1.0:
            raise ValueError(f'no free cell within 1 m of the spawn {args.spawn}')
        seed = labels[ys[d.argmin()], xs[d.argmin()]]
    free = labels == seed
    return {'free': free, 'occupied': ~free, 'origin': lo, 'cols': int(cols), 'rows': int(rows),
            'floor_grid': floor_grid, 'obstacle_cells': int(occupied.sum()),
            'spawn_cell': (int(sx), int(sy))}


def write_map(result: dict, out_stem: Path, resolution: float, generator: dict) -> tuple[Path, Path]:
    out_stem.parent.mkdir(parents=True, exist_ok=True)
    pgm_path, yaml_path = out_stem.with_suffix('.pgm'), out_stem.with_suffix('.yaml')
    pixels = np.where(result['free'], PGM_FREE, PGM_OCCUPIED).astype(np.uint8)[::-1]
    pgm_path.write_bytes(b'P5\n%d %d\n255\n' % (result['cols'], result['rows']) + pixels.tobytes())
    origin = result['origin']
    yaml_path.write_text(
        '# Generated by scripts/pcd_to_nav_map.py; regenerate instead of editing.\n'
        f'# generator: {json.dumps(generator, sort_keys=True)}\n'
        f'image: {pgm_path.name}\n'
        'mode: trinary\n'
        f'resolution: {resolution}\n'
        f'origin: [{origin[0]:.4f}, {origin[1]:.4f}, 0.0]\n'
        'negate: 0\n'
        'occupied_thresh: 0.65\n'
        'free_thresh: 0.25\n', encoding='utf-8')
    return pgm_path, yaml_path


def write_preview(result: dict, path: Path, scale: int = 2) -> None:
    """Free white, occupied grey, spawn red (top = max y)."""
    import cv2
    img = np.full((result['rows'], result['cols'], 3), 90, dtype=np.uint8)
    img[result['free']] = (255, 255, 255)
    sx, sy = result['spawn_cell']
    img = np.ascontiguousarray(img[::-1])
    img = cv2.resize(img, None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)
    cv2.circle(img, (sx * scale, (result['rows'] - 1 - sy) * scale), 6, (0, 0, 255), -1)
    cv2.imwrite(str(path), img)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--pcd', type=Path, required=True, help='xyz PCD in the map frame')
    parser.add_argument('--out', type=Path, required=True, help='output stem, writes .pgm and .yaml')
    parser.add_argument('--spawn', type=float, nargs=2, default=(0.0, 0.0), metavar=('X', 'Y'),
                        help='a free point in the map frame (default 0 0: the LIO start)')
    parser.add_argument('--preview', type=Path, help='PNG for checking by eye')
    parser.add_argument('--resolution', type=float, default=0.05)
    parser.add_argument('--robot-height', type=float, default=0.6,
                        help='points above the local floor higher than this are ignored')
    parser.add_argument('--min-obstacle', type=float, default=0.15,
                        help='points this far above the local floor are obstacles')
    parser.add_argument('--min-points', type=int, default=2,
                        help='obstacle points a cell needs to be occupied')
    parser.add_argument('--floor-cell', type=float, default=0.25)
    parser.add_argument('--floor-percentile', type=float, default=5.0)
    parser.add_argument('--floor-min-points', type=int, default=5)
    parser.add_argument('--close-radius', type=float, default=0.2,
                        help='close unobserved floor holes up to this radius')
    parser.add_argument('--padding', type=float, default=0.5)
    args = parser.parse_args(argv)

    points = load_pcd(args.pcd.expanduser())
    points = points[np.isfinite(points).all(axis=1)]
    result = build_map(points, args)
    generator = {key: (str(value) if isinstance(value, Path) else value)
                 for key, value in vars(args).items() if key not in ('out', 'preview')}
    pgm, yaml_path = write_map(result, args.out.expanduser(), args.resolution, generator)
    free_area = result['free'].sum() * args.resolution ** 2
    floor = result['floor_grid']
    print(f'points {len(points)}  grid {result["cols"]} x {result["rows"]} @ {args.resolution} m  '
          f'origin [{result["origin"][0]:.3f}, {result["origin"][1]:.3f}]')
    print(f'free {free_area:.1f} m^2  obstacle cells {result["obstacle_cells"]}  '
          f'local floor z p5/p50/p95 {np.percentile(floor, 5):.2f}/{np.median(floor):.2f}/'
          f'{np.percentile(floor, 95):.2f} m')
    print(f'wrote {pgm} and {yaml_path}')
    if args.preview:
        write_preview(result, args.preview.expanduser())
        print(f'preview {args.preview}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
