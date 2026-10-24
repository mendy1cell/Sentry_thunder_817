#!/usr/bin/env python3
"""Turn a navigation rosbag into one self-contained HTML report with charts.

    python3 scripts/nav_report.py BAG_DIR [-o report.html] [--map maps/x.yaml]
        [--prior-pcd file.pcd] [--json-out run.json] [--from-json run.json]
        [--gt-align-window S] [--gt-origin X Y YAW] [--gt-entity NAME] [--no-gt]

Record the bag with scripts/nav_record.sh (``--ground-truth`` adds the Gazebo pose of
the robot; the report then shows the estimate's error against it). ``--from-json`` skips ROS entirely
(re-render a saved run, or render data produced by a simulator). Exit codes:
0 ok, 2 bad or missing bag / input.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import tempfile
from pathlib import Path

SCRIPTS_DIR = Path(__file__).resolve().parent
REPO_ROOT = SCRIPTS_DIR.parent
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from nav_viz import __version__  # noqa: E402
from nav_viz.map_layers import MapLayer, MapLayerError, load_occupancy_map, load_pcd_density  # noqa: E402
from nav_viz.model import (  # noqa: E402
    GT_ALIGN_WINDOW,
    GT_DEFAULT_ENTITY,
    RunData,
    apply_ground_truth,
    summarize,
)
from nav_viz.render import DEFAULT_MAX_POINTS, render_html  # noqa: E402


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Render a navigation run (rosbag2) as a self-contained HTML report.")
    parser.add_argument("bag", nargs="?", help="rosbag2 directory (mcap or sqlite3)")
    parser.add_argument("-o", "--output", help="HTML output (default: reports/nav/<bag name>.html)")
    parser.add_argument("--map", dest="map_yaml", help="nav2 map yaml (pgm) drawn behind the trajectory")
    parser.add_argument("--prior-pcd", help="prior map PCD drawn as top-down density behind the trajectory")
    parser.add_argument("--json-out", help="also write the extracted run data as JSON")
    parser.add_argument("--from-json", help="render from a run JSON; no ROS and no bag needed")
    parser.add_argument("--title", help="report title (default: bag directory name)")
    parser.add_argument("--max-plot-points", type=int, default=DEFAULT_MAX_POINTS,
                        help=f"max points per plotted series (default {DEFAULT_MAX_POINTS})")
    gt = parser.add_argument_group(
        "simulator ground truth",
        "Only used when the bag has the truth topic recorded by nav_record.sh --ground-truth. "
        "The truth is in the Gazebo world frame and is aligned to the map frame automatically.")
    gt.add_argument("--gt-align-window", type=float, metavar="S", default=None,
                    help=f"seconds from the first usable sample used to align world->map (default {GT_ALIGN_WINDOW:g}); "
                         "assumes the node's pose is correct in that window")
    gt.add_argument("--gt-origin", nargs=3, type=float, metavar=("X", "Y", "YAW"), default=None,
                    help="explicit world->map: pose of the map frame in the Gazebo world (x m, y m, yaw rad), "
                         "e.g. the spawn pose when map = start pose; skips the automatic alignment")
    gt.add_argument("--gt-entity", metavar="NAME", default=GT_DEFAULT_ENTITY,
                    help=f"Gazebo entity name of the robot in the truth topic (default {GT_DEFAULT_ENTITY})")
    gt.add_argument("--no-gt", action="store_true", help="ignore a recorded ground truth")
    parser.add_argument("--version", action="version", version=f"nav_report {__version__}")
    return parser


def fail(detail: str) -> int:
    print(f"nav report: FAIL: {detail}", file=sys.stderr)
    return 2


def write_atomic(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(dir=path.parent, prefix=f".{path.name}.", suffix=".tmp")
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as handle:
            handle.write(text)
        os.replace(tmp, path)
    except BaseException:
        Path(tmp).unlink(missing_ok=True)
        raise


def load_layers(args: argparse.Namespace) -> list[MapLayer]:
    layers: list[MapLayer] = []
    for label, path, loader in (("--prior-pcd", args.prior_pcd, load_pcd_density),
                                ("--map", args.map_yaml, load_occupancy_map)):
        if not path:
            continue
        try:
            layers.append(loader(path))
        except MapLayerError as error:
            print(f"nav report: warning: {label} layer skipped: {error}", file=sys.stderr)
    return layers


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.max_plot_points < 16:
        return fail("--max-plot-points must be at least 16")
    if args.gt_align_window is not None and not (math.isfinite(args.gt_align_window) and args.gt_align_window > 0):
        return fail("--gt-align-window must be a positive number of seconds")
    if args.gt_origin is not None and not all(math.isfinite(v) for v in args.gt_origin):
        return fail("--gt-origin X Y YAW must be finite numbers")
    gt_window = args.gt_align_window if args.gt_align_window is not None else GT_ALIGN_WINDOW
    gt_origin = tuple(args.gt_origin) if args.gt_origin is not None else None

    if args.from_json:
        if args.bag:
            print("nav report: note: --from-json given, the bag argument is ignored", file=sys.stderr)
        try:
            run = RunData.from_dict(json.loads(Path(args.from_json).read_text(encoding="utf-8")))
        except (OSError, ValueError, TypeError, KeyError, IndexError) as error:
            return fail(f"cannot read run json {args.from_json}: {error}")
        name = Path(args.from_json).stem
        if args.no_gt:  # drops the series and every note/event derived from it
            run.ground_truth, run.gt_info = [], {}
            apply_ground_truth(run)
        elif run.ground_truth and (args.gt_align_window is not None or gt_origin or run.gt_alignment is None):
            apply_ground_truth(run, gt_window, gt_origin)  # type: ignore[arg-type]
    else:
        if not args.bag:
            return fail("BAG_DIR is required (or use --from-json)")
        if not Path(args.bag).is_dir():
            return fail(f"bag path does not exist or is not a directory: {args.bag}")
        from nav_viz.extract import ExtractError, extract_run  # lazy: needs ROS 2

        try:
            run = extract_run(args.bag, gt_entity=args.gt_entity, gt_window=gt_window,
                              gt_origin=gt_origin, use_gt=not args.no_gt)  # type: ignore[arg-type]
        except ExtractError as error:
            return fail(str(error))
        name = Path(args.bag.rstrip("/")).name or "bag"
    if args.title:
        run.title = args.title

    out = Path(args.output) if args.output else REPO_ROOT / "reports" / "nav" / f"{name}.html"
    try:
        if args.json_out:
            write_atomic(Path(args.json_out), json.dumps(run.to_dict(), allow_nan=True))
        layers = load_layers(args)
        html_text = render_html(run, layers, max_points=args.max_plot_points)
        write_atomic(out, html_text)
        summary_path = out.with_suffix(".summary.json")
        write_atomic(summary_path, json.dumps(summarize(run.sanitized()), indent=2, allow_nan=False) + "\n")
    except OSError as error:
        return fail(f"cannot write output: {error}")

    print(f"nav report: wrote {out} ({len(html_text) / 1e6:.2f} MB)")
    print(f"nav report: wrote {summary_path}")
    if args.json_out:
        print(f"nav report: wrote {args.json_out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
