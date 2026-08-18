#!/usr/bin/env python3
# Adapted from tools/调参/analyze_nav_bag.py in sentry_526night (superlio),
# source SHA f7997ba6f686869810d1fec0e13cf92ede226f88.

from __future__ import annotations

import argparse
import json
from collections.abc import Mapping
from dataclasses import dataclass
from typing import Final

from nav_bag_reader import (
    PATH_TOPICS,
    BagOpenError,
    collect,
    open_reader,
    report_failure,
    topic_classes,
)
from nav_report_extras import (
    command_safety_section,
    frames_section,
    render_report,
    timing_section,
)

DEFAULT_ODOMETRY_TOPIC: Final = "/localization/odometry"
DEFAULT_CLOUD_TOPIC: Final = "/localization/cloud_registered"
DEFAULT_CONTROL_TOPIC: Final = "/control/nav_cmd_vel"
DEFAULT_NONZERO_EPSILON: Final = 1e-4
ALLOWED_BACKENDS: Final = ("super_lio", "small_point_lio")


@dataclass(frozen=True, slots=True)
class TopicConfig:
    odometry: str
    cloud: str
    control: str
    nonzero_epsilon: float


@dataclass(frozen=True, slots=True)
class AnalysisSnapshot:
    bag_path: str
    counts: Mapping[str, int]
    stats: Mapping[str, Mapping[str, list[float]]]
    config: TopicConfig
    backend: str
    odometry_bag_time_ns: list[int]
    odometry_frame_pairs: list[tuple[str, str]]
    command_linear: list[float]
    command_angular: list[float]
    command_nonfinite: int


def summarize_scalar(values: list[float]):
    if not values:
        return None
    return {
        "count": len(values),
        "min": min(values),
        "max": max(values),
        "mean": sum(values) / len(values),
    }


def get_metric_values(stats, topic: str, metric: str) -> list[float]:
    return list(stats.get(topic, {}).get(metric, []))


def build_report(snapshot: AnalysisSnapshot):
    config = snapshot.config
    stats = snapshot.stats
    control_linear = get_metric_values(stats, config.control, "linear_speed")
    control_angular = [abs(value) for value in get_metric_values(stats, config.control, "angular_z")]
    odometry_angular = [abs(value) for value in get_metric_values(stats, config.odometry, "angular_z")]
    nonzero_messages = int(sum(get_metric_values(stats, config.control, "nonzero_count")))
    report = {
        "bag_path": snapshot.bag_path,
        "backend": snapshot.backend,
        "configured_topics": {
            "odometry": config.odometry,
            "cloud": config.cloud,
            "control": config.control,
        },
        "analysis_config": {"nonzero_epsilon": config.nonzero_epsilon},
        "topic_counts": {topic: int(count) for topic, count in sorted(snapshot.counts.items())},
        "command_chain": {
            config.control: {
                "linear_speed": summarize_scalar(control_linear),
                "angular_z_abs": summarize_scalar(control_angular),
                "nonzero_messages": nonzero_messages,
            }
        },
        "odometry": {
            "topic": config.odometry,
            "linear_speed": summarize_scalar(
                get_metric_values(stats, config.odometry, "linear_speed")
            ),
            "angular_z_abs": summarize_scalar(odometry_angular),
        },
        "timing": timing_section(snapshot.odometry_bag_time_ns),
        "frames": frames_section(snapshot.odometry_frame_pairs),
        "command_safety": command_safety_section(
            snapshot.command_linear,
            snapshot.command_angular,
            snapshot.command_nonfinite,
        ),
        "path_topics": {},
        "assessment": {
            "dynamic_run": nonzero_messages > 0,
            "kind": "dynamic_run" if nonzero_messages > 0 else "static_baseline",
            "messages": [],
            "warnings": [],
        },
    }

    for topic in PATH_TOPICS:
        report["path_topics"][topic] = {
            "pose_count": summarize_scalar(get_metric_values(stats, topic, "pose_count")),
            "path_length": summarize_scalar(get_metric_values(stats, topic, "path_length")),
        }

    if nonzero_messages == 0:
        report["assessment"]["messages"] = [
            "No non-zero navigation command was recorded.",
            "This bag is suitable as a static baseline only.",
        ]
    else:
        peak = max(control_linear or [0.0])
        report["assessment"]["command_peak"] = peak
        report["assessment"]["messages"] = [
            f"Control command peak on {config.control}: {peak:.3f} m/s"
        ]
    return report


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Analyze navigation rosbag data.")
    parser.add_argument("bag_path", help="Path to rosbag directory")
    parser.add_argument("--json", action="store_true", help="Emit machine-readable JSON.")
    parser.add_argument(
        "--odometry-topic", default=DEFAULT_ODOMETRY_TOPIC,
        help=f"Odometry topic (default: {DEFAULT_ODOMETRY_TOPIC}).",
    )
    parser.add_argument(
        "--cloud-topic", default=DEFAULT_CLOUD_TOPIC,
        help=f"Registered cloud topic (default: {DEFAULT_CLOUD_TOPIC}).",
    )
    parser.add_argument(
        "--control-topic", default=DEFAULT_CONTROL_TOPIC,
        help=f"Navigation control topic (default: {DEFAULT_CONTROL_TOPIC}).",
    )
    parser.add_argument(
        "--nonzero-epsilon", type=float, default=DEFAULT_NONZERO_EPSILON,
        help=f"Dynamic command threshold (default: {DEFAULT_NONZERO_EPSILON}).",
    )
    parser.add_argument(
        "--backend", choices=ALLOWED_BACKENDS, default="super_lio",
        help="Localization backend that produced the bag (default: super_lio).",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    config = TopicConfig(
        odometry=args.odometry_topic,
        cloud=args.cloud_topic,
        control=args.control_topic,
        nonzero_epsilon=args.nonzero_epsilon,
    )
    supported_topics = {config.odometry, config.cloud, config.control, *PATH_TOPICS}
    try:
        reader, topic_types = open_reader(args.bag_path)
    except BagOpenError as error:
        report_failure(error.detail)
        return 2
    classes = topic_classes(topic_types, supported_topics)
    try:
        collected = collect(reader, classes, config)
    except (RuntimeError, OSError) as error:
        report_failure(f"corrupt bag {args.bag_path}: {error}")
        return 2

    report = build_report(
        AnalysisSnapshot(
            bag_path=args.bag_path,
            counts=collected["counts"],
            stats=collected["stats"],
            config=config,
            backend=args.backend,
            odometry_bag_time_ns=collected["odometry_bag_time_ns"],
            odometry_frame_pairs=collected["odometry_frame_pairs"],
            command_linear=collected["command_linear"],
            command_angular=collected["command_angular"],
            command_nonfinite=collected["command_nonfinite"],
        )
    )
    if args.json:
        print(json.dumps(report, indent=2, sort_keys=True, ensure_ascii=False))
    else:
        print(render_report(report))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
