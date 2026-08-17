#!/usr/bin/env python3
"""Report-section builders for the navigation bag analyzer: timing gaps,
odometry frame ownership, and command-safety statistics."""

from __future__ import annotations

from typing import Final

SECONDS_PER_NS: Final = 1e-9


def summarize(values: list[float]):
    if not values:
        return None
    return {
        "count": len(values),
        "min": min(values),
        "max": max(values),
        "mean": sum(values) / len(values),
    }


def timing_section(bag_time_ns: list[int]):
    """Inter-message receive intervals for the odometry topic."""
    gaps: list[float] = []
    for index in range(1, len(bag_time_ns)):
        gap_ns = bag_time_ns[index] - bag_time_ns[index - 1]
        if gap_ns >= 0:
            gaps.append(float(gap_ns) * SECONDS_PER_NS)
    summary = summarize(gaps)
    return {
        "odometry_receive_intervals_seconds": summary,
        "max_gap_seconds": (summary or {}).get("max"),
    }


def frames_section(pairs: list[tuple[str, str]]):
    """Distinct odometry (frame_id, child_frame_id) pairs observed."""
    distinct = sorted({(frame or "", child or "") for frame, child in pairs})
    return {
        "odometry_frame_pairs": [
            {"frame_id": frame, "child_frame_id": child}
            for frame, child in distinct
        ]
    }


def command_safety_section(
    linear: list[float],
    angular: list[float],
    nonfinite_count: int,
):
    """Command finiteness and boundedness statistics."""
    steps_linear: list[float] = []
    steps_angular: list[float] = []
    for index in range(1, len(linear)):
        steps_linear.append(abs(linear[index] - linear[index - 1]))
    for index in range(1, len(angular)):
        steps_angular.append(abs(angular[index] - angular[index - 1]))
    return {
        "nonfinite_count": nonfinite_count,
        "max_abs_linear": summarize([abs(value) for value in linear]),
        "max_abs_angular": summarize([abs(value) for value in angular]),
        "max_step_linear": summarize(steps_linear),
        "max_step_angular": summarize(steps_angular),
    }


def format_scalar_summary(label: str, summary, unit: str = "") -> str:
    if not summary:
        return f"{label}: no data"
    unit_suffix = f" {unit}" if unit else ""
    return (
        f"{label}: count={summary['count']} "
        f"min={summary['min']:.3f}{unit_suffix} "
        f"max={summary['max']:.3f}{unit_suffix} "
        f"mean={summary['mean']:.3f}{unit_suffix}"
    )




def render_report(report) -> str:
    """Human-readable summary of a navigation analysis report."""

    topics = report["configured_topics"]
    lines = [f"Bag: {report['bag_path']}", f"Backend: {report['backend']}", "", "Configured topics:"]
    lines.extend(f"  {name}: {topic}" for name, topic in topics.items())
    lines.extend(["", "Topic counts:"])
    lines.extend(
        f"  {topic}: {count}" for topic, count in report["topic_counts"].items()
    )
    timing = report["timing"]["odometry_receive_intervals_seconds"]
    lines.extend(["", "Timing:"])
    lines.append(
        format_scalar_summary(
            "  odometry receive interval", timing, "s"
        )
    )
    lines.extend(["", "Odometry frames:"])
    for pair in report["frames"]["odometry_frame_pairs"]:
        lines.append(
            f"  {pair['frame_id']} -> {pair['child_frame_id']}"
        )
    safety = report["command_safety"]
    lines.extend(["", "Command safety:"])
    lines.append(f"  nonfinite commands: {safety['nonfinite_count']}")
    lines.append(
        format_scalar_summary("  max |linear|", safety["max_abs_linear"], "m/s")
    )
    lines.append(
        format_scalar_summary("  max |angular|", safety["max_abs_angular"], "rad/s")
    )
    lines.extend(["", "Command chain:"])
    control_topic = topics["control"]
    control = report["command_chain"][control_topic]
    lines.append(
        format_scalar_summary(f"  {control_topic} linear", control["linear_speed"], "m/s")
    )
    lines.append(
        format_scalar_summary(
            f"  {control_topic} angular", control["angular_z_abs"], "rad/s"
        )
    )
    lines.append(f"  {control_topic} nonzero messages: {control['nonzero_messages']}")
    lines.extend(["", "Odometry:"])
    lines.append(
        format_scalar_summary(
            f"  {topics['odometry']} linear", report["odometry"]["linear_speed"], "m/s"
        )
    )
    lines.append(
        format_scalar_summary(
            f"  {topics['odometry']} angular",
            report["odometry"]["angular_z_abs"],
            "rad/s",
        )
    )
    lines.extend(["", "Path topics:"])
    for topic in PATH_TOPICS:
        entry = report["path_topics"][topic]
        lines.append(format_scalar_summary(f"  {topic} pose count", entry["pose_count"]))
        lines.append(
            format_scalar_summary(f"  {topic} path length", entry["path_length"], "m")
        )
    lines.extend(["", "Assessment:"])
    lines.extend(f"  {message}" for message in report["assessment"]["messages"])
    lines.extend(
        f"  Warning: {warning}" for warning in report["assessment"]["warnings"]
    )
    return "\n".join(lines)


