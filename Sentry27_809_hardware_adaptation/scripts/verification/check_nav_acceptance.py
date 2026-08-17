#!/usr/bin/env python3
# Adapted from tools/verification/check_nav_acceptance.py in sentry_526night
# (superlio), source SHA f7997ba6f686869810d1fec0e13cf92ede226f88.

from __future__ import annotations

import argparse
import json
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import TypedDict


class AcceptanceResult(TypedDict):
    passed: bool
    failures: list[str]
    warnings: list[str]


@dataclass(frozen=True, slots=True)
class ReportLoadError(Exception):
    message: str

    def __str__(self) -> str:
        return self.message


def load_report(report_path: Path):
    try:
        with report_path.open(encoding="utf-8") as handle:
            return json.load(handle)
    except FileNotFoundError as error:
        raise ReportLoadError(f"Report does not exist: {report_path}") from error
    except json.JSONDecodeError as error:
        raise ReportLoadError(
            f"Invalid JSON report {report_path}: line {error.lineno}, column {error.colno}"
        ) from error
    except OSError as error:
        raise ReportLoadError(f"Cannot read report {report_path}: {error}") from error


def evaluate_acceptance(
    report,
    expect_dynamic: bool = False,
    required_topics: list[str] | None = None,
    backend: str | None = None,
    max_command_speed: float | None = None,
) -> AcceptanceResult:
    topics = required_topics or []
    failures: list[str] = []
    warnings = list(report.get("assessment", {}).get("warnings", []))
    topic_counts = report.get("topic_counts", {})
    assessment = report.get("assessment", {})
    safety = report.get("command_safety", {})

    if expect_dynamic and not assessment.get("dynamic_run", False):
        failures.append("Dynamic navigation evidence is required, but this report is static only.")

    for topic in topics:
        if int(topic_counts.get(topic, 0)) <= 0:
            failures.append(f"Required topic missing from report: {topic}")

    if backend is not None:
        if report.get("backend") != backend:
            failures.append(
                f"Report backend '{report.get('backend')}' does not match "
                f"expected '{backend}'."
            )

    if int(safety.get("nonfinite_count", 0)) > 0:
        failures.append(
            f"Report contains {safety.get('nonfinite_count')} non-finite "
            "navigation commands."
        )

    if max_command_speed is not None:
        observed = safety.get("max_abs_linear", {}) or {}
        peak = observed.get("max")
        if peak is None:
            warnings.append("No command speed statistics in report.")
        elif peak > max_command_speed:
            failures.append(
                f"Command peak {peak:.3f} m/s exceeds the configured limit "
                f"{max_command_speed:.3f} m/s."
            )

    return {"passed": not failures, "failures": failures, "warnings": warnings}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Evaluate a structured nav replay report against minimal acceptance gates."
    )
    parser.add_argument("report_json", type=Path, help="Path to nav_analysis.json")
    parser.add_argument(
        "--expect-dynamic",
        action="store_true",
        help="Fail if the report only contains a static baseline with no non-zero nav commands.",
    )
    parser.add_argument(
        "--require-topic",
        action="append",
        default=[],
        help="Require at least one message for this topic in the report. Can be repeated.",
    )
    parser.add_argument(
        "--backend",
        choices=("super_lio", "small_point_lio"),
        help="Require the report to carry exactly this backend label.",
    )
    parser.add_argument(
        "--max-command-speed",
        type=float,
        help="Fail if the report's command peak exceeds this linear speed (m/s).",
    )
    args = parser.parse_args(argv)

    try:
        report = load_report(args.report_json)
    except ReportLoadError as error:
        print(error, file=sys.stderr)
        return 2

    try:
        result = evaluate_acceptance(
            report,
            expect_dynamic=args.expect_dynamic,
            required_topics=args.require_topic,
            backend=args.backend,
            max_command_speed=args.max_command_speed,
        )
        bag_path = report.get("bag_path", "<unknown>")
    except (AttributeError, TypeError, ValueError) as error:
        print(f"Malformed navigation report {args.report_json}: {error}", file=sys.stderr)
        return 2

    print(f"Bag: {bag_path}")
    print("Acceptance:", "PASS" if result["passed"] else "FAIL")
    if result["failures"]:
        print("Failures:")
        for failure in result["failures"]:
            print(f"  - {failure}")
    if result["warnings"]:
        print("Warnings:")
        for warning in result["warnings"]:
            print(f"  - {warning}")

    return 0 if result["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
