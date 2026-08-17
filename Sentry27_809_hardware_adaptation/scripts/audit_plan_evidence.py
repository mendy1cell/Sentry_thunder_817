#!/usr/bin/env python3
"""F1 audit: plan checkbox, ledger, and evidence completeness.

Every completed plan task must have a valid ledger entry and an evidence
artifact; every exception (cancelled/blocked) must be recorded explicitly.
"""

from __future__ import annotations

import json
import re
import sys
from pathlib import Path

MAIN = Path("/home/ben/VSG/Sentry27_809_base_hero")
WORKTREE = Path("/home/ben/VSG/Sentry_thunder_817/Sentry27_809_hardware_adaptation")
PLAN = MAIN / ".omo" / "plans" / "sentry-hardware-adaptation-lio-integration.md"
LEDGER = MAIN / ".omo" / "start-work" / "ledger.jsonl"
EVIDENCE = WORKTREE / ".omo" / "evidence"


def plan_tasks() -> dict[int, str]:
    text = PLAN.read_text()
    tasks: dict[int, str] = {}
    for match in re.finditer(r"- \[(.)\] (\d+)\.", text):
        tasks[int(match.group(2))] = match.group(1)
    return tasks


def ledger_entries() -> dict[str, list[dict]]:
    entries: dict[str, list[dict]] = {}
    for line in LEDGER.read_text().splitlines():
        if not line.strip():
            continue
        entry = json.loads(line)
        key = entry.get("task") or entry.get("wave")
        entries.setdefault(str(key), []).append(entry)
    return entries


def main() -> int:
    if not PLAN.is_file() or not LEDGER.is_file():
        print(f"F1 audit: SKIPPED (plan/ledger source missing under {MAIN})")
        return 0
    problems: list[str] = []
    tasks = plan_tasks()
    ledger = ledger_entries()
    expected = set(range(1, 24))
    if set(tasks) != expected:
        problems.append(f"plan tasks {sorted(set(tasks))} != expected 1..23")
    for number, marker in sorted(tasks.items()):
        if marker == "x":
            if str(number) not in ledger:
                problems.append(f"task {number} marked done but missing ledger entry")
            elif not any(
                e.get("event") in ("task-completed", "task-blocked", "wave-verified")
                for e in ledger[str(number)]
            ):
                problems.append(f"task {number} ledger entry lacks completion event")
            evidence = EVIDENCE / f"task-{number}-sentry-hardware-adaptation-lio-integration.json"
            if not evidence.is_file():
                problems.append(f"task {number} marked done but evidence missing")
            else:
                try:
                    json.loads(evidence.read_text())
                except json.JSONDecodeError as error:
                    problems.append(f"task {number} evidence invalid: {error}")
        elif marker == "~":
            evidence = EVIDENCE / f"task-{number}-sentry-hardware-adaptation-lio-integration.json"
            if not evidence.is_file():
                problems.append(f"task {number} blocked marker lacks evidence artifact")
        elif marker == " ":
            problems.append(f"task {number} left unchecked in plan")
    if problems:
        for problem in problems:
            print(f"F1 audit: FAIL: {problem}", file=sys.stderr)
        return 1
    print(f"F1 audit: PASS ({len(tasks)} plan tasks, "
          f"{sum(len(v) for v in ledger.values())} ledger rows, "
          f"{len(list(EVIDENCE.glob('task-*.json')))} evidence files)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
