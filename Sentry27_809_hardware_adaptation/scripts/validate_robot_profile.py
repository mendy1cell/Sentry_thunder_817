#!/usr/bin/env python3
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import yaml

from robot_profile_validation import validate_profile


def parse_arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Fail-closed validation for versioned Sentry27 hardware profiles.",
    )
    parser.add_argument("profile", type=Path, help="YAML profile to validate for production use")
    return parser.parse_args()


def main() -> int:
    arguments = parse_arguments()
    try:
        loaded = yaml.safe_load(arguments.profile.read_text(encoding="utf-8"))
    except OSError as error:
        print(f"profile: unable to read {arguments.profile}: {error}", file=sys.stderr)
        return 2
    except yaml.YAMLError as error:
        print(f"profile: malformed YAML: {error}", file=sys.stderr)
        return 2
    if not isinstance(loaded, dict):
        print("profile: root must be a mapping", file=sys.stderr)
        return 2
    errors = validate_profile(loaded, arguments.profile)
    if errors:
        print("Profile validation: FAIL", file=sys.stderr)
        for error in errors:
            print(f"- {error}", file=sys.stderr)
        return 1
    print("Profile validation: PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
