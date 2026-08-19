#!/usr/bin/env python3
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import yaml

from runtime_contract_spec import MODE_NAMES, TOP_LEVEL_MODE_NAMES
from runtime_contract_validation import (
    ContractParseError,
    JsonMap,
    RuntimeContractSet,
    load_contract,
    validate_control,
    validate_launch_modes,
    validate_localization,
    validate_referee,
    validate_sentry_bringup,
)
from ws_paths import WorkspacePathError, contracts_dir


def parse_arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Fail-closed validation for Sentry27 runtime contracts.",
    )
    parser.add_argument(
        "contracts_dir",
        type=Path,
        nargs="?",
        help="directory containing the contract YAML files (default: the "
             "hero2025_nav_bringup contracts resolved from the workspace root — "
             "override with SENTRY_CONTRACTS_DIR / SENTRY_WS_ROOT)",
    )
    parser.add_argument("--mode", help="launch mode to validate; the full contract set is always checked")
    return parser.parse_args()


def main() -> int:
    arguments = parse_arguments()
    if arguments.contracts_dir is not None:
        directory = arguments.contracts_dir
    else:
        try:
            directory = contracts_dir()
        except WorkspacePathError as error:
            print(f"Runtime contract validation: FAIL: {error}", file=sys.stderr)
            return 2
    paths = {
        "localization": directory / "localization.yaml",
        "control": directory / "control.yaml",
        "referee": directory / "referee.yaml",
        "launch_modes": directory / "launch_modes.yaml",
        "sentry_bringup": directory / "sentry_bringup.yaml",
    }
    loaded: dict[str, JsonMap] = {}
    for name, path in paths.items():
        try:
            loaded[name] = load_contract(path)
        except UnicodeDecodeError as error:
            print(f"{name}: invalid UTF-8 at byte {error.start}", file=sys.stderr)
            return 2
        except OSError as error:
            print(f"{name}: unable to read {path}: {error}", file=sys.stderr)
            return 2
        except yaml.YAMLError as error:
            print(f"{name}: malformed YAML: {error}", file=sys.stderr)
            return 2
        except ContractParseError as error:
            print(f"{name}.{error}", file=sys.stderr)
            return 2

    errors = [
        *validate_localization(loaded["localization"]),
        *validate_control(loaded["control"]),
        *validate_referee(loaded["referee"]),
        *validate_launch_modes(
            loaded["launch_modes"],
            RuntimeContractSet(
                localization=loaded["localization"],
                control=loaded["control"],
                referee=loaded["referee"],
                localization_path=paths["localization"],
                control_path=paths["control"],
                referee_path=paths["referee"],
            ),
        ),
        *validate_sentry_bringup(
            loaded["sentry_bringup"],
            RuntimeContractSet(
                localization=loaded["localization"],
                control=loaded["control"],
                referee=loaded["referee"],
                localization_path=paths["localization"],
                control_path=paths["control"],
                referee_path=paths["referee"],
            ),
        ),
    ]
    if (arguments.mode is not None
            and arguments.mode not in MODE_NAMES
            and arguments.mode not in TOP_LEVEL_MODE_NAMES):
        errors.append(f"mode: unsupported launch mode {arguments.mode!r}")
    if errors:
        print("Runtime contract validation: FAIL", file=sys.stderr)
        for error in errors:
            print(f"- {error}", file=sys.stderr)
        return 1
    print("Runtime contract validation: PASS")
    if arguments.mode is not None:
        print(f"Validated launch mode: {arguments.mode}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
