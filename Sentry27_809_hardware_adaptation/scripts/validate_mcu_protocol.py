#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.12"
# dependencies = ["PyYAML>=6.0"]
# ///
# How to run: uv run scripts/validate_mcu_protocol.py [--check-doc]

from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from scripts.mcu_protocol_document import render_field_map
from scripts.mcu_protocol_models import ProtocolValidationError
from scripts.mcu_protocol_validation import validate_protocol
from scripts.mcu_protocol_yaml import load_yaml


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Validate the source-frozen MCU protocol schema and fixtures"
    )
    _ = parser.add_argument(
        "--check-doc",
        action="store_true",
        help="verify docs/hardware/mcu-field-map.md is generated from the schema",
    )
    _ = parser.parse_args()
    check_doc = "--check-doc" in sys.argv[1:]
    root = Path(__file__).resolve().parents[1]
    schema_path = root / "interfaces/sentry_hardware_bridge/config/mcu_protocol.yaml"
    fixture_path = (
        root / "interfaces/sentry_hardware_bridge/test/fixtures/mcu_golden_frames.bin"
    )
    document_path = root / "docs/hardware/mcu-field-map.md"
    try:
        schema = validate_protocol(
            load_yaml(schema_path), fixture_path.read_bytes(), root
        )
        if check_doc and document_path.read_text(encoding="utf-8") != render_field_map(
            schema
        ):
            raise ProtocolValidationError(
                "docs.hardware.mcu-field-map", "document is stale"
            )
    except (OSError, ProtocolValidationError) as error:
        print(f"MCU protocol validation: FAIL: {error}", file=sys.stderr)
        return 1
    print("MCU protocol validation: PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
