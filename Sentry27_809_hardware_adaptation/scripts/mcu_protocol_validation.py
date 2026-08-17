"""Strict orchestration for the source-frozen MCU protocol contract."""

from __future__ import annotations

from pathlib import Path
from typing import Final

from scripts.mcu_protocol_fixtures import crc16, validate_fixtures
from scripts.mcu_protocol_mapping import validate_mapping
from scripts.mcu_protocol_models import ProtocolSchema, ProtocolValidationError
from scripts.mcu_protocol_packets import validate_packets
from scripts.mcu_protocol_provenance import validate_provenance
from scripts.mcu_protocol_sections import parse_protocol
from scripts.mcu_protocol_yaml import YamlValue

EXPECTED_VERSION: Final = "source-schema-e53e9c4911a03324"


def _check_metadata(schema: ProtocolSchema) -> None:
    expected = (
        (
            "schema",
            schema.schema,
            "sentry-hardware-adaptation-lio-integration/mcu-protocol",
        ),
        ("schema_version", schema.schema_version, EXPECTED_VERSION),
        (
            "contract_kind",
            schema.contract_kind,
            "owner_approved_deployed_source_schema",
        ),
        ("not_firmware_binary_version", schema.not_firmware_binary_version, True),
        ("not_physical_serial_capture", schema.not_physical_serial_capture, True),
        (
            "production_live_identity_requirement",
            schema.production_live_identity_requirement,
            "Task3",
        ),
    )
    for location, actual, value in expected:
        if actual != value:
            raise ProtocolValidationError(location, f"must equal {value!r}")
    transport = schema.transport
    transport_actual = (
        transport.profile_source,
        transport.baud_rate,
        transport.flow_control,
        transport.parity,
        transport.stop_bits,
        transport.data_bits,
        transport.data_bits_status,
    )
    transport_expected = (
        "rm_vision_526/rm_serial_driver/config/serial_driver.yaml",
        115200,
        "none",
        "none",
        1,
        None,
        "unresolved",
    )
    if transport_actual != transport_expected:
        raise ProtocolValidationError(
            "transport", "must match the deployed source profile"
        )
    framing = schema.framing
    crc = framing.crc16
    framing_actual = (
        framing.byte_order,
        framing.float_format,
        framing.bool_width,
        framing.header_width,
        crc.algorithm,
        crc.init,
        crc.final_xor,
        crc.coverage,
        crc.checksum_byte_order,
    )
    framing_expected = (
        "little",
        "ieee754_binary32",
        1,
        1,
        "crc16_reflected_lookup_0x8408",
        0xFFFF,
        0,
        "all_bytes_except_final_2",
        "low_then_high",
    )
    if framing_actual != framing_expected:
        raise ProtocolValidationError("crc", "framing contract mismatch")


def validate_protocol(
    value: YamlValue, fixture_bytes: bytes, repo_root: Path
) -> ProtocolSchema:
    schema = parse_protocol(value)
    _check_metadata(schema)
    validate_provenance(schema.authority, repo_root)
    packets = validate_packets(schema.packets)
    validate_fixtures(schema, fixture_bytes, packets)
    validate_mapping(schema.hero_mapping, repo_root)
    return schema


__all__ = ["ProtocolValidationError", "crc16", "validate_protocol"]
