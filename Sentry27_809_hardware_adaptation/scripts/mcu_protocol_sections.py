"""Strict top-level, transport, and framing protocol parsing."""

from __future__ import annotations

from scripts.mcu_protocol_fixture_parser import parse_fixtures
from scripts.mcu_protocol_mapping_parser import parse_hero_mapping
from scripts.mcu_protocol_models import CrcSpec, Framing, ProtocolSchema, Transport
from scripts.mcu_protocol_parser import parse_authority, parse_packet
from scripts.mcu_protocol_yaml import (
    YamlValue,
    as_boolean,
    as_integer,
    as_mapping,
    as_optional_integer,
    as_sequence,
    as_string,
    reject_unknown,
    require,
)


def _transport(value: YamlValue) -> Transport:
    location = "transport"
    record = as_mapping(value, location)
    keys = {
        "profile_source",
        "baud_rate",
        "flow_control",
        "parity",
        "stop_bits",
        "data_bits",
        "data_bits_status",
    }
    reject_unknown(record, keys, location)
    return Transport(
        profile_source=as_string(
            require(record, "profile_source", location),
            f"{location}.profile_source",
        ),
        baud_rate=as_integer(
            require(record, "baud_rate", location), f"{location}.baud_rate"
        ),
        flow_control=as_string(
            require(record, "flow_control", location),
            f"{location}.flow_control",
        ),
        parity=as_string(require(record, "parity", location), f"{location}.parity"),
        stop_bits=as_integer(
            require(record, "stop_bits", location), f"{location}.stop_bits"
        ),
        data_bits=as_optional_integer(record.get("data_bits"), f"{location}.data_bits"),
        data_bits_status=as_string(
            require(record, "data_bits_status", location),
            f"{location}.data_bits_status",
        ),
    )


def _framing(value: YamlValue) -> Framing:
    location = "framing"
    record = as_mapping(value, location)
    reject_unknown(
        record,
        {"byte_order", "float_format", "bool_width", "header_width", "crc16"},
        location,
    )
    crc = as_mapping(require(record, "crc16", location), f"{location}.crc16")
    reject_unknown(
        crc,
        {"algorithm", "init", "final_xor", "coverage", "checksum_byte_order"},
        f"{location}.crc16",
    )
    return Framing(
        byte_order=as_string(
            require(record, "byte_order", location), f"{location}.byte_order"
        ),
        float_format=as_string(
            require(record, "float_format", location),
            f"{location}.float_format",
        ),
        bool_width=as_integer(
            require(record, "bool_width", location), f"{location}.bool_width"
        ),
        header_width=as_integer(
            require(record, "header_width", location),
            f"{location}.header_width",
        ),
        crc16=CrcSpec(
            algorithm=as_string(require(crc, "algorithm", location), "crc.algorithm"),
            init=as_integer(require(crc, "init", location), "crc.init"),
            final_xor=as_integer(require(crc, "final_xor", location), "crc.final_xor"),
            coverage=as_string(require(crc, "coverage", location), "crc.coverage"),
            checksum_byte_order=as_string(
                require(crc, "checksum_byte_order", location),
                "crc.checksum_byte_order",
            ),
        ),
    )


def parse_protocol(value: YamlValue) -> ProtocolSchema:
    record = as_mapping(value, "schema")
    keys = {
        "schema",
        "schema_version",
        "contract_kind",
        "not_firmware_binary_version",
        "not_physical_serial_capture",
        "production_live_identity_requirement",
        "authority",
        "transport",
        "framing",
        "packets",
        "fixtures",
        "hero_mapping",
    }
    reject_unknown(record, keys, "schema")
    return ProtocolSchema(
        schema=as_string(require(record, "schema", "schema"), "schema.schema"),
        schema_version=as_string(
            require(record, "schema_version", "schema"),
            "schema_version",
        ),
        contract_kind=as_string(
            require(record, "contract_kind", "schema"),
            "schema.contract_kind",
        ),
        not_firmware_binary_version=as_boolean(
            require(record, "not_firmware_binary_version", "schema"),
            "schema.not_firmware_binary_version",
        ),
        not_physical_serial_capture=as_boolean(
            require(record, "not_physical_serial_capture", "schema"),
            "schema.not_physical_serial_capture",
        ),
        production_live_identity_requirement=as_string(
            require(record, "production_live_identity_requirement", "schema"),
            "schema.production_live_identity_requirement",
        ),
        authority=parse_authority(require(record, "authority", "schema")),
        transport=_transport(require(record, "transport", "schema")),
        framing=_framing(require(record, "framing", "schema")),
        packets=tuple(
            parse_packet(item)
            for item in as_sequence(require(record, "packets", "schema"), "packets")
        ),
        fixtures=parse_fixtures(require(record, "fixtures", "schema")),
        hero_mapping=parse_hero_mapping(require(record, "hero_mapping", "schema")),
    )
