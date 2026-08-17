"""Strict parser from recursive YAML values to protocol models."""

from __future__ import annotations

from typing import TypeVar

from scripts.mcu_protocol_models import (
    AbiProbe,
    Authority,
    Direction,
    Field,
    FieldSource,
    FixtureRole,
    MappingStatus,
    Packet,
    ProtocolValidationError,
    Scalar,
    SourceFile,
    Validity,
    WireType,
)
from scripts.mcu_protocol_yaml import (
    YamlValue,
    as_boolean,
    as_integer,
    as_mapping,
    as_number,
    as_optional_integer,
    as_sequence,
    as_string,
    reject_unknown,
    require,
)

EnumValue = TypeVar("EnumValue", Direction, FixtureRole, MappingStatus, WireType)


def parse_enum(
    enum_type: type[EnumValue], value: YamlValue, location: str
) -> EnumValue:
    raw = as_string(value, location)
    try:
        return enum_type(raw)
    except ValueError as error:
        raise ProtocolValidationError(location, f"unsupported value {raw!r}") from error


def _strings(value: YamlValue, location: str) -> tuple[str, ...]:
    return tuple(
        as_string(item, f"{location}[]") for item in as_sequence(value, location)
    )


def _source_file(name: str, value: YamlValue) -> SourceFile:
    location = f"authority.source_files.{name}"
    record = as_mapping(value, location)
    reject_unknown(record, {"path", "sha256"}, location)
    return SourceFile(
        name=name,
        path=as_string(require(record, "path", location), f"{location}.path"),
        sha256=as_string(require(record, "sha256", location), f"{location}.sha256"),
    )


def parse_authority(value: YamlValue) -> Authority:
    location = "authority"
    record = as_mapping(value, location)
    keys = {
        "manifest",
        "manifest_task",
        "authoritative_commit",
        "owner_assertion",
        "source_files",
        "abi_probe",
    }
    reject_unknown(record, keys, location)
    sources = as_mapping(
        require(record, "source_files", location), f"{location}.source_files"
    )
    reject_unknown(
        sources,
        {"packet.hpp", "crc.cpp", "rm_serial_driver.cpp"},
        f"{location}.source_files",
    )
    probe = as_mapping(require(record, "abi_probe", location), f"{location}.abi_probe")
    probe_keys = {
        "trees",
        "compiler",
        "host_bool_size",
        "bit_order",
        "identical_output",
        "source_edits",
    }
    reject_unknown(probe, probe_keys, f"{location}.abi_probe")
    return Authority(
        manifest=as_string(
            require(record, "manifest", location), f"{location}.manifest"
        ),
        manifest_task=as_integer(
            require(record, "manifest_task", location), f"{location}.manifest_task"
        ),
        authoritative_commit=as_string(
            require(record, "authoritative_commit", location),
            f"{location}.authoritative_commit",
        ),
        owner_assertion=as_string(
            require(record, "owner_assertion", location), f"{location}.owner_assertion"
        ),
        source_files=tuple(
            _source_file(name, require(sources, name, f"{location}.source_files"))
            for name in sources
        ),
        abi_probe=AbiProbe(
            trees=_strings(
                require(probe, "trees", f"{location}.abi_probe"),
                f"{location}.abi_probe.trees",
            ),
            compiler=as_string(
                require(probe, "compiler", location), f"{location}.abi_probe.compiler"
            ),
            host_bool_size=as_integer(
                require(probe, "host_bool_size", location),
                f"{location}.abi_probe.host_bool_size",
            ),
            bit_order=as_string(
                require(probe, "bit_order", location), f"{location}.abi_probe.bit_order"
            ),
            identical_output=as_boolean(
                require(probe, "identical_output", location),
                f"{location}.abi_probe.identical_output",
            ),
            source_edits=as_boolean(
                require(probe, "source_edits", location),
                f"{location}.abi_probe.source_edits",
            ),
        ),
    )


def _validity(value: YamlValue, location: str) -> Validity:
    record = as_mapping(value, location)
    reject_unknown(record, {"allowed", "min", "max", "finite"}, location)
    allowed_raw = record.get("allowed")
    allowed: tuple[Scalar, ...] | None = None
    if allowed_raw is not None:
        allowed = tuple(
            parse_scalar(item, f"{location}.allowed[]")
            for item in as_sequence(allowed_raw, f"{location}.allowed")
        )
    minimum = (
        None if "min" not in record else as_number(record["min"], f"{location}.min")
    )
    maximum = (
        None if "max" not in record else as_number(record["max"], f"{location}.max")
    )
    finite = (
        None
        if "finite" not in record
        else as_boolean(record["finite"], f"{location}.finite")
    )
    return Validity(allowed=allowed, minimum=minimum, maximum=maximum, finite=finite)


def parse_scalar(value: YamlValue, location: str) -> Scalar:
    if isinstance(value, list | dict):
        raise ProtocolValidationError(location, "must be a scalar")
    return value


def _field(value: YamlValue, packet_name: str) -> Field:
    record = as_mapping(value, f"{packet_name}.fields[]")
    name = as_string(
        require(record, "name", packet_name), f"{packet_name}.fields[].name"
    )
    location = f"{packet_name}.{name}"
    keys = {
        "name",
        "offset",
        "width",
        "type",
        "signed",
        "endian",
        "scale",
        "unit",
        "validity",
        "source",
        "bit_offset",
        "bit_width",
    }
    reject_unknown(record, keys, location)
    source = as_mapping(require(record, "source", location), f"{location}.source")
    reject_unknown(source, {"symbol", "path"}, f"{location}.source")
    return Field(
        name=name,
        offset=as_integer(require(record, "offset", location), f"{location}.offset"),
        width=as_integer(require(record, "width", location), f"{location}.width"),
        wire_type=parse_enum(
            WireType, require(record, "type", location), f"{location}.type"
        ),
        signed=as_boolean(require(record, "signed", location), f"{location}.signed"),
        endian=as_string(require(record, "endian", location), f"{location}.endian"),
        scale=as_number(require(record, "scale", location), f"{location}.scale"),
        unit=as_string(require(record, "unit", location), f"{location}.unit"),
        validity=_validity(
            require(record, "validity", location), f"{location}.validity"
        ),
        source=FieldSource(
            symbol=as_string(
                require(source, "symbol", location), f"{location}.source.symbol"
            ),
            path=as_string(
                require(source, "path", location), f"{location}.source.path"
            ),
        ),
        bit_offset=as_optional_integer(
            record.get("bit_offset"), f"{location}.bit_offset"
        ),
        bit_width=as_optional_integer(record.get("bit_width"), f"{location}.bit_width"),
    )


def parse_packet(value: YamlValue) -> Packet:
    record = as_mapping(value, "packets[]")
    name = as_string(require(record, "name", "packets[]"), "packets[].name")
    keys = {
        "name",
        "direction",
        "header",
        "length",
        "source_symbol",
        "source_path",
        "fields",
    }
    reject_unknown(record, keys, name)
    return Packet(
        name=name,
        direction=parse_enum(
            Direction, require(record, "direction", name), f"{name}.direction"
        ),
        header=as_integer(require(record, "header", name), f"{name}.header"),
        length=as_integer(require(record, "length", name), f"{name}.length"),
        source_symbol=as_string(
            require(record, "source_symbol", name), f"{name}.source_symbol"
        ),
        source_path=as_string(
            require(record, "source_path", name), f"{name}.source_path"
        ),
        fields=tuple(
            _field(item, name)
            for item in as_sequence(require(record, "fields", name), f"{name}.fields")
        ),
    )
