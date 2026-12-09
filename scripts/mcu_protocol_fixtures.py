"""Typed decoding and validity checks for MCU golden fixtures."""

from __future__ import annotations

import hashlib
import math
from collections.abc import Callable
from typing import Final

from scripts.mcu_protocol_models import (
    Field,
    FixtureRole,
    Packet,
    ProtocolSchema,
    ProtocolValidationError,
    Scalar,
    WireType,
)


def crc16(data: bytes | bytearray) -> int:
    checksum = 0xFFFF
    for byte in data:
        checksum ^= byte
        for _ in range(8):
            checksum = (checksum >> 1) ^ 0x8408 if checksum & 1 else checksum >> 1
    return checksum & 0xFFFF


def _float32(frame: bytes, offset: int) -> float:
    bits = int.from_bytes(frame[offset : offset + 4], "little")
    sign = -1.0 if bits & 0x80000000 else 1.0
    exponent = (bits >> 23) & 0xFF
    fraction = bits & 0x7FFFFF
    if exponent == 0xFF:
        return math.copysign(math.inf, sign) if fraction == 0 else math.nan
    if exponent == 0:
        return math.copysign(math.ldexp(fraction, -149), sign)
    return math.copysign(math.ldexp((1 << 23) + fraction, exponent - 150), sign)


def _decode_bitfield(frame: bytes, field: Field) -> int:
    if field.bit_offset is None or field.bit_width is None:
        raise ProtocolValidationError(field.name, "bitfield range is missing")
    return (frame[field.offset] >> field.bit_offset) & ((1 << field.bit_width) - 1)


def _decode_byte(frame: bytes, field: Field) -> int:
    return frame[field.offset]


def _decode_uint16(frame: bytes, field: Field) -> int:
    return int.from_bytes(frame[field.offset : field.offset + 2], "little")


def _decode_uint32(frame: bytes, field: Field) -> int:
    return int.from_bytes(frame[field.offset : field.offset + 4], "little")


def _decode_float32(frame: bytes, field: Field) -> float:
    return _float32(frame, field.offset)


FieldDecoder = Callable[[bytes, Field], bool | int | float]
DECODERS: Final[dict[WireType, FieldDecoder]] = {
    WireType.BITFIELD: _decode_bitfield,
    WireType.UINT8: _decode_byte,
    WireType.BOOL: _decode_byte,
    WireType.UINT16: _decode_uint16,
    WireType.UINT32: _decode_uint32,
    WireType.CRC16: _decode_uint16,
    WireType.FLOAT32: _decode_float32,
}


def _decode(frame: bytes, field: Field) -> bool | int | float:
    return DECODERS[field.wire_type](frame, field)


def _validity(value: bool | float, location: str, field: Field) -> None:
    validity = field.validity
    if field.wire_type is WireType.BOOL and value not in (0, 1):
        raise ProtocolValidationError(location, "bool must decode as exact 0 or 1")
    if validity.finite is True and (
        not isinstance(value, float) or not math.isfinite(value)
    ):
        raise ProtocolValidationError(location, "must be finite")
    if validity.allowed is not None and value not in validity.allowed:
        raise ProtocolValidationError(location, f"must be one of {validity.allowed!r}")
    if validity.minimum is not None and value < validity.minimum:
        raise ProtocolValidationError(location, f"must be >= {validity.minimum}")
    if validity.maximum is not None and value > validity.maximum:
        raise ProtocolValidationError(location, f"must be <= {validity.maximum}")


def _watchdog(value: bool | float, location: str) -> None:
    if not isinstance(value, float) or not math.isfinite(value):
        raise ProtocolValidationError(location, "must be exact finite +0.0")
    if value != 0.0 or math.copysign(1.0, value) < 0:
        raise ProtocolValidationError(location, "must be exact finite +0.0")


def _expected_map(expected: tuple[tuple[str, Scalar], ...]) -> dict[str, Scalar]:
    return dict(expected)


def validate_fixtures(
    schema: ProtocolSchema,
    container: bytes,
    packets: dict[str, Packet],
) -> None:
    fixtures = schema.fixtures
    expected_container = (
        "common/sentry_hardware_bridge/test/fixtures/mcu_golden_frames.bin"
    )
    if fixtures.container != expected_container:
        raise ProtocolValidationError(
            "fixtures.container", f"must equal {expected_container}"
        )
    cursor = 0
    names: set[str] = set()
    roles: set[tuple[str, FixtureRole]] = set()
    covered: set[str] = set()
    for item in fixtures.index:
        if item.name in names:
            raise ProtocolValidationError(
                f"fixture.{item.name}.name", "fixture names must be unique"
            )
        names.add(item.name)
        role_key = (item.packet, item.role)
        if role_key in roles:
            raise ProtocolValidationError(
                f"fixture.{item.name}.role", "packet role must be unique"
            )
        roles.add(role_key)
        packet = packets.get(item.packet)
        if packet is None:
            raise ProtocolValidationError(
                f"fixture.{item.name}.packet", "unknown packet"
            )
        if item.length != packet.length:
            raise ProtocolValidationError(
                f"fixture.{item.name}.length", f"must equal {packet.length}"
            )
        if item.offset != cursor or cursor + item.length > len(container):
            raise ProtocolValidationError(
                f"fixture.{item.name}.offset", "must be contiguous and in bounds"
            )
        frame = container[cursor : cursor + item.length]
        if frame[0] != packet.header:
            raise ProtocolValidationError(
                f"fixture.{item.name}.header", "header mismatch"
            )
        if item.schema_version != schema.schema_version:
            raise ProtocolValidationError(
                f"fixture.{item.name}.schema_version", "version mismatch"
            )
        if item.sha256 != hashlib.sha256(frame).hexdigest():
            raise ProtocolValidationError(
                f"fixture.{item.name}.sha256", "slice digest mismatch"
            )
        if crc16(frame[:-2]) != int.from_bytes(frame[-2:], "little"):
            raise ProtocolValidationError(
                f"fixture.{item.name}.crc", "checksum mismatch"
            )
        fields = {field.name: field for field in packet.fields}
        expected = _expected_map(item.expected)
        required = set(fields) - {"header", "checksum", "reserved"}
        if set(expected) != required:
            raise ProtocolValidationError(
                f"fixture.{item.name}.expected", "must cover every payload field"
            )
        for field_name, expected_value in expected.items():
            field = fields[field_name]
            decoded = _decode(frame, field)
            location = f"fixture.{item.name}.{field_name}"
            _validity(decoded, location, field)
            if item.role is FixtureRole.WATCHDOG_ZERO:
                _watchdog(decoded, location)
            if decoded != expected_value:
                raise ProtocolValidationError(
                    location, f"expected {expected_value!r}, got {decoded!r}"
                )
        if item.role is FixtureRole.NONZERO:
            covered.add(item.packet)
        cursor += item.length
    if cursor != len(container):
        raise ProtocolValidationError(
            "fixtures.index", "must cover the entire container"
        )
    if covered != set(packets):
        raise ProtocolValidationError(
            "fixtures.index", "must include one nonzero frame per packet"
        )
    if fixtures.container_sha256 != hashlib.sha256(container).hexdigest():
        raise ProtocolValidationError(
            "fixtures.container_sha256", "container digest mismatch"
        )
