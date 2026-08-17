"""Exact packet layout and field validation for the MCU contract."""

from __future__ import annotations

from typing import Final

from scripts.mcu_protocol_models import Field, Packet, ProtocolValidationError, WireType
from scripts.mcu_protocol_provenance import APPROVED_PATHS

EXPECTED_PACKETS: Final = {
    "vision_state": (0x5A, 28, "rm_serial_driver::ReceivePacketVision"),
    "gimbal_state": (0x5E, 24, "rm_serial_driver::ReceivePacketGimbalState"),
    "all_robot_hp": (0x5B, 35, "rm_serial_driver::ReceivePacketAllRobotHP"),
    "game_status": (0x5C, 6, "rm_serial_driver::ReceivePacketGameStatus"),
    "robot_status": (0x5D, 10, "rm_serial_driver::ReceivePacketRobotStatus"),
    "vision_target": (0xA5, 52, "rm_serial_driver::SendPacketVision"),
    "chassis_twist": (0xA4, 27, "rm_serial_driver::SendPacketTwist"),
    "rune_command": (0xA6, 24, "rm_serial_driver::SendPacketRune"),
    "robot_control": (0xA3, 8, "rm_serial_driver::SendPacketRobotControl"),
}
TYPE_RULES: Final = {
    WireType.UINT8: (1, False, "not_applicable"),
    WireType.UINT16: (2, False, "little"),
    WireType.FLOAT32: (4, True, "little"),
    WireType.BOOL: (1, False, "not_applicable"),
    WireType.BITFIELD: (1, False, "not_applicable"),
    WireType.CRC16: (2, False, "little"),
}
ANGULAR: Final = {
    "roll",
    "pitch",
    "yaw",
    "yaw_diff",
    "pitch_diff",
    "small_yaw_abs",
    "big_yaw_abs",
    "small_yaw_rel",
}
LINEAR: Final = {
    "aim_x",
    "aim_y",
    "aim_z",
    "x",
    "y",
    "z",
    "r1",
    "r2",
    "dz",
    "dz2",
    "distance",
}
VELOCITY: Final = {"linear_x", "linear_y", "linear_z", "vx", "vy", "vz"}
ANGULAR_VELOCITY: Final = {
    "angular_x",
    "angular_y",
    "angular_z",
    "v_yaw",
    "chassis_spin_vel",
}


def _expected_unit(field: Field) -> str | None:
    if field.name in ANGULAR:
        return "rad"
    if field.name in LINEAR:
        return "m"
    if field.name in VELOCITY:
        return "m/s"
    if field.name in ANGULAR_VELOCITY:
        return "rad/s"
    return None


def _check_field(
    packet: Packet, field: Field, occupied: dict[tuple[int, int], str]
) -> None:
    location = f"{packet.name}.{field.name}"
    width, signed, endian = TYPE_RULES[field.wire_type]
    for key, actual, expected in (
        ("width", field.width, width),
        ("signed", field.signed, signed),
        ("endian", field.endian, endian),
        ("scale", field.scale, 1.0),
    ):
        if actual != expected:
            raise ProtocolValidationError(
                f"{location}.{key}", f"must equal {expected!r}"
            )
    unit = _expected_unit(field)
    if unit is not None and field.unit != unit:
        raise ProtocolValidationError(f"{location}.unit", f"must equal {unit}")
    validity = field.validity
    if all(
        value is None
        for value in (
            validity.allowed,
            validity.minimum,
            validity.maximum,
            validity.finite,
        )
    ):
        raise ProtocolValidationError(
            f"{location}.validity", "must define an explicit constraint"
        )
    expected_symbol = f"{packet.source_symbol}.{field.name}"
    if (
        field.source.symbol != expected_symbol
        or field.source.path != APPROVED_PATHS["packet.hpp"]
    ):
        raise ProtocolValidationError(
            f"{location}.source", "must cite the exact packet.hpp member"
        )
    bits = range(8)
    if field.wire_type is WireType.BITFIELD:
        if field.bit_offset is None or field.bit_width is None:
            raise ProtocolValidationError(
                f"{location}.bit_offset", "packed bit range is required"
            )
        if (
            field.bit_offset < 0
            or field.bit_width < 1
            or field.bit_offset + field.bit_width > 8
        ):
            raise ProtocolValidationError(
                f"{location}.bit_offset", "invalid packed bit range"
            )
        bits = range(field.bit_offset, field.bit_offset + field.bit_width)
    elif field.bit_offset is not None or field.bit_width is not None:
        raise ProtocolValidationError(
            f"{location}.bit_offset", "only bitfields may define bit ranges"
        )
    if field.offset < 0:
        raise ProtocolValidationError(f"{location}.offset", "must be nonnegative")
    for byte_offset in range(field.offset, field.offset + field.width):
        for bit in bits:
            key = (byte_offset, bit)
            if key in occupied:
                suffix = (
                    "bit_offset" if field.wire_type is WireType.BITFIELD else "offset"
                )
                raise ProtocolValidationError(
                    f"{location}.{suffix}", f"overlaps {occupied[key]}"
                )
            occupied[key] = field.name


def _check_packet(packet: Packet) -> None:
    expected = EXPECTED_PACKETS.get(packet.name)
    if expected is None:
        raise ProtocolValidationError(f"{packet.name}.name", "unknown packet")
    header, length, symbol = expected
    if packet.header != header:
        raise ProtocolValidationError(
            f"{packet.name}.header", f"must equal {header:#04x}"
        )
    if packet.length != length:
        raise ProtocolValidationError(f"{packet.name}.length", f"must equal {length}")
    if (
        packet.source_symbol != symbol
        or packet.source_path != APPROVED_PATHS["packet.hpp"]
    ):
        raise ProtocolValidationError(
            f"{packet.name}.source_symbol", "must cite the exact packet.hpp struct"
        )
    occupied: dict[tuple[int, int], str] = {}
    names: set[str] = set()
    for field in packet.fields:
        if field.name in names:
            raise ProtocolValidationError(
                f"{packet.name}.{field.name}.name", "duplicate field"
            )
        names.add(field.name)
        _check_field(packet, field, occupied)
    required = {(byte, bit) for byte in range(packet.length) for bit in range(8)}
    if set(occupied) != required:
        raise ProtocolValidationError(
            f"{packet.name}.length", "fields must cover the frame without gaps"
        )


def validate_packets(packet_records: tuple[Packet, ...]) -> dict[str, Packet]:
    packets: dict[str, Packet] = {}
    for packet in packet_records:
        if packet.name in packets:
            raise ProtocolValidationError(f"{packet.name}.name", "duplicate packet")
        _check_packet(packet)
        packets[packet.name] = packet
    if set(packets) != set(EXPECTED_PACKETS):
        raise ProtocolValidationError(
            "packets", "must define exactly the nine deployed packet types"
        )
    return packets
