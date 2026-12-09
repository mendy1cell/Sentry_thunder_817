"""Typed immutable models for the MCU protocol contract."""

from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum
from typing import Final, TypeAlias, final

Scalar: TypeAlias = None | bool | int | float | str


@final
class ProtocolValidationError(Exception):
    __slots__: Final = ("detail", "location")
    detail: str
    location: str

    def __init__(self, location: str, detail: str) -> None:
        self.location = location
        self.detail = detail
        super().__init__(f"{location}: {detail}")


class WireType(StrEnum):
    UINT8 = "uint8"
    UINT16 = "uint16"
    UINT32 = "uint32"
    FLOAT32 = "float32"
    BOOL = "bool"
    BITFIELD = "bitfield"
    CRC16 = "crc16"


class Direction(StrEnum):
    RX = "rx"
    TX = "tx"


class MappingStatus(StrEnum):
    SUPPORTED = "supported"
    INTERNAL = "internal"
    UNSUPPORTED = "unsupported"


class FixtureRole(StrEnum):
    NONZERO = "nonzero"
    WATCHDOG_ZERO = "watchdog_zero"


@dataclass(frozen=True, slots=True)
class SourceFile:
    name: str
    path: str
    sha256: str


@dataclass(frozen=True, slots=True)
class AbiProbe:
    trees: tuple[str, ...]
    compiler: str
    host_bool_size: int
    bit_order: str
    identical_output: bool
    source_edits: bool


@dataclass(frozen=True, slots=True)
class Authority:
    manifest: str
    manifest_task: int
    authoritative_commit: str
    owner_assertion: str
    source_files: tuple[SourceFile, ...]
    abi_probe: AbiProbe


@dataclass(frozen=True, slots=True)
class Transport:
    profile_source: str
    baud_rate: int
    flow_control: str
    parity: str
    stop_bits: int
    data_bits: int | None
    data_bits_status: str


@dataclass(frozen=True, slots=True)
class CrcSpec:
    algorithm: str
    init: int
    final_xor: int
    coverage: str
    checksum_byte_order: str


@dataclass(frozen=True, slots=True)
class Framing:
    byte_order: str
    float_format: str
    bool_width: int
    header_width: int
    crc16: CrcSpec


@dataclass(frozen=True, slots=True)
class Validity:
    allowed: tuple[Scalar, ...] | None
    minimum: float | None
    maximum: float | None
    finite: bool | None


@dataclass(frozen=True, slots=True)
class FieldSource:
    symbol: str
    path: str


@dataclass(frozen=True, slots=True)
class Field:
    name: str
    offset: int
    width: int
    wire_type: WireType
    signed: bool
    endian: str
    scale: float
    unit: str
    validity: Validity
    source: FieldSource
    bit_offset: int | None
    bit_width: int | None


@dataclass(frozen=True, slots=True)
class Packet:
    name: str
    direction: Direction
    header: int
    length: int
    source_symbol: str
    source_path: str
    fields: tuple[Field, ...]


@dataclass(frozen=True, slots=True)
class Fixture:
    name: str
    packet: str
    role: FixtureRole
    schema_version: str
    offset: int
    length: int
    sha256: str
    expected: tuple[tuple[str, Scalar], ...]


@dataclass(frozen=True, slots=True)
class Fixtures:
    container: str
    container_sha256: str
    index: tuple[Fixture, ...]


@dataclass(frozen=True, slots=True)
class RosMapping:
    destination: str
    status: MappingStatus
    source: str | None
    dependency: str | None
    publication_gate: str | None
    reason_code: str | None
    behavior: str | None
    candidate_source: str | None
    reason: str | None


@dataclass(frozen=True, slots=True)
class ChassisMapping:
    source: str
    packet_field: str
    status: MappingStatus


@dataclass(frozen=True, slots=True)
class UnsupportedCapability:
    name: str
    status: MappingStatus
    reason_code: str
    behavior: str


@dataclass(frozen=True, slots=True)
class HeroMapping:
    messages: tuple[str, ...]
    ros_fields: tuple[RosMapping, ...]
    chassis_topic: str
    chassis_type: str
    chassis_twist: tuple[ChassisMapping, ...]
    unsupported_capabilities: tuple[UnsupportedCapability, ...]
    publication_policy: str


@dataclass(frozen=True, slots=True)
class ProtocolSchema:
    schema: str
    schema_version: str
    contract_kind: str
    not_firmware_binary_version: bool
    not_physical_serial_capture: bool
    production_live_identity_requirement: str
    authority: Authority
    transport: Transport
    framing: Framing
    packets: tuple[Packet, ...]
    fixtures: Fixtures
    hero_mapping: HeroMapping
