"""Typed independent helpers for Task 6 protocol tests."""

from __future__ import annotations

import hashlib
import struct
from dataclasses import dataclass
from pathlib import Path

from scripts.mcu_protocol_yaml import (
    YamlMap,
    YamlValue,
    as_mapping,
    as_sequence,
    load_yaml,
)
from scripts.ws_paths import repo_root

ROOT = repo_root()
SCHEMA_PATH = ROOT / "interfaces/sentry_hardware_bridge/config/mcu_protocol.yaml"
FIXTURE_PATH = (
    ROOT / "interfaces/sentry_hardware_bridge/test/fixtures/mcu_golden_frames.bin"
)


@dataclass(frozen=True, slots=True)
class FixtureFieldMutation:
    fixture_name: str
    field_name: str
    value: float | int
    pack_format: str


def load_schema() -> YamlMap:
    return as_mapping(load_yaml(SCHEMA_PATH), "schema")


def mapping(value: YamlValue) -> YamlMap:
    return as_mapping(value, "test")


def sequence(value: YamlValue) -> list[YamlValue]:
    return as_sequence(value, "test")


def named(records: YamlValue, key: str, name: str) -> YamlMap:
    for value in sequence(records):
        record = mapping(value)
        if record.get(key) == name:
            return record
    raise LookupError(name)


def integer(record: YamlMap, key: str) -> int:
    value = record[key]
    if not isinstance(value, int) or isinstance(value, bool):
        raise TypeError(key)
    return value


def string(record: YamlMap, key: str) -> str:
    value = record[key]
    if not isinstance(value, str):
        raise TypeError(key)
    return value


def independent_crc16(data: bytes | bytearray) -> int:
    checksum = 0xFFFF
    for byte in data:
        checksum ^= byte
        for _ in range(8):
            checksum = (checksum >> 1) ^ 0x8408 if checksum & 1 else checksum >> 1
    return checksum & 0xFFFF


def refresh_fixture_hashes(
    schema: YamlMap, container: bytearray, item: YamlMap
) -> None:
    start = integer(item, "offset")
    length = integer(item, "length")
    frame = container[start : start + length]
    item["sha256"] = hashlib.sha256(frame).hexdigest()
    fixtures = mapping(schema["fixtures"])
    fixtures["container_sha256"] = hashlib.sha256(container).hexdigest()


def mutate_fixture_field(
    schema: YamlMap,
    container: bytearray,
    mutation: FixtureFieldMutation,
) -> None:
    fixtures = mapping(schema["fixtures"])
    item = named(fixtures["index"], "name", mutation.fixture_name)
    packet = named(schema["packets"], "name", string(item, "packet"))
    field = named(packet["fields"], "name", mutation.field_name)
    start, length = integer(item, "offset"), integer(item, "length")
    struct.pack_into(
        mutation.pack_format,
        container,
        start + integer(field, "offset"),
        mutation.value,
    )
    frame = container[start : start + length]
    frame[-2:] = independent_crc16(frame[:-2]).to_bytes(2, "little")
    container[start : start + length] = frame
    mapping(item["expected"])[mutation.field_name] = mutation.value
    refresh_fixture_hashes(schema, container, item)
