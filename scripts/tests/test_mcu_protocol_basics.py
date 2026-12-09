"""Independent positive-path tests for the Task 6 wire contract."""

from __future__ import annotations

import copy
import math
import struct
import unittest
from typing import Final, Protocol

from scripts.mcu_protocol_document import render_field_map
from scripts.mcu_protocol_validation import validate_protocol
from scripts.tests.mcu_protocol_test_support import (
    FIXTURE_PATH,
    ROOT,
    independent_crc16,
    integer,
    load_schema,
    mapping,
    named,
    sequence,
    string,
)


class SixFloatStruct(Protocol):
    def unpack_from(
        self,
        buffer: bytes,
        offset: int = 0,
    ) -> tuple[float, float, float, float, float, float]: ...


SIX_FLOATS: Final[SixFloatStruct] = struct.Struct("<6f")


class McuProtocolBasicsTests(unittest.TestCase):
    def test_valid_schema_and_fixtures_pass(self) -> None:
        schema = load_schema()
        parsed = validate_protocol(schema, FIXTURE_PATH.read_bytes(), ROOT)
        reparsed = validate_protocol(
            copy.deepcopy(schema), FIXTURE_PATH.read_bytes(), ROOT
        )
        self.assertEqual(render_field_map(parsed), render_field_map(reparsed))

    def test_all_frames_have_valid_independent_crc_and_header(self) -> None:
        schema = load_schema()
        container = FIXTURE_PATH.read_bytes()
        packets = {
            string(packet, "name"): packet
            for value in sequence(schema["packets"])
            if (packet := mapping(value))
        }
        fixtures = mapping(schema["fixtures"])
        for value in sequence(fixtures["index"]):
            item = mapping(value)
            start, length = integer(item, "offset"), integer(item, "length")
            frame = container[start : start + length]
            packet = packets[string(item, "packet")]
            self.assertEqual(frame[0], integer(packet, "header"), string(item, "name"))
            self.assertEqual(
                independent_crc16(frame[:-2]),
                int.from_bytes(frame[-2:], "little"),
                string(item, "name"),
            )

    def test_watchdog_decodes_six_exact_positive_zero_values(self) -> None:
        schema = load_schema()
        fixtures = mapping(schema["fixtures"])
        item = named(fixtures["index"], "name", "chassis_twist_watchdog")
        start, length = integer(item, "offset"), integer(item, "length")
        frame = FIXTURE_PATH.read_bytes()[start : start + length]
        values = SIX_FLOATS.unpack_from(frame, 1)
        self.assertEqual(values, (0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
        self.assertTrue(all(math.copysign(1.0, value) == 1.0 for value in values))

    def test_every_actual_packet_has_a_nonzero_fixture(self) -> None:
        schema = load_schema()
        fixtures = mapping(schema["fixtures"])
        indexed = {
            string(item, "packet")
            for value in sequence(fixtures["index"])
            if (item := mapping(value)).get("role") == "nonzero"
        }
        packet_names = {
            string(mapping(value), "name") for value in sequence(schema["packets"])
        }
        self.assertEqual(indexed, packet_names)

    def test_protocol_v2_packets_and_lengths_are_present(self) -> None:
        schema = load_schema()
        self.assertEqual(schema["schema_version"], "source-schema-thunder-v2")
        lengths = {
            string(mapping(value), "name"): integer(mapping(value), "length")
            for value in sequence(schema["packets"])
        }
        self.assertEqual(
            lengths,
            {
                "vision_state": 28,
                "gimbal_state": 24,
                "all_robot_hp": 35,
                "game_status": 6,
                "robot_status": 10,
                "chassis_odom": 19,
                "referee_self_ext": 25,
                "ally_position": 36,
                "field_event": 28,
                "vision_target": 52,
                "chassis_twist": 27,
                "rune_command": 24,
                "robot_control": 16,
            },
        )

    def test_every_current_ros_field_has_one_mapping_status(self) -> None:
        schema = load_schema()
        expected: set[str] = set()
        for message in ("Refree", "Radar", "Tovision"):
            path = ROOT / "common/serial_interfaces/msg" / f"{message}.msg"
            for line in path.read_text(encoding="utf-8").splitlines():
                declaration = line.split("#", 1)[0].strip()
                if declaration:
                    expected.add(f"{message}.{declaration.split()[1]}")
        hero = mapping(schema["hero_mapping"])
        actual = {
            string(mapping(value), "destination")
            for value in sequence(hero["ros_fields"])
        }
        self.assertEqual(actual, expected)


if __name__ == "__main__":
    _ = unittest.main()
