"""Task 6 contract tests for the source-frozen MCU wire protocol."""

from __future__ import annotations

import copy
import math
import struct
import unittest
from collections.abc import Callable

from scripts.mcu_protocol_models import ProtocolValidationError
from scripts.mcu_protocol_validation import validate_protocol
from scripts.mcu_protocol_yaml import YamlMap
from scripts.tests.mcu_protocol_test_support import (
    FIXTURE_PATH,
    ROOT,
    independent_crc16,
    integer,
    load_schema,
    mapping,
    named,
    refresh_fixture_hashes,
    sequence,
)


class McuProtocolMutationTests(unittest.TestCase):
    def _assert_schema_mutation(
        self, expected: str, mutate: Callable[[YamlMap], None]
    ) -> None:
        schema = copy.deepcopy(load_schema())
        mutate(schema)
        with self.assertRaisesRegex(ProtocolValidationError, f"^{expected}:"):
            _ = validate_protocol(schema, FIXTURE_PATH.read_bytes(), ROOT)

    def _assert_fixture_mutation(
        self,
        expected: str,
        mutate: Callable[[YamlMap, bytearray], None],
    ) -> None:
        schema = copy.deepcopy(load_schema())
        container = bytearray(FIXTURE_PATH.read_bytes())
        mutate(schema, container)
        with self.assertRaisesRegex(ProtocolValidationError, f"^{expected}:"):
            _ = validate_protocol(schema, bytes(container), ROOT)

    def test_mutated_crc_spec_fails(self) -> None:
        def mutate(schema: YamlMap) -> None:
            mapping(mapping(schema["framing"])["crc16"])["init"] = 0

        self._assert_schema_mutation("crc", mutate)

    def test_mutated_packet_header_fails(self) -> None:
        self._assert_schema_mutation(
            "vision_state.header",
            lambda schema: named(schema["packets"], "name", "vision_state").__setitem__(
                "header", 0x59
            ),
        )

    def test_mutated_packet_length_fails(self) -> None:
        self._assert_schema_mutation(
            "vision_state.length",
            lambda schema: named(schema["packets"], "name", "vision_state").__setitem__(
                "length", 29
            ),
        )

    def test_mutated_schema_version_fails(self) -> None:
        self._assert_schema_mutation(
            "schema_version",
            lambda schema: schema.__setitem__(
                "schema_version", "source-schema-deadbeef"
            ),
        )

    def test_mutated_endian_fails(self) -> None:
        self._assert_schema_mutation(
            "vision_state.roll.endian",
            lambda schema: named(
                named(schema["packets"], "name", "vision_state")["fields"],
                "name",
                "roll",
            ).__setitem__("endian", "big"),
        )

    def test_mutated_offset_overlap_fails(self) -> None:
        self._assert_schema_mutation(
            "vision_state.pitch.offset",
            lambda schema: named(
                named(schema["packets"], "name", "vision_state")["fields"],
                "name",
                "pitch",
            ).__setitem__("offset", 2),
        )

    def test_mutated_bit_overlap_fails(self) -> None:
        self._assert_schema_mutation(
            "vision_state.reset_tracker.bit_offset",
            lambda schema: named(
                named(schema["packets"], "name", "vision_state")["fields"],
                "name",
                "reset_tracker",
            ).__setitem__("bit_offset", 0),
        )

    def test_mutated_width_fails(self) -> None:
        self._assert_schema_mutation(
            "vision_state.yaw.width",
            lambda schema: named(
                named(schema["packets"], "name", "vision_state")["fields"],
                "name",
                "yaw",
            ).__setitem__("width", 8),
        )

    def test_mutated_signedness_fails(self) -> None:
        self._assert_schema_mutation(
            "vision_state.roll.signed",
            lambda schema: named(
                named(schema["packets"], "name", "vision_state")["fields"],
                "name",
                "roll",
            ).__setitem__("signed", False),
        )

    def test_mutated_scale_fails(self) -> None:
        self._assert_schema_mutation(
            "vision_state.roll.scale",
            lambda schema: named(
                named(schema["packets"], "name", "vision_state")["fields"],
                "name",
                "roll",
            ).__setitem__("scale", 2.0),
        )

    def test_mutated_unit_fails(self) -> None:
        self._assert_schema_mutation(
            "vision_state.roll.unit",
            lambda schema: named(
                named(schema["packets"], "name", "vision_state")["fields"],
                "name",
                "roll",
            ).__setitem__("unit", "m"),
        )

    def test_mutated_source_digest_fails(self) -> None:
        def mutate(schema: YamlMap) -> None:
            sources = mapping(mapping(schema["authority"])["source_files"])
            mapping(sources["packet.hpp"])["sha256"] = "0" * 64

        self._assert_schema_mutation("authority.source_files.packet.hpp.sha256", mutate)

    def test_mutated_fixture_slice_fails(self) -> None:
        def mutate(_schema: YamlMap, container: bytearray) -> None:
            container[3] ^= 0x01

        self._assert_fixture_mutation("fixture.vision_state_nonzero.sha256", mutate)

    def test_mutated_fixture_crc_fails(self) -> None:
        def mutate(schema: YamlMap, container: bytearray) -> None:
            item = named(
                mapping(schema["fixtures"])["index"], "name", "vision_state_nonzero"
            )
            start, length = integer(item, "offset"), integer(item, "length")
            container[start + length - 1] ^= 0x01
            refresh_fixture_hashes(schema, container, item)

        self._assert_fixture_mutation("fixture.vision_state_nonzero.crc", mutate)

    def test_mutated_fixture_header_fails(self) -> None:
        def mutate(schema: YamlMap, container: bytearray) -> None:
            item = named(
                mapping(schema["fixtures"])["index"], "name", "vision_state_nonzero"
            )
            container[integer(item, "offset")] = 0

        self._assert_fixture_mutation("fixture.vision_state_nonzero.header", mutate)

    def test_mutated_fixture_index_length_fails(self) -> None:
        self._assert_schema_mutation(
            "fixture.vision_state_nonzero.length",
            lambda schema: named(
                mapping(schema["fixtures"])["index"], "name", "vision_state_nonzero"
            ).__setitem__("length", 27),
        )

    def test_mutated_fixture_version_fails(self) -> None:
        self._assert_schema_mutation(
            "fixture.vision_state_nonzero.schema_version",
            lambda schema: named(
                mapping(schema["fixtures"])["index"], "name", "vision_state_nonzero"
            ).__setitem__("schema_version", "old"),
        )

    def test_omitted_unsupported_mapping_fails(self) -> None:
        def mutate(schema: YamlMap) -> None:
            hero = mapping(schema["hero_mapping"])
            hero["ros_fields"] = [
                value
                for value in sequence(hero["ros_fields"])
                if mapping(value).get("destination") != "Refree.competition_type"
            ]

        self._assert_schema_mutation("hero_mapping.Refree.competition_type", mutate)

    def test_duplicate_mapping_destination_fails(self) -> None:
        def mutate(schema: YamlMap) -> None:
            fields = sequence(mapping(schema["hero_mapping"])["ros_fields"])
            fields.append(copy.deepcopy(fields[0]))

        self._assert_schema_mutation("hero_mapping.Refree.competition_type", mutate)

    def _mutate_watchdog(self, value: float, expected_field: str) -> None:
        def mutate(schema: YamlMap, container: bytearray) -> None:
            item = named(
                mapping(schema["fixtures"])["index"], "name", "chassis_twist_watchdog"
            )
            start, length = integer(item, "offset"), integer(item, "length")
            struct.pack_into("<f", container, start + 1, value)
            frame = container[start : start + length]
            frame[-2:] = independent_crc16(frame[:-2]).to_bytes(2, "little")
            container[start : start + length] = frame
            refresh_fixture_hashes(schema, container, item)

        self._assert_fixture_mutation(
            f"fixture.chassis_twist_watchdog.{expected_field}", mutate
        )

    def test_watchdog_nonzero_fails(self) -> None:
        self._mutate_watchdog(1.0, "linear_x")

    def test_watchdog_nan_fails(self) -> None:
        self._mutate_watchdog(math.nan, "linear_x")

    def test_watchdog_infinity_fails(self) -> None:
        self._mutate_watchdog(math.inf, "linear_x")

    def test_robot_control_invalid_gimbal_mode_fails(self) -> None:
        def mutate(schema: YamlMap, container: bytearray) -> None:
            item = named(
                mapping(schema["fixtures"])["index"], "name", "robot_control_nonzero"
            )
            start, length = integer(item, "offset"), integer(item, "length")
            container[start + 1] = (container[start + 1] & 0xFC) | 0x03
            frame = container[start : start + length]
            frame[-2:] = independent_crc16(frame[:-2]).to_bytes(2, "little")
            container[start : start + length] = frame
            mapping(item["expected"])["gimbal_mode"] = 3
            refresh_fixture_hashes(schema, container, item)

        self._assert_fixture_mutation("fixture.robot_control_nonzero.gimbal_mode", mutate)

    def test_robot_control_sector_half_span_over_pi_fails(self) -> None:
        def mutate(schema: YamlMap, container: bytearray) -> None:
            item = named(
                mapping(schema["fixtures"])["index"], "name", "robot_control_nonzero"
            )
            start, length = integer(item, "offset"), integer(item, "length")
            struct.pack_into("<f", container, start + 10, 3.25)
            frame = container[start : start + length]
            frame[-2:] = independent_crc16(frame[:-2]).to_bytes(2, "little")
            container[start : start + length] = frame
            mapping(item["expected"])["sector_half_span"] = 3.25
            refresh_fixture_hashes(schema, container, item)

        self._assert_fixture_mutation(
            "fixture.robot_control_nonzero.sector_half_span", mutate
        )


if __name__ == "__main__":
    _ = unittest.main()
