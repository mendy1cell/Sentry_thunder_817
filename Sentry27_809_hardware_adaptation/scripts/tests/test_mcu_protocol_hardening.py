"""Adversarial regression tests for Task 6 validator hardening."""

from __future__ import annotations

import copy
import math
import os
import unittest
from collections.abc import Callable

from scripts.mcu_protocol_models import ProtocolValidationError
from scripts.mcu_protocol_provenance import LIVE_ENV
from scripts.mcu_protocol_validation import validate_protocol
from scripts.mcu_protocol_yaml import YamlMap
from scripts.tests.mcu_protocol_test_support import (
    FIXTURE_PATH,
    ROOT,
    FixtureFieldMutation,
    load_schema,
    mapping,
    mutate_fixture_field,
    named,
    sequence,
)


class McuProtocolHardeningTests(unittest.TestCase):
    def test_opt_in_live_source_hashing_passes_for_both_approved_trees(self) -> None:
        previous = os.environ.get(LIVE_ENV)
        os.environ[LIVE_ENV] = "1"
        try:
            _ = validate_protocol(load_schema(), FIXTURE_PATH.read_bytes(), ROOT)
        finally:
            if previous is None:
                del os.environ[LIVE_ENV]
            else:
                os.environ[LIVE_ENV] = previous

    def assert_schema_rejected(
        self, location: str, mutate: Callable[[YamlMap], None]
    ) -> None:
        schema = copy.deepcopy(load_schema())
        mutate(schema)
        with self.assertRaisesRegex(ProtocolValidationError, rf"^{location}:"):
            _ = validate_protocol(schema, FIXTURE_PATH.read_bytes(), ROOT)

    def assert_fixture_rejected(
        self, location: str, mutation: FixtureFieldMutation
    ) -> None:
        schema = copy.deepcopy(load_schema())
        container = bytearray(FIXTURE_PATH.read_bytes())
        mutate_fixture_field(schema, container, mutation)
        with self.assertRaisesRegex(ProtocolValidationError, rf"^{location}:"):
            _ = validate_protocol(schema, bytes(container), ROOT)

    def test_supported_wrong_source_is_rejected(self) -> None:
        def mutate(schema: YamlMap) -> None:
            hero = mapping(schema["hero_mapping"])
            named(hero["ros_fields"], "destination", "Refree.stage_time")["source"] = (
                "robot_status.current_hp"
            )

        self.assert_schema_rejected("hero_mapping.Refree.stage_time.source", mutate)

    def test_hp_gate_omission_is_rejected(self) -> None:
        def mutate(schema: YamlMap) -> None:
            hero = mapping(schema["hero_mapping"])
            _ = named(hero["ros_fields"], "destination", "Refree.friend_hero").pop(
                "publication_gate"
            )

        self.assert_schema_rejected(
            "hero_mapping.Refree.friend_hero.publication_gate", mutate
        )

    def test_unsupported_to_internal_is_rejected(self) -> None:
        def mutate(schema: YamlMap) -> None:
            hero = mapping(schema["hero_mapping"])
            named(hero["ros_fields"], "destination", "Refree.competition_type")[
                "status"
            ] = "internal"

        self.assert_schema_rejected(
            "hero_mapping.Refree.competition_type.status", mutate
        )

    def test_duplicate_twist_source_is_rejected(self) -> None:
        def mutate(schema: YamlMap) -> None:
            chassis = sequence(mapping(schema["hero_mapping"])["chassis_twist"])
            mapping(chassis[1])["source"] = mapping(chassis[0])["source"]

        self.assert_schema_rejected("hero_mapping.chassis_twist", mutate)

    def test_omitted_twist_source_is_rejected(self) -> None:
        def mutate(schema: YamlMap) -> None:
            chassis = sequence(mapping(schema["hero_mapping"])["chassis_twist"])
            _ = chassis.pop()

        self.assert_schema_rejected("hero_mapping.chassis_twist", mutate)

    def test_authority_path_traversal_is_rejected(self) -> None:
        def mutate(schema: YamlMap) -> None:
            sources = mapping(mapping(schema["authority"])["source_files"])
            mapping(sources["packet.hpp"])["path"] = "../../outside/packet.hpp"

        self.assert_schema_rejected("authority.source_files.packet.hpp.path", mutate)

    def test_valid_but_wrong_manifest_digest_is_rejected(self) -> None:
        def mutate(schema: YamlMap) -> None:
            sources = mapping(mapping(schema["authority"])["source_files"])
            mapping(sources["crc.cpp"])["sha256"] = "1" * 64

        self.assert_schema_rejected("authority.source_files.crc.cpp.sha256", mutate)

    def test_nonwatchdog_infinity_is_rejected(self) -> None:
        self.assert_fixture_rejected(
            "fixture.vision_state_nonzero.roll",
            FixtureFieldMutation("vision_state_nonzero", "roll", math.inf, "<f"),
        )

    def test_invalid_bool_value_is_rejected(self) -> None:
        self.assert_fixture_rejected(
            "fixture.robot_status_nonzero.team_color",
            FixtureFieldMutation("robot_status_nonzero", "team_color", 2, "<B"),
        )

    def test_duplicate_fixture_name_is_rejected(self) -> None:
        def mutate(schema: YamlMap) -> None:
            index = sequence(mapping(schema["fixtures"])["index"])
            mapping(index[1])["name"] = mapping(index[0])["name"]

        self.assert_schema_rejected("fixture.vision_state_nonzero.name", mutate)

    def test_unknown_top_level_key_is_rejected(self) -> None:
        self.assert_schema_rejected(
            "schema.unknown", lambda schema: schema.__setitem__("unknown", True)
        )

    def test_unknown_nested_key_is_rejected(self) -> None:
        def mutate(schema: YamlMap) -> None:
            field = named(
                named(schema["packets"], "name", "vision_state")["fields"],
                "name",
                "roll",
            )
            mapping(field["validity"])["unknown"] = True

        self.assert_schema_rejected("vision_state.roll.validity.unknown", mutate)

    def test_watchdog_negative_zero_is_rejected(self) -> None:
        self.assert_fixture_rejected(
            "fixture.chassis_twist_watchdog.linear_x",
            FixtureFieldMutation("chassis_twist_watchdog", "linear_x", -0.0, "<f"),
        )


if __name__ == "__main__":
    _ = unittest.main()
