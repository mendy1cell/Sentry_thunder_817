"""Strict parser for MCU golden fixture metadata."""

from __future__ import annotations

from scripts.mcu_protocol_models import Fixture, FixtureRole, Fixtures
from scripts.mcu_protocol_parser import parse_enum, parse_scalar
from scripts.mcu_protocol_yaml import (
    YamlValue,
    as_integer,
    as_mapping,
    as_sequence,
    as_string,
    reject_unknown,
    require,
)


def _fixture(value: YamlValue) -> Fixture:
    record = as_mapping(value, "fixtures.index[]")
    name = as_string(
        require(record, "name", "fixtures.index[]"), "fixtures.index[].name"
    )
    location = f"fixture.{name}"
    keys = {
        "name",
        "packet",
        "role",
        "schema_version",
        "offset",
        "length",
        "sha256",
        "expected",
    }
    reject_unknown(record, keys, location)
    expected = as_mapping(require(record, "expected", location), f"{location}.expected")
    return Fixture(
        name=name,
        packet=as_string(require(record, "packet", location), f"{location}.packet"),
        role=parse_enum(
            FixtureRole, require(record, "role", location), f"{location}.role"
        ),
        schema_version=as_string(
            require(record, "schema_version", location),
            f"{location}.schema_version",
        ),
        offset=as_integer(require(record, "offset", location), f"{location}.offset"),
        length=as_integer(require(record, "length", location), f"{location}.length"),
        sha256=as_string(require(record, "sha256", location), f"{location}.sha256"),
        expected=tuple(
            (field, parse_scalar(field_value, f"{location}.expected.{field}"))
            for field, field_value in expected.items()
        ),
    )


def parse_fixtures(value: YamlValue) -> Fixtures:
    location = "fixtures"
    record = as_mapping(value, location)
    reject_unknown(record, {"container", "container_sha256", "index"}, location)
    return Fixtures(
        container=as_string(
            require(record, "container", location), f"{location}.container"
        ),
        container_sha256=as_string(
            require(record, "container_sha256", location),
            f"{location}.container_sha256",
        ),
        index=tuple(
            _fixture(item)
            for item in as_sequence(
                require(record, "index", location), f"{location}.index"
            )
        ),
    )
