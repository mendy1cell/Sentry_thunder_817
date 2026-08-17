"""Typed PyYAML boundary and scalar parsing helpers."""

from __future__ import annotations

import importlib
from collections.abc import Mapping
from pathlib import Path
from typing import Protocol, TextIO, TypeAlias, runtime_checkable

from scripts.mcu_protocol_models import ProtocolValidationError, Scalar

YamlValue: TypeAlias = Scalar | list["YamlValue"] | dict[str, "YamlValue"]
YamlMap: TypeAlias = dict[str, YamlValue]


@runtime_checkable
class YamlModule(Protocol):
    YAMLError: type[Exception]

    def safe_load(self, stream: TextIO) -> YamlValue: ...


def load_yaml(path: Path) -> YamlValue:
    module = importlib.import_module("yaml")
    if not isinstance(module, YamlModule):
        raise ProtocolValidationError("yaml", "PyYAML has an incompatible API")
    try:
        with path.open(encoding="utf-8") as stream:
            return module.safe_load(stream)
    except module.YAMLError as error:
        raise ProtocolValidationError("yaml", str(error)) from error


def as_mapping(value: YamlValue, location: str) -> YamlMap:
    if not isinstance(value, dict):
        raise ProtocolValidationError(location, "must be a mapping")
    return value


def as_sequence(value: YamlValue, location: str) -> list[YamlValue]:
    if not isinstance(value, list):
        raise ProtocolValidationError(location, "must be a list")
    return value


def as_string(value: YamlValue, location: str) -> str:
    if not isinstance(value, str):
        raise ProtocolValidationError(location, "must be a string")
    return value


def as_integer(value: YamlValue, location: str) -> int:
    if not isinstance(value, int) or isinstance(value, bool):
        raise ProtocolValidationError(location, "must be an integer")
    return value


def as_number(value: YamlValue, location: str) -> float:
    if not isinstance(value, int | float) or isinstance(value, bool):
        raise ProtocolValidationError(location, "must be a number")
    return float(value)


def as_boolean(value: YamlValue, location: str) -> bool:
    if not isinstance(value, bool):
        raise ProtocolValidationError(location, "must be a boolean")
    return value


def as_optional_string(value: YamlValue, location: str) -> str | None:
    return None if value is None else as_string(value, location)


def as_optional_integer(value: YamlValue, location: str) -> int | None:
    return None if value is None else as_integer(value, location)


def reject_unknown(
    record: Mapping[str, YamlValue], allowed: set[str], location: str
) -> None:
    extras = set(record) - allowed
    if extras:
        key = min(extras)
        raise ProtocolValidationError(f"{location}.{key}", "unknown key")


def require(record: Mapping[str, YamlValue], key: str, location: str) -> YamlValue:
    if key not in record:
        raise ProtocolValidationError(f"{location}.{key}", "missing required key")
    return record[key]
