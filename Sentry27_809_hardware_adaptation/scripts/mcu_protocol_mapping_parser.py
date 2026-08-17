"""Strict parser for HERO semantic mapping records."""

from __future__ import annotations

from scripts.mcu_protocol_models import (
    ChassisMapping,
    HeroMapping,
    MappingStatus,
    RosMapping,
    UnsupportedCapability,
)
from scripts.mcu_protocol_parser import parse_enum
from scripts.mcu_protocol_yaml import (
    YamlValue,
    as_mapping,
    as_optional_string,
    as_sequence,
    as_string,
    reject_unknown,
    require,
)


def _ros_mapping(value: YamlValue) -> RosMapping:
    record = as_mapping(value, "hero_mapping.ros_fields[]")
    destination = as_string(
        require(record, "destination", "hero_mapping.ros_fields[]"),
        "hero_mapping.ros_fields[].destination",
    )
    location = f"hero_mapping.{destination}"
    keys = {
        "destination",
        "status",
        "source",
        "dependency",
        "publication_gate",
        "reason_code",
        "behavior",
        "candidate_source",
        "reason",
    }
    reject_unknown(record, keys, location)
    return RosMapping(
        destination=destination,
        status=parse_enum(
            MappingStatus, require(record, "status", location), f"{location}.status"
        ),
        source=as_optional_string(record.get("source"), f"{location}.source"),
        dependency=as_optional_string(
            record.get("dependency"), f"{location}.dependency"
        ),
        publication_gate=as_optional_string(
            record.get("publication_gate"),
            f"{location}.publication_gate",
        ),
        reason_code=as_optional_string(
            record.get("reason_code"), f"{location}.reason_code"
        ),
        behavior=as_optional_string(record.get("behavior"), f"{location}.behavior"),
        candidate_source=as_optional_string(
            record.get("candidate_source"),
            f"{location}.candidate_source",
        ),
        reason=as_optional_string(record.get("reason"), f"{location}.reason"),
    )


def _chassis_mapping(value: YamlValue) -> ChassisMapping:
    location = "hero_mapping.chassis_twist[]"
    record = as_mapping(value, location)
    reject_unknown(record, {"source", "packet_field", "status"}, location)
    return ChassisMapping(
        source=as_string(require(record, "source", location), f"{location}.source"),
        packet_field=as_string(
            require(record, "packet_field", location),
            f"{location}.packet_field",
        ),
        status=parse_enum(
            MappingStatus, require(record, "status", location), f"{location}.status"
        ),
    )


def _capability(value: YamlValue) -> UnsupportedCapability:
    location = "hero_mapping.unsupported_capabilities[]"
    record = as_mapping(value, location)
    reject_unknown(record, {"name", "status", "reason_code", "behavior"}, location)
    return UnsupportedCapability(
        name=as_string(require(record, "name", location), f"{location}.name"),
        status=parse_enum(
            MappingStatus, require(record, "status", location), f"{location}.status"
        ),
        reason_code=as_string(
            require(record, "reason_code", location),
            f"{location}.reason_code",
        ),
        behavior=as_string(
            require(record, "behavior", location), f"{location}.behavior"
        ),
    )


def parse_hero_mapping(value: YamlValue) -> HeroMapping:
    location = "hero_mapping"
    record = as_mapping(value, location)
    keys = {
        "messages",
        "ros_fields",
        "chassis_topic",
        "chassis_type",
        "chassis_twist",
        "unsupported_capabilities",
        "publication_policy",
    }
    reject_unknown(record, keys, location)
    messages = as_sequence(
        require(record, "messages", location), f"{location}.messages"
    )
    return HeroMapping(
        messages=tuple(as_string(item, f"{location}.messages[]") for item in messages),
        ros_fields=tuple(
            _ros_mapping(item)
            for item in as_sequence(
                require(record, "ros_fields", location),
                f"{location}.ros_fields",
            )
        ),
        chassis_topic=as_string(
            require(record, "chassis_topic", location),
            f"{location}.chassis_topic",
        ),
        chassis_type=as_string(
            require(record, "chassis_type", location),
            f"{location}.chassis_type",
        ),
        chassis_twist=tuple(
            _chassis_mapping(item)
            for item in as_sequence(
                require(record, "chassis_twist", location),
                f"{location}.chassis_twist",
            )
        ),
        unsupported_capabilities=tuple(
            _capability(item)
            for item in as_sequence(
                require(record, "unsupported_capabilities", location),
                f"{location}.unsupported_capabilities",
            )
        ),
        publication_policy=as_string(
            require(record, "publication_policy", location),
            f"{location}.publication_policy",
        ),
    )
