"""Independent semantic contract for HERO MCU field mappings."""

from __future__ import annotations

from dataclasses import replace
from pathlib import Path
from typing import Final

from scripts.mcu_protocol_models import (
    ChassisMapping,
    HeroMapping,
    MappingStatus,
    ProtocolValidationError,
    RosMapping,
    UnsupportedCapability,
)

UNSUPPORTED_REASON: Final = "unsupported_by_source_protocol"
UNSUPPORTED_BEHAVIOR: Final = "leave_unavailable_and_emit_diagnostic"
HP_DEPENDENCY: Final = "robot_status.team_color must be known"
HP_GATE: Final = "do_not_publish_before_dependency_known"
TOVISION_REASON: Final = "legacy decision field is not semantically equivalent to vision_target or robot_control"
PUBLICATION_POLICY: Final = (
    "publish only dependency-complete mapped subsets; never zero/default unsupported fields; "
    "never publish partially misleading Refree"
)
MESSAGE_PATHS: Final = (
    "serial_interfaces/msg/Refree.msg",
    "serial_interfaces/msg/Radar.msg",
    "serial_interfaces/msg/Tovision.msg",
)
SUPPORTED: Final = {
    "Refree.stage_time": ("game_status.stage_remain_time", False),
    "Refree.friend_hero": ("all_robot_hp.{red_1_robot_hp|blue_1_robot_hp}", True),
    "Refree.friend_engineer": ("all_robot_hp.{red_2_robot_hp|blue_2_robot_hp}", True),
    "Refree.friend_infantry3": ("all_robot_hp.{red_3_robot_hp|blue_3_robot_hp}", True),
    "Refree.friend_infantry4": ("all_robot_hp.{red_4_robot_hp|blue_4_robot_hp}", True),
    "Refree.friend_sentry": ("all_robot_hp.{red_7_robot_hp|blue_7_robot_hp}", True),
    "Refree.friend_outpost": ("all_robot_hp.{red_outpost_hp|blue_outpost_hp}", True),
    "Refree.friend_base": ("all_robot_hp.{red_base_hp|blue_base_hp}", True),
    "Refree.enemy_outpost_hp": ("all_robot_hp.{blue_outpost_hp|red_outpost_hp}", True),
    "Refree.enemy_base_hp": ("all_robot_hp.{blue_base_hp|red_base_hp}", True),
    "Refree.robot_id": ("robot_status.robot_id", False),
    "Refree.current_hp": ("robot_status.current_hp", False),
}


def _message_fields(path: Path) -> tuple[str, ...]:
    fields: list[str] = []
    for line in path.read_text(encoding="utf-8").splitlines():
        declaration = line.split("#", 1)[0].strip()
        if declaration:
            fields.append(declaration.split()[1])
    return tuple(fields)


def _unsupported(destination: str) -> RosMapping:
    mapping = RosMapping(
        destination=destination,
        status=MappingStatus.UNSUPPORTED,
        source=None,
        dependency=None,
        publication_gate=None,
        reason_code=UNSUPPORTED_REASON,
        behavior=UNSUPPORTED_BEHAVIOR,
        candidate_source=None,
        reason=None,
    )
    if destination == "Refree.competition_stage":
        return replace(
            mapping,
            candidate_source="game_status.game_progress",
            reason="enum semantics are not proved identical",
        )
    if destination.startswith("Tovision."):
        return replace(mapping, reason=TOVISION_REASON)
    return mapping


def _expected_ros(repo_root: Path) -> dict[str, RosMapping]:
    expected: dict[str, RosMapping] = {}
    for message in ("Refree", "Radar", "Tovision"):
        path = repo_root / "interfaces/serial_interfaces/msg" / f"{message}.msg"
        for field in _message_fields(path):
            destination = f"{message}.{field}"
            expected[destination] = _unsupported(destination)
    for destination, (source, needs_team) in SUPPORTED.items():
        expected[destination] = RosMapping(
            destination=destination,
            status=MappingStatus.SUPPORTED,
            source=source,
            dependency=HP_DEPENDENCY if needs_team else None,
            publication_gate=HP_GATE if needs_team else None,
            reason_code=None,
            behavior=None,
            candidate_source=None,
            reason=None,
        )
    return expected


def _different_field(actual: RosMapping, expected: RosMapping) -> str:
    for field in (
        "status",
        "source",
        "dependency",
        "publication_gate",
        "reason_code",
        "behavior",
        "candidate_source",
        "reason",
    ):
        if getattr(actual, field) != getattr(expected, field):
            return field
    return "destination"


def validate_mapping(mapping: HeroMapping, repo_root: Path) -> None:
    if mapping.messages != MESSAGE_PATHS:
        raise ProtocolValidationError(
            "hero_mapping.messages", "must list the three current message files"
        )
    expected = _expected_ros(repo_root)
    actual: dict[str, RosMapping] = {}
    for record in mapping.ros_fields:
        if record.destination in actual:
            raise ProtocolValidationError(
                f"hero_mapping.{record.destination}", "duplicate destination"
            )
        actual[record.destination] = record
    for destination, expected_record in expected.items():
        record = actual.get(destination)
        if record is None:
            raise ProtocolValidationError(
                f"hero_mapping.{destination}", "missing mapping"
            )
        field = _different_field(record, expected_record)
        if field != "destination":
            raise ProtocolValidationError(
                f"hero_mapping.{destination}.{field}",
                f"must equal {getattr(expected_record, field)!r}",
            )
    extras = set(actual) - set(expected)
    if extras:
        raise ProtocolValidationError(
            f"hero_mapping.{min(extras)}", "unknown destination"
        )
    expected_twist = tuple(
        ChassisMapping(
            source=f"/control/chassis_cmd_vel.{field}",
            packet_field=f"chassis_twist.{field}",
            status=MappingStatus.SUPPORTED,
        )
        for field in (
            "linear_x",
            "linear_y",
            "linear_z",
            "angular_x",
            "angular_y",
            "angular_z",
        )
    )
    if len({record.source for record in mapping.chassis_twist}) != len(
        mapping.chassis_twist
    ):
        raise ProtocolValidationError(
            "hero_mapping.chassis_twist", "sources must be unique"
        )
    if mapping.chassis_twist != expected_twist:
        raise ProtocolValidationError(
            "hero_mapping.chassis_twist", "must contain the six exact Twist pairs"
        )
    expected_capability = UnsupportedCapability(
        name="trigger_point",
        status=MappingStatus.UNSUPPORTED,
        reason_code=UNSUPPORTED_REASON,
        behavior=UNSUPPORTED_BEHAVIOR,
    )
    if mapping.unsupported_capabilities != (expected_capability,):
        raise ProtocolValidationError(
            "hero_mapping.unsupported_capabilities", "must reject trigger_point"
        )
    if mapping.chassis_topic != "/control/chassis_cmd_vel":
        raise ProtocolValidationError("hero_mapping.chassis_topic", "unexpected topic")
    if mapping.chassis_type != "geometry_msgs/msg/Twist":
        raise ProtocolValidationError("hero_mapping.chassis_type", "unexpected type")
    if mapping.publication_policy != PUBLICATION_POLICY:
        raise ProtocolValidationError(
            "hero_mapping.publication_policy", "unexpected policy"
        )
