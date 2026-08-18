from __future__ import annotations

import ipaddress
import math
import re
from pathlib import Path
from typing import Final, TypeAlias

from robot_profile_evidence import MEASUREMENT_PATHS, validate_evidence
from robot_profile_geometry import validate_geometry


JsonScalar: TypeAlias = str | int | float | bool | None
JsonValue: TypeAlias = JsonScalar | list["JsonValue"] | dict[str, "JsonValue"]
JsonMap: TypeAlias = dict[str, JsonValue]

TOPIC_KEYS: Final = (
    "lidar",
    "imu",
    "odometry",
    "cloud_registered",
    "nav_command",
    "chassis_command",
)
NORMALIZED_TOPICS: Final = {
    "lidar": "/sensors/lidar",
    "imu": "/sensors/imu",
    "odometry": "/localization/odometry",
    "cloud_registered": "/localization/cloud_registered",
    "nav_command": "/control/nav_cmd_vel",
    "chassis_command": "/control/chassis_cmd_vel",
}
QOS_VALUES: Final = {
    "reliability": frozenset(("reliable", "best_effort")),
    "durability": frozenset(("volatile", "transient_local")),
    "history": frozenset(("keep_last",)),
}
VERSION_PATTERN: Final = re.compile(r"^[A-Za-z0-9]+(?:[._+-][A-Za-z0-9]+)*$")
SENTINEL_VALUES: Final = frozenset(
    ("default", "n/a", "na", "not-set", "not_set", "null", "tbd", "todo", "unknown", "unset")
)
VERSION_SENTINELS: Final = SENTINEL_VALUES | frozenset(("none",))


def _get(root: JsonMap, path: str) -> JsonValue:
    current: JsonValue = root
    for component in path.split("."):
        if not isinstance(current, dict):
            return None
        current = current.get(component)
    return current


def _present(value: JsonValue) -> bool:
    return isinstance(value, str) and bool(value.strip())


def _measurement(root: JsonMap, path: str, errors: list[str]) -> JsonValue:
    measurement = _get(root, path)
    if not isinstance(measurement, dict):
        errors.append(f"{path}.value: required physical value")
        return None
    value = measurement.get("value")
    if value is None or value == "" or isinstance(value, str) and not value.strip():
        errors.append(f"{path}.value: required physical value")
        return value
    if isinstance(value, bool):
        errors.append(f"{path}.value: boolean is not a physical value")
        return value
    if isinstance(value, (list, dict)):
        errors.append(f"{path}.value: expected scalar physical value")
        return value
    if isinstance(value, float) and not math.isfinite(value):
        errors.append(f"{path}.value: expected finite value")
        return value
    if isinstance(value, str) and value.strip().lower() in SENTINEL_VALUES:
        errors.append(f"{path}.value: placeholder values are forbidden")
    return value


def _valid_version(value: JsonValue) -> bool:
    if isinstance(value, bool) or value is None:
        return False
    if isinstance(value, (int, float)):
        return math.isfinite(value) and value >= 0
    if not isinstance(value, str) or value.strip().lower() in VERSION_SENTINELS:
        return False
    return len(value) <= 64 and VERSION_PATTERN.fullmatch(value) is not None


def _positive_number(root: JsonMap, path: str, errors: list[str]) -> None:
    value = _get(root, path)
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        errors.append(f"{path}: expected a positive finite number")
        return
    if not math.isfinite(value) or value <= 0:
        errors.append(f"{path}: expected a positive finite number")


def _validate_serial(root: JsonMap, errors: list[str]) -> None:
    device = _get(root, "serial.stable_symlink.value")
    if not isinstance(device, str) or not device.startswith("/dev/serial/by-id/"):
        errors.append("serial.stable_symlink.value: must use /dev/serial/by-id stable identity")
    elif any(character in device for character in "*?[]"):
        errors.append("serial.stable_symlink.value: wildcard devices are unsafe")
    baud = _get(root, "serial.baud_rate.value")
    if isinstance(baud, bool) or not isinstance(baud, int) or baud <= 0:
        errors.append("serial.baud_rate.value: expected a positive integer")
    if _get(root, "serial.data_bits.value") not in (7, 8):
        errors.append("serial.data_bits.value: supported values are 7 or 8")
    if _get(root, "serial.parity.value") not in ("none", "even", "odd"):
        errors.append("serial.parity.value: unsupported parity")
    if _get(root, "serial.stop_bits.value") not in (1, 2):
        errors.append("serial.stop_bits.value: supported values are 1 or 2")


def _validate_network(root: JsonMap, errors: list[str]) -> None:
    addresses: list[ipaddress.IPv4Address] = []
    for path in ("lidar.ip.value", "lidar.host_ip.value"):
        value = _get(root, path)
        try:
            address = ipaddress.ip_address(value) if isinstance(value, str) else None
        except ValueError:
            address = None
        if not isinstance(address, ipaddress.IPv4Address) or address.is_unspecified or address.is_loopback:
            errors.append(f"{path}: expected a usable IPv4 address")
        else:
            addresses.append(address)
    if len(addresses) == 2 and addresses[0] == addresses[1]:
        errors.append("lidar.host_ip.value: must differ from lidar.ip.value")
    seen_ports: set[int] = set()
    for key in ("command", "push", "point", "imu", "log"):
        path = f"lidar.ports.{key}.value"
        value = _get(root, path)
        if isinstance(value, bool) or not isinstance(value, int) or not 1 <= value <= 65535:
            errors.append(f"{path}: expected port in range 1..65535")
        elif value in seen_ports:
            errors.append(f"{path}: port collides with another LiDAR channel")
        else:
            seen_ports.add(value)


def _validate_topics(root: JsonMap, errors: list[str]) -> None:
    seen: dict[str, str] = {}
    for key in TOPIC_KEYS:
        base = f"topics.{key}"
        name = _get(root, f"{base}.name")
        if not isinstance(name, str) or not name.startswith("/") or name == "/":
            errors.append(f"{base}.name: expected an absolute ROS topic")
        elif name in seen:
            errors.append(f"{base}.name: collides with {seen[name]}")
        else:
            seen[name] = f"{base}.name"
        if name != NORMALIZED_TOPICS[key]:
            errors.append(f"{base}.name: expected normalized topic {NORMALIZED_TOPICS[key]}")
        if not _present(_get(root, f"{base}.type")):
            errors.append(f"{base}.type: required ROS interface type")
        for field, allowed in QOS_VALUES.items():
            path = f"{base}.qos.{field}"
            if _get(root, path) not in allowed:
                errors.append(f"{path}: unsupported QoS value")
        depth = _get(root, f"{base}.qos.depth")
        if isinstance(depth, bool) or not isinstance(depth, int) or depth <= 0:
            errors.append(f"{base}.qos.depth: expected a positive integer")


def _validate_perception(
    root: JsonMap, profile_dir: Path, errors: list[str]
) -> None:
    perception = root.get("perception")
    if not isinstance(perception, dict):
        errors.append(
            "perception: expected a mapping with radar_equipped and mask_id_enabled"
        )
        return
    radar_equipped = perception.get("radar_equipped")
    if not isinstance(radar_equipped, bool):
        errors.append(
            "perception.radar_equipped: required boolean (radar hardware fact; "
            "false until confirmed equipped)"
        )
    mask_id_enabled = perception.get("mask_id_enabled")
    if not isinstance(mask_id_enabled, bool):
        errors.append("perception.mask_id_enabled: required boolean")
    if mask_id_enabled is True:
        for field in ("color_map_file", "yaml_file"):
            path_value = perception.get(field)
            if not isinstance(path_value, str) or not path_value.strip():
                errors.append(
                    f"perception.{field}: required readable file path when "
                    "mask_id_enabled is true"
                )
                continue
            candidate = Path(path_value)
            resolved = candidate if candidate.is_absolute() else profile_dir / candidate
            if not resolved.is_file():
                errors.append(
                    f"perception.{field}: color-map artifact must be a readable file"
                )


def _validate_cameras(root: JsonMap, errors: list[str]) -> None:
    cameras = root.get("cameras")
    if not isinstance(cameras, list) or not cameras:
        errors.append("cameras: requires at least one identified camera")
        return
    seen_serials: set[str] = set()
    for index, camera in enumerate(cameras):
        path = f"cameras[{index}]"
        if not isinstance(camera, dict):
            errors.append(f"{path}: expected a camera mapping")
            continue
        for field in ("name", "frame"):
            if not _present(camera.get(field)):
                errors.append(f"{path}.{field}: required non-empty string")
        serial = camera.get("serial_number")
        if not isinstance(serial, dict):
            errors.append(f"{path}.serial_number.value: required physical value")
            continue
        value = serial.get("value")
        if not _present(value):
            errors.append(f"{path}.serial_number.value: required camera serial")
        elif value in seen_serials:
            errors.append(f"{path}.serial_number.value: duplicate camera serial")
        else:
            seen_serials.add(value)


def validate_profile(root: JsonMap, profile_path: Path) -> tuple[str, ...]:
    errors: list[str] = []
    if root.get("schema_version") != 1:
        errors.append("schema_version: supported version is 1")
    if not _valid_version(root.get("profile_version")):
        errors.append("profile_version: expected finite numeric or conservative version string")
    if root.get("configured") is not True:
        errors.append("configured: production validation requires true")
    for path in MEASUREMENT_PATHS:
        _measurement(root, path, errors)
    for path in ("firmware.version.value", "firmware.protocol_version.value"):
        if not _valid_version(_get(root, path)):
            errors.append(f"{path}: expected finite numeric or conservative version string")
    for path in (
        "chassis.max_linear_speed.value",
        "chassis.max_angular_speed.value",
        "chassis.watchdog_timeout.value",
    ):
        _positive_number(root, path, errors)
    _validate_serial(root, errors)
    _validate_network(root, errors)
    _validate_topics(root, errors)
    _validate_perception(root, profile_path.resolve().parent, errors)
    _validate_cameras(root, errors)
    if _get(root, "lidar.topic") != _get(root, "topics.lidar.name"):
        errors.append("lidar.topic: must match topics.lidar.name")
    if _get(root, "imu.topic") != _get(root, "topics.imu.name"):
        errors.append("imu.topic: must match topics.imu.name")
    if _get(root, "time_sync.method.value") not in ("ptp", "ntp"):
        errors.append("time_sync.method.value: supported values are ptp or ntp")
    if _get(root, "time_sync.status.value") != "synchronized":
        errors.append("time_sync.status.value: production clock must be synchronized")
    errors.extend(validate_geometry(root))
    errors.extend(validate_evidence(root, profile_path))
    return tuple(errors)
