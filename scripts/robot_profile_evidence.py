from __future__ import annotations

import hashlib
import re
from dataclasses import dataclass, field
from datetime import UTC, datetime, timedelta
from pathlib import Path
from typing import Final, TypeAlias


JsonScalar: TypeAlias = str | int | float | bool | None
JsonValue: TypeAlias = JsonScalar | list["JsonValue"] | dict[str, "JsonValue"]
JsonMap: TypeAlias = dict[str, JsonValue]

MEASUREMENT_PATHS: Final = (
    "firmware.version",
    "firmware.protocol_version",
    "serial.stable_symlink",
    "serial.vid",
    "serial.pid",
    "serial.serial_number",
    "serial.baud_rate",
    "serial.data_bits",
    "serial.parity",
    "serial.stop_bits",
    "lidar.model",
    "lidar.serial_number",
    "lidar.ip",
    "lidar.host_ip",
    "lidar.ports.command",
    "lidar.ports.push",
    "lidar.ports.point",
    "lidar.ports.imu",
    "lidar.ports.log",
    "imu.accelerometer_units",
    "imu.gyroscope_units",
    "imu.time_source",
    "time_sync.method",
    "time_sync.status",
    "chassis.max_linear_speed",
    "chassis.max_angular_speed",
    "chassis.watchdog_timeout",
)
TRANSFORM_PATHS: Final = ("transforms.lidar_to_base", "transforms.imu_to_base")
ALLOWED_SOURCES: Final = frozenset(
    (
        "calibration_run",
        "chassis_test",
        "device_datasheet",
        "device_query",
        "firmware_manifest",
        "navigation_config",
        "network_inventory",
        "protocol_specification",
        "safety_analysis",
        "time_service",
        "udev_inventory",
    )
)
KIND_TIMESTAMP_FIELDS: Final = {
    "volatile_observation": "collected_at",
    "calibration_record": "collected_at",
    "static_document": "source_date",
}
POLICY_LIMITS: Final = {
    "volatile_max_age_days": 30,
    "calibration_max_age_days": 730,
    "static_document_max_age_days": 3650,
}
KIND_POLICY_FIELDS: Final = {
    "volatile_observation": "volatile_max_age_days",
    "calibration_record": "calibration_max_age_days",
    "static_document": "static_document_max_age_days",
}
SHA256_PATTERN: Final = re.compile(r"^[0-9a-f]{64}$")


@dataclass(frozen=True, slots=True)
class EvidencePolicy:
    volatile_max_age_days: int
    calibration_max_age_days: int
    static_document_max_age_days: int

    def age_for(self, evidence_kind: str) -> timedelta:
        ages = {
            "volatile_max_age_days": self.volatile_max_age_days,
            "calibration_max_age_days": self.calibration_max_age_days,
            "static_document_max_age_days": self.static_document_max_age_days,
        }
        return timedelta(days=ages[KIND_POLICY_FIELDS[evidence_kind]])


@dataclass(frozen=True, slots=True)
class EvidenceState:
    profile_dir: Path
    policy: EvidencePolicy
    now: datetime
    errors: list[str]
    digests: dict[Path, str] = field(default_factory=dict)


def _get(root: JsonMap, path: str) -> JsonValue:
    current: JsonValue = root
    for component in path.split("."):
        if not isinstance(current, dict):
            return None
        current = current.get(component)
    return current


def _parse_policy(root: JsonMap, errors: list[str]) -> EvidencePolicy:
    policy = root.get("evidence_policy")
    values: list[int] = []
    for field_name, hard_limit in POLICY_LIMITS.items():
        path = f"evidence_policy.{field_name}"
        value = policy.get(field_name) if isinstance(policy, dict) else None
        if isinstance(value, bool) or not isinstance(value, int) or not 1 <= value <= hard_limit:
            errors.append(f"{path}: expected integer in range 1..{hard_limit}")
            values.append(1)
        else:
            values.append(value)
    return EvidencePolicy(values[0], values[1], values[2])


def _parse_utc(value: JsonValue, path: str, errors: list[str]) -> datetime | None:
    if not isinstance(value, str) or not value.endswith("Z"):
        errors.append(f"{path}: expected UTC timestamp ending in Z")
        return None
    try:
        parsed = datetime.fromisoformat(value.removesuffix("Z") + "+00:00")
    except ValueError:
        errors.append(f"{path}: expected ISO-8601 UTC timestamp")
        return None
    if parsed.tzinfo != UTC:
        errors.append(f"{path}: expected UTC timestamp")
        return None
    return parsed


def _digest(path: Path, state: EvidenceState) -> str | None:
    if path in state.digests:
        return state.digests[path]
    try:
        with path.open("rb") as evidence_file:
            digest = hashlib.file_digest(evidence_file, "sha256").hexdigest()
    except OSError:
        return None
    state.digests[path] = digest
    return digest


def _validate_record(value: JsonValue, path: str, state: EvidenceState) -> None:
    if not isinstance(value, dict):
        state.errors.append(f"{path}: expected structured evidence record")
        return
    evidence_path = value.get("path")
    resolved_path: Path | None = None
    if not isinstance(evidence_path, str) or not evidence_path.strip():
        state.errors.append(f"{path}.path: required file path")
    else:
        candidate = Path(evidence_path)
        resolved_path = candidate if candidate.is_absolute() else state.profile_dir / candidate
        if not resolved_path.is_file():
            state.errors.append(f"{path}.path: evidence must be an existing regular file")
    expected_digest = value.get("sha256")
    if not isinstance(expected_digest, str) or SHA256_PATTERN.fullmatch(expected_digest) is None:
        state.errors.append(f"{path}.sha256: expected lowercase SHA-256 digest")
    elif resolved_path is not None and resolved_path.is_file():
        actual_digest = _digest(resolved_path, state)
        if actual_digest != expected_digest:
            state.errors.append(f"{path}.sha256: digest does not match evidence file")
    evidence_kind = value.get("evidence_kind")
    if not isinstance(evidence_kind, str) or evidence_kind not in KIND_TIMESTAMP_FIELDS:
        state.errors.append(f"{path}.evidence_kind: unsupported evidence kind")
        return
    timestamp_field = KIND_TIMESTAMP_FIELDS[evidence_kind]
    timestamp_path = f"{path}.{timestamp_field}"
    timestamp = _parse_utc(value.get(timestamp_field), timestamp_path, state.errors)
    if timestamp is None:
        return
    if timestamp > state.now:
        state.errors.append(f"{timestamp_path}: evidence date is in the future")
    elif state.now - timestamp > state.policy.age_for(evidence_kind):
        state.errors.append(f"{timestamp_path}: evidence exceeds configured maximum age")


def _validate_target(value: JsonValue, path: str, state: EvidenceState) -> None:
    if not isinstance(value, dict):
        return
    source = value.get("source")
    if not isinstance(source, str) or source not in ALLOWED_SOURCES:
        state.errors.append(f"{path}.source: unsupported evidence source")
    _validate_record(value.get("evidence"), f"{path}.evidence", state)


def validate_evidence(root: JsonMap, profile_path: Path) -> tuple[str, ...]:
    errors: list[str] = []
    state = EvidenceState(
        profile_dir=profile_path.resolve().parent,
        policy=_parse_policy(root, errors),
        now=datetime.now(UTC),
        errors=errors,
    )
    for path in MEASUREMENT_PATHS:
        _validate_target(_get(root, path), path, state)
    cameras = root.get("cameras")
    if isinstance(cameras, list):
        for index, camera in enumerate(cameras):
            serial = camera.get("serial_number") if isinstance(camera, dict) else None
            _validate_target(serial, f"cameras[{index}].serial_number", state)
    for path in TRANSFORM_PATHS:
        _validate_target(_get(root, path), path, state)
    transforms = _get(root, "transforms.cameras")
    if isinstance(transforms, list):
        for index, transform in enumerate(transforms):
            _validate_target(transform, f"transforms.cameras[{index}]", state)
    return tuple(errors)
