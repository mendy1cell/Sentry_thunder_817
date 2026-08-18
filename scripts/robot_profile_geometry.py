from __future__ import annotations

import math
from typing import TypeAlias


JsonScalar: TypeAlias = str | int | float | bool | None
JsonValue: TypeAlias = JsonScalar | list["JsonValue"] | dict[str, "JsonValue"]
JsonMap: TypeAlias = dict[str, JsonValue]

IDENTITY_MATRIX = (
    (1.0, 0.0, 0.0, 0.0),
    (0.0, 1.0, 0.0, 0.0),
    (0.0, 0.0, 1.0, 0.0),
    (0.0, 0.0, 0.0, 1.0),
)


def _present(value: JsonValue) -> bool:
    return isinstance(value, str) and bool(value.strip())


def _matrix(value: JsonValue, path: str, errors: list[str]) -> tuple[tuple[float, ...], ...] | None:
    if not isinstance(value, list) or len(value) != 4:
        errors.append(f"{path}: expected a 4x4 matrix")
        return None
    rows: list[tuple[float, ...]] = []
    for row_index, row in enumerate(value):
        if not isinstance(row, list) or len(row) != 4:
            errors.append(f"{path}[{row_index}]: expected four finite numbers")
            continue
        parsed_row: list[float] = []
        for column_index, cell in enumerate(row):
            if isinstance(cell, bool) or not isinstance(cell, (int, float)) or not math.isfinite(cell):
                errors.append(f"{path}[{row_index}][{column_index}]: expected a finite number")
                continue
            parsed_row.append(float(cell))
        if len(parsed_row) == 4:
            rows.append(tuple(parsed_row))
    if len(rows) != 4:
        return None
    matrix = tuple(rows)
    if matrix[3] != IDENTITY_MATRIX[3]:
        errors.append(f"{path}[3]: homogeneous row must be [0, 0, 0, 1]")
    return matrix


def _validate_transform(value: JsonValue, path: str, errors: list[str]) -> None:
    if not isinstance(value, dict):
        errors.append(f"{path}: expected a transform mapping")
        return
    parent = value.get("parent")
    child = value.get("child")
    if not _present(parent):
        errors.append(f"{path}.parent: required non-empty string")
    if not _present(child):
        errors.append(f"{path}.child: required non-empty string")
    if _present(parent) and parent == child:
        errors.append(f"{path}.child: must differ from parent frame")
    matrix = _matrix(value.get("matrix"), f"{path}.matrix", errors)
    if matrix is None:
        return
    if matrix == ((0.0, 0.0, 0.0, 0.0),) * 4:
        errors.append(f"{path}.matrix: zero matrix is never a valid transform")
    if matrix == IDENTITY_MATRIX and value.get("identity_measured") is not True:
        errors.append(f"{path}.identity_measured: identity transform requires explicit measured status")
    if value.get("identity_measured") not in (True, False):
        errors.append(f"{path}.identity_measured: required boolean")


def _validate_frames(root: JsonMap, errors: list[str]) -> None:
    frames = root.get("frames")
    if not isinstance(frames, dict):
        errors.append("frames: expected a mapping")
        return
    seen: dict[str, str] = {}
    for key in ("map", "base", "lidar", "imu"):
        value = frames.get(key)
        path = f"frames.{key}"
        if not _present(value):
            errors.append(f"{path}: required non-empty frame")
            continue
        if value in seen:
            errors.append(f"{path}: collides with {seen[value]}")
        else:
            seen[value] = path
    camera_frames = frames.get("cameras")
    if not isinstance(camera_frames, list) or not camera_frames:
        errors.append("frames.cameras: requires at least one camera frame")
        return
    for index, frame in enumerate(camera_frames):
        path = f"frames.cameras[{index}]"
        if not _present(frame):
            errors.append(f"{path}: required non-empty frame")
            continue
        if frame in seen:
            errors.append(f"{path}: collides with {seen[frame]}")
        else:
            seen[frame] = path


def validate_geometry(root: JsonMap) -> tuple[str, ...]:
    errors: list[str] = []
    _validate_frames(root, errors)
    transforms = root.get("transforms")
    if not isinstance(transforms, dict):
        return (*errors, "transforms: expected a mapping")
    _validate_transform(transforms.get("lidar_to_base"), "transforms.lidar_to_base", errors)
    _validate_transform(transforms.get("imu_to_base"), "transforms.imu_to_base", errors)
    frames = root.get("frames")
    if isinstance(frames, dict):
        base_frame = frames.get("base")
        for transform_key, frame_key in (("lidar_to_base", "lidar"), ("imu_to_base", "imu")):
            transform = transforms.get(transform_key)
            if not isinstance(transform, dict):
                continue
            if transform.get("parent") != base_frame:
                errors.append(f"transforms.{transform_key}.parent: must match frames.base")
            if transform.get("child") != frames.get(frame_key):
                errors.append(f"transforms.{transform_key}.child: must match frames.{frame_key}")
    cameras = transforms.get("cameras")
    if not isinstance(cameras, list) or not cameras:
        errors.append("transforms.cameras: requires at least one camera transform")
    else:
        for index, transform in enumerate(cameras):
            _validate_transform(transform, f"transforms.cameras[{index}]", errors)
            if not isinstance(transform, dict) or not isinstance(frames, dict):
                continue
            camera_frames = frames.get("cameras")
            if transform.get("parent") != frames.get("base"):
                errors.append(f"transforms.cameras[{index}].parent: must match frames.base")
            if not isinstance(camera_frames, list) or index >= len(camera_frames):
                errors.append(f"transforms.cameras[{index}].child: missing matching camera frame")
            elif transform.get("child") != camera_frames[index]:
                errors.append(f"transforms.cameras[{index}].child: must match frames.cameras[{index}]")
    return tuple(errors)
