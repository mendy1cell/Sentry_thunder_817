from __future__ import annotations

import hashlib
from dataclasses import dataclass
from pathlib import Path
from typing import Final, TypeAlias

import yaml

from runtime_contract_spec import (
    BACKENDS,
    COMMAND_NAMING,
    LEGACY_COMMAND_ALIASES,
    MODE_NAMES,
    MODE_SPECS,
    REFEREE_ADAPTER,
    REFEREE_SOURCES,
    REFEREE_TOPICS,
    RELOCALIZATION_ALLOWED,
    RELOCALIZATION_OWNERS,
    RELOCALIZATION_SEED_PROVIDERS,
    TOP_LEVEL_DEFAULT_SELECTION,
    TOP_LEVEL_ENTRYPOINT,
    TOP_LEVEL_MODE_NAMES,
    TOP_LEVEL_MODE_SPECS,
    TOVISION_ADAPTER,
    TRUSTED_OWNERS,
)


JsonScalar: TypeAlias = str | int | float | bool | None
JsonValue: TypeAlias = JsonScalar | list["JsonValue"] | dict[str, "JsonValue"]
JsonMap: TypeAlias = dict[str, JsonValue]
EXPECTED_METADATA: Final = {
    "schema_version": 1,
    "contract_version": "1.0.0",
    "contract_set": "sentry27-runtime-v1",
}
QOS_KEYS: Final = frozenset(("reliability", "durability", "history", "depth"))
OWNER_SPECS: Final = {
    "nav_command_publishers": ["nav2_controller", "test_command_source", "teleop_command_source"],
    "chassis_command_publishers": ["fake_vel_transform"],
    "chassis_command_subscribers": ["hardware_bridge"],
    "spin_command_subscribers": ["fake_vel_transform"],
    "robot_control_subscribers": ["hardware_bridge", "rm_serial_driver"],
    "robot_control_publishers": [TOVISION_ADAPTER["node"]],
    "tovision_publishers": [TOVISION_ADAPTER["publisher"]],
    "tovision_subscribers": [TOVISION_ADAPTER["node"]],
    "carrot_pose_publishers": ["hero_mpc_controller"],
    "rune_carrot_pose_publishers": ["decision_node"],
    "mcu_writers": ["hardware_bridge"],
}


@dataclass(frozen=True, slots=True)
class ContractParseError(Exception):
    path: str
    detail: str

    def __str__(self) -> str:
        return f"{self.path}: {self.detail}"


@dataclass(frozen=True, slots=True)
class RuntimeContractSet:
    localization: JsonMap
    control: JsonMap
    referee: JsonMap
    localization_path: Path
    control_path: Path
    referee_path: Path


class UniqueKeyLoader(yaml.SafeLoader):
    pass


def _construct_mapping(
    loader: UniqueKeyLoader,
    node: yaml.nodes.MappingNode,
    deep: bool = False,
) -> JsonMap:
    mapping: JsonMap = {}
    for key_node, value_node in node.value:
        key = loader.construct_object(key_node, deep=deep)
        if not isinstance(key, str):
            raise ContractParseError(path="root", detail="mapping keys must be strings")
        if key in mapping:
            raise ContractParseError(path=key, detail="duplicate key")
        mapping[key] = loader.construct_object(value_node, deep=deep)
    return mapping


UniqueKeyLoader.add_constructor(
    yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG,
    _construct_mapping,
)


def load_contract(path: Path) -> JsonMap:
    loaded: JsonValue = yaml.load(path.read_text(encoding="utf-8"), Loader=UniqueKeyLoader)
    if not isinstance(loaded, dict):
        raise ContractParseError(path="root", detail="root must be a mapping")
    return loaded


def _get(root: JsonMap, path: str) -> JsonValue:
    current: JsonValue = root
    for component in path.split("."):
        if not isinstance(current, dict):
            return None
        current = current.get(component)
    return current


def _expect(root: JsonMap, path: str, expected: JsonValue, errors: list[str]) -> None:
    if _get(root, path) != expected:
        errors.append(f"{path}: expected {expected!r}")


def _keys(root: JsonMap, path: str, allowed: frozenset[str], errors: list[str]) -> None:
    value = root if not path else _get(root, path)
    if not isinstance(value, dict):
        errors.append(f"{path or 'root'}: expected a mapping")
        return
    for key in value:
        if key not in allowed:
            errors.append(f"{path + '.' if path else ''}{key}: unknown key")
    for key in sorted(allowed):
        if key not in value:
            errors.append(f"{path + '.' if path else ''}{key}: required key")


def _unique(root: JsonMap, path: str, errors: list[str]) -> None:
    value = _get(root, path)
    if not isinstance(value, list):
        errors.append(f"{path}: expected a list")
        return
    strings = [item for item in value if isinstance(item, str)]
    if len(strings) != len(value) or len(strings) != len(set(strings)):
        errors.append(f"{path}: requires unique trusted names")
    if any(item not in TRUSTED_OWNERS for item in strings):
        errors.append(f"{path}: contains an untrusted owner name")


def _metadata(root: JsonMap, prefix: str, errors: list[str]) -> None:
    for key, expected in EXPECTED_METADATA.items():
        _expect(root, key, expected, errors)
        if errors and errors[-1].startswith(f"{key}:"):
            errors[-1] = f"{prefix}.{errors[-1]}"


def _qos(root: JsonMap, path: str, expected: tuple[str, str, str, int], errors: list[str]) -> None:
    _keys(root, path, QOS_KEYS, errors)
    for field, value in zip(("reliability", "durability", "history", "depth"), expected, strict=True):
        _expect(root, f"{path}.{field}", value, errors)


def validate_localization(root: JsonMap) -> tuple[str, ...]:
    errors: list[str] = []
    _keys(root, "", frozenset((*EXPECTED_METADATA, "use_sim_time", "backends", "inputs", "outputs", "transforms", "services")), errors)
    _metadata(root, "localization", errors)
    _expect(root, "use_sim_time", False, errors)
    _keys(root, "backends", frozenset(("allowed", "simultaneous", "output_owner")), errors)
    _expect(root, "backends.allowed", ["super_lio", "small_point_lio", "disabled"], errors)
    _expect(root, "backends.simultaneous", False, errors)
    _expect(root, "backends.output_owner", "selected_backend", errors)
    _keys(root, "inputs", frozenset(("lidar", "imu")), errors)
    input_specs = {
        "lidar": ("/sensors/lidar", "sensor_msgs/msg/PointCloud2", ("best_effort", "volatile", "keep_last", 1)),
        "imu": ("/sensors/imu", "sensor_msgs/msg/Imu", ("best_effort", "volatile", "keep_last", 10)),
    }
    for name, (topic, interface, qos) in input_specs.items():
        base = f"inputs.{name}"
        _keys(root, base, frozenset(("topic", "type", "qos")), errors)
        _expect(root, f"{base}.topic", topic, errors)
        _expect(root, f"{base}.type", interface, errors)
        _qos(root, f"{base}.qos", qos, errors)
    _keys(root, "outputs", frozenset(("odometry", "cloud_registered")), errors)
    _keys(root, "outputs.odometry", frozenset(("topic", "type", "qos", "frame", "child_frame", "owner")), errors)
    for path, expected in (
        ("outputs.odometry.topic", "/localization/odometry"),
        ("outputs.odometry.type", "nav_msgs/msg/Odometry"),
        ("outputs.odometry.frame", "odom"),
        ("outputs.odometry.child_frame", "base_link"),
        ("outputs.odometry.owner", "selected_backend"),
    ):
        _expect(root, path, expected, errors)
    _qos(root, "outputs.odometry.qos", ("reliable", "volatile", "keep_last", 10), errors)
    _keys(root, "outputs.cloud_registered", frozenset(("topic", "type", "qos", "frame", "owner")), errors)
    for path, expected in (
        ("outputs.cloud_registered.topic", "/localization/cloud_registered"),
        ("outputs.cloud_registered.type", "sensor_msgs/msg/PointCloud2"),
        ("outputs.cloud_registered.frame", "odom"),
        ("outputs.cloud_registered.owner", "selected_backend"),
    ):
        _expect(root, path, expected, errors)
    _qos(root, "outputs.cloud_registered.qos", ("best_effort", "volatile", "keep_last", 1), errors)
    _keys(root, "transforms", frozenset(("dynamic", "map_to_odom", "static", "backend_static_tf_allowed", "identity_backend_static_tf_allowed")), errors)
    for name, expected in (
        ("dynamic", ("odom", "base_link", ["selected_backend"])),
        ("map_to_odom", ("map", "odom", ["map_odom_identity", "small_gicp_relocalization", "shinji"])),
        ("static", ("base_link", "profile.frames.lidar", ["robot_state_publisher"])),
    ):
        _keys(root, f"transforms.{name}", frozenset(("parent", "child", "owners")), errors)
        for field, value in zip(("parent", "child", "owners"), expected, strict=True):
            _expect(root, f"transforms.{name}.{field}", value, errors)
        _unique(root, f"transforms.{name}.owners", errors)
    _expect(root, "transforms.backend_static_tf_allowed", False, errors)
    _expect(root, "transforms.identity_backend_static_tf_allowed", False, errors)
    _keys(root, "services", frozenset(("reset", "save_map")), errors)
    for name in ("reset", "save_map"):
        base = f"services.{name}"
        _keys(root, base, frozenset(("name", "type", "owner")), errors)
        _expect(root, f"{base}.name", f"/localization/{name}", errors)
        _expect(root, f"{base}.type", "std_srvs/srv/Trigger", errors)
        _expect(root, f"{base}.owner", "selected_backend", errors)
    return tuple(f"localization.{error}" if not error.startswith("localization.") else error for error in errors)


def validate_control(root: JsonMap) -> tuple[str, ...]:
    errors: list[str] = []
    _keys(root, "", frozenset((*EXPECTED_METADATA, "topics", "owners", "pipeline", "watchdog", "forbidden_direct_paths", "command_naming", "decision_routing")), errors)
    _metadata(root, "control", errors)
    _keys(root, "topics", frozenset(("nav_command", "chassis_command", "spin_command", "robot_control", "tovision_decision", "carrot_pose", "rune_carrot_pose")), errors)
    topic_specs = {
        "nav_command": ("/control/nav_cmd_vel", "geometry_msgs/msg/Twist", ("reliable", "volatile", "keep_last", 10)),
        "chassis_command": ("/control/chassis_cmd_vel", "geometry_msgs/msg/Twist", ("reliable", "volatile", "keep_last", 10)),
        "spin_command": ("/control/spin_cmd", "example_interfaces/msg/Float32", ("reliable", "volatile", "keep_last", 10)),
        "robot_control": ("/robot_control", "rm_decision_interfaces/msg/RobotControl", ("reliable", "volatile", "keep_last", 1)),
        "tovision_decision": ("/tovision", "serial_interfaces/msg/Tovision", ("reliable", "volatile", "keep_last", 1)),
        "carrot_pose": ("/carrot_pose", "interfaces/msg/NavOutput", ("best_effort", "volatile", "keep_last", 5)),
        "rune_carrot_pose": ("/rune_carrot_pose", "interfaces/msg/NavOutput", ("best_effort", "volatile", "keep_last", 5)),
    }
    for name, (topic, interface, qos) in topic_specs.items():
        base = f"topics.{name}"
        _keys(root, base, frozenset(("name", "type", "qos")), errors)
        _expect(root, f"{base}.name", topic, errors)
        _expect(root, f"{base}.type", interface, errors)
        _qos(root, f"{base}.qos", qos, errors)
    owner_specs = OWNER_SPECS
    _keys(root, "owners", frozenset(owner_specs), errors)
    for name, expected in owner_specs.items():
        _expect(root, f"owners.{name}", expected, errors)
        _unique(root, f"owners.{name}", errors)
    routing = {
        "publisher": TOVISION_ADAPTER["publisher"],
        "adapter": TOVISION_ADAPTER["node"],
        "input_topic": TOVISION_ADAPTER["input_topic"],
        "output_topic": TOVISION_ADAPTER["output_topic"],
        "spin_translation": TOVISION_ADAPTER["spin_translation"],
    }
    _keys(root, "decision_routing", frozenset(routing), errors)
    for name, expected in routing.items():
        _expect(root, f"decision_routing.{name}", expected, errors)
    pipeline = {
        "nav_command_input": "/control/nav_cmd_vel",
        "transform": "fake_vel_transform",
        "chassis_command_output": "/control/chassis_cmd_vel",
        "bridge": "hardware_bridge",
        "mcu_writer": "hardware_bridge",
    }
    _keys(root, "pipeline", frozenset(pipeline), errors)
    for name, expected in pipeline.items():
        _expect(root, f"pipeline.{name}", expected, errors)
    _keys(root, "watchdog", frozenset(("owner", "zero_command_required")), errors)
    _expect(root, "watchdog.owner", "hardware_bridge", errors)
    _expect(root, "watchdog.zero_command_required", True, errors)
    forbidden = [f"{source} -> {destination}" for source in ("planner", "teleop_command_source", "lio_backend", "test_command_source", "rose") for destination in ("chassis", "mcu")]
    _expect(root, "forbidden_direct_paths", forbidden, errors)
    _validate_command_naming(root, errors)
    return tuple(f"control.{error}" if not error.startswith("control.") else error for error in errors)


def _validate_command_naming(root: JsonMap, errors: list[str]) -> None:
    base = "command_naming"
    _keys(root, base, frozenset(("canonical_chassis", "canonical_spin", "canonical_robot_control", "remap_policy", "single_chassis_publisher", "legacy_aliases")), errors)
    for field in ("canonical_chassis", "canonical_spin", "canonical_robot_control", "remap_policy", "single_chassis_publisher"):
        _expect(root, f"{base}.{field}", COMMAND_NAMING[field], errors)
    aliases = _get(root, f"{base}.legacy_aliases")
    if not isinstance(aliases, list):
        errors.append(f"{base}.legacy_aliases: expected a list")
        return
    expected_aliases = [
        {"legacy": legacy, "canonical": canonical, "subscriber": subscriber}
        for legacy, canonical, subscriber in LEGACY_COMMAND_ALIASES
    ]
    if aliases != expected_aliases:
        errors.append(f"{base}.legacy_aliases: expected {expected_aliases!r}")


def validate_referee(root: JsonMap) -> tuple[str, ...]:
    errors: list[str] = []
    _keys(root, "", frozenset((*EXPECTED_METADATA, "topics", "sources", "adapter")), errors)
    _metadata(root, "referee", errors)
    _keys(root, "topics", frozenset(REFEREE_TOPICS), errors)
    for name, (topic, interface, qos) in REFEREE_TOPICS.items():
        base = f"topics.{name}"
        _keys(root, base, frozenset(("name", "type", "qos")), errors)
        _expect(root, f"{base}.name", topic, errors)
        _expect(root, f"{base}.type", interface, errors)
        _qos(root, f"{base}.qos", qos, errors)
    _keys(root, "sources", frozenset(REFEREE_SOURCES), errors)
    for name, owners in REFEREE_SOURCES.items():
        _expect(root, f"sources.{name}", list(owners), errors)
        _unique(root, f"sources.{name}", errors)
    _keys(root, "adapter", frozenset(REFEREE_ADAPTER), errors)
    _expect(root, "adapter.node", REFEREE_ADAPTER["node"], errors)
    _expect(root, "adapter.inputs", list(REFEREE_ADAPTER["inputs"]), errors)
    _expect(root, "adapter.output_topic", REFEREE_ADAPTER["output_topic"], errors)
    _expect(root, "adapter.output_type", REFEREE_ADAPTER["output_type"], errors)
    _expect(root, "adapter.consumer", REFEREE_ADAPTER["consumer"], errors)
    return tuple(f"referee.{error}" if not error.startswith("referee.") else error for error in errors)


def _validate_relocalization(root: JsonMap, errors: list[str]) -> None:
    base = "relocalization"
    _keys(root, base, frozenset(("allowed", "default", "backend_world_frame", "prior_map_required", "map_to_odom_owners", "seed_providers")), errors)
    _expect(root, f"{base}.allowed", list(RELOCALIZATION_ALLOWED), errors)
    _expect(root, f"{base}.default", "none", errors)
    _expect(root, f"{base}.backend_world_frame", "odom", errors)
    _expect(root, f"{base}.prior_map_required", True, errors)
    _keys(root, f"{base}.map_to_odom_owners", frozenset(RELOCALIZATION_OWNERS), errors)
    for name, owners in RELOCALIZATION_OWNERS.items():
        _expect(root, f"{base}.map_to_odom_owners.{name}", list(owners), errors)
        _unique(root, f"{base}.map_to_odom_owners.{name}", errors)
    _keys(root, f"{base}.seed_providers", frozenset(RELOCALIZATION_SEED_PROVIDERS), errors)
    for name, providers in RELOCALIZATION_SEED_PROVIDERS.items():
        _expect(root, f"{base}.seed_providers.{name}", list(providers), errors)
        _unique(root, f"{base}.seed_providers.{name}", errors)


def validate_launch_modes(root: JsonMap, contracts: RuntimeContractSet) -> tuple[str, ...]:
    errors: list[str] = []
    _keys(root, "", frozenset((*EXPECTED_METADATA, "contract_digests", "allowed_modes", "modes", "relocalization")), errors)
    _metadata(root, "launch_modes", errors)
    _expect(root, "allowed_modes", list(MODE_NAMES), errors)
    _validate_relocalization(root, errors)
    _keys(root, "contract_digests", frozenset(("localization", "control", "referee")), errors)
    for name, contract, path in (
        ("localization", contracts.localization, contracts.localization_path),
        ("control", contracts.control, contracts.control_path),
        ("referee", contracts.referee, contracts.referee_path),
    ):
        base = f"contract_digests.{name}"
        _keys(root, base, frozenset(("version", "sha256")), errors)
        _expect(root, f"{base}.version", EXPECTED_METADATA["contract_version"], errors)
        _expect(root, f"{base}.version", _get(contract, "contract_version"), errors)
        digest = hashlib.sha256(path.read_bytes()).hexdigest()
        _expect(root, f"{base}.sha256", digest, errors)
    _keys(root, "modes", frozenset(MODE_NAMES), errors)
    owner_fields = ("odom_to_base", "static_base_to_lidar", "chassis_command_publisher", "mcu_writer")
    for name, spec in MODE_SPECS.items():
        base = f"modes.{name}"
        _keys(root, base, frozenset(("backend", "nodes", "required_owners", "profile_requirement", "serial", "publishers", "motion")), errors)
        _expect(root, f"{base}.backend", spec.backend, errors)
        if _get(root, f"{base}.backend") not in BACKENDS:
            errors.append(f"{base}.backend: unsupported backend")
        _keys(root, f"{base}.nodes", frozenset(("allowlist", "required")), errors)
        _expect(root, f"{base}.nodes.allowlist", list(spec.allowlist), errors)
        _expect(root, f"{base}.nodes.required", list(spec.required), errors)
        _unique(root, f"{base}.nodes.allowlist", errors)
        _unique(root, f"{base}.nodes.required", errors)
        required = _get(root, f"{base}.nodes.required")
        if isinstance(required, list) and sum(backend in required for backend in ("super_lio", "small_point_lio")) > 1:
            errors.append(f"{base}.nodes.required: simultaneous backends are forbidden")
        _keys(root, f"{base}.required_owners", frozenset(owner_fields), errors)
        for field, value in zip(owner_fields, spec.owners, strict=True):
            _expect(root, f"{base}.required_owners.{field}", value, errors)
        _expect(root, f"{base}.profile_requirement", spec.profile_requirement, errors)
        _keys(root, f"{base}.serial", frozenset(("open_policy", "transport")), errors)
        _expect(root, f"{base}.serial.open_policy", spec.serial[0], errors)
        _expect(root, f"{base}.serial.transport", spec.serial[1], errors)
        _keys(root, f"{base}.publishers", frozenset(("permitted", "forbidden")), errors)
        _expect(root, f"{base}.publishers.permitted", list(spec.permitted_publishers), errors)
        _expect(root, f"{base}.publishers.forbidden", list(spec.forbidden_publishers), errors)
        _keys(root, f"{base}.motion", frozenset(("policy", "limits")), errors)
        _expect(root, f"{base}.motion.policy", spec.motion[0], errors)
        _expect(root, f"{base}.motion.limits", spec.motion[1], errors)
    return tuple(f"launch_modes.{error}" if not error.startswith("launch_modes.") else error for error in errors)


def validate_sentry_bringup(root: JsonMap, contracts: RuntimeContractSet) -> tuple[str, ...]:
    """Task 9: the unified top-level bringup contract (sentry_bringup.yaml).

    The top level composes launch_modes entries and owns no nodes itself;
    every ownership value here must agree with the underlying MODE_SPECS,
    the control contract's single-writer tables, and the referee tracks.
    """
    errors: list[str] = []
    _keys(root, "", frozenset((*EXPECTED_METADATA, "entrypoint", "allowed_modes", "default_selection", "modes")), errors)
    _metadata(root, "sentry_bringup", errors)
    _expect(root, "entrypoint", TOP_LEVEL_ENTRYPOINT, errors)
    _expect(root, "allowed_modes", list(TOP_LEVEL_MODE_NAMES), errors)
    default_fields = frozenset(TOP_LEVEL_DEFAULT_SELECTION)
    _keys(root, "default_selection", default_fields, errors)
    for field, expected in TOP_LEVEL_DEFAULT_SELECTION.items():
        _expect(root, f"default_selection.{field}", expected, errors)
    _keys(root, "modes", frozenset(TOP_LEVEL_MODE_SPECS), errors)
    for name, spec in TOP_LEVEL_MODE_SPECS.items():
        base = f"modes.{name}"
        _keys(root, base, frozenset(("composes", "underlying_modes", "required_owners", "serial", "fail_closed")), errors)
        _expect(root, f"{base}.composes", spec.composes, errors)
        _expect(root, f"{base}.underlying_modes", list(spec.underlying_modes), errors)
        underlying = _get(root, f"{base}.underlying_modes")
        if isinstance(underlying, list):
            for mode in underlying:
                if mode not in MODE_SPECS:
                    errors.append(f"{base}.underlying_modes: unknown launch mode {mode!r}")
        _keys(root, f"{base}.required_owners", frozenset(pair[0] for pair in spec.required_owners), errors)
        for field, expected in spec.required_owners:
            _expect(root, f"{base}.required_owners.{field}", expected, errors)
        _keys(root, f"{base}.serial", frozenset(("open_policy", "transport")), errors)
        _expect(root, f"{base}.serial.open_policy", spec.serial[0], errors)
        _expect(root, f"{base}.serial.transport", spec.serial[1], errors)
        _keys(root, f"{base}.fail_closed", frozenset(pair[0] for pair in spec.fail_closed), errors)
        for field, expected in spec.fail_closed:
            _expect(root, f"{base}.fail_closed.{field}", expected, errors)
        if isinstance(underlying, list):
            for mode in underlying:
                if mode in MODE_SPECS and MODE_SPECS[mode].owners[3] != spec.required_owners[0][1]:
                    errors.append(
                        f"{base}.underlying_modes.{mode}: disagrees with the "
                        f"top-level MCU writer {spec.required_owners[0][1]!r}"
                    )
    # The control contract tables describe the integrated command chain, so
    # only the integrated top-level mode is cross-checked against them;
    # vision_standalone runs its own driver track and sim runs no chain.
    integrated = dict(TOP_LEVEL_MODE_SPECS["integrated"].required_owners)
    control_owners = contracts.control.get("owners")
    if isinstance(control_owners, dict):
        for field, control_key in (
            ("mcu_writer", "mcu_writers"),
            ("chassis_command_publisher", "chassis_command_publishers"),
            ("carrot_pose_publisher", "carrot_pose_publishers"),
            ("rune_carrot_pose_publisher", "rune_carrot_pose_publishers"),
        ):
            control_list = control_owners.get(control_key)
            if control_list != [integrated[field]]:
                errors.append(
                    f"modes.integrated.required_owners.{field}: "
                    f"{integrated[field]!r} disagrees with "
                    f"control.owners.{control_key}"
                )
    for track_name, owners in REFEREE_SOURCES.items():
        expected = dict(TOP_LEVEL_MODE_SPECS[track_name].required_owners)["referee_publisher"]
        if len(owners) == 1 and owners[0] != expected:
            errors.append(
                f"modes.{track_name}.required_owners.referee_publisher: "
                f"{expected!r} disagrees with referee.sources.{track_name}"
            )
    return tuple(f"sentry_bringup.{error}" if not error.startswith("sentry_bringup.") else error for error in errors)


if __name__ == "__main__":
    # STARTUP.md §4 runs this library as a gate; delegate to the CLI sibling so
    # the no-argument invocation really validates (it used to exit 0 vacuously).
    import validate_runtime_contracts as _cli

    raise SystemExit(_cli.main())
