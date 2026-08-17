from __future__ import annotations

from dataclasses import dataclass
from typing import Final


@dataclass(frozen=True, slots=True)
class ModeSpec:
    backend: str
    allowlist: tuple[str, ...]
    required: tuple[str, ...]
    owners: tuple[str, str, str, str]
    profile_requirement: str
    serial: tuple[str, str]
    permitted_publishers: tuple[str, ...]
    forbidden_publishers: tuple[str, ...]
    motion: tuple[str, str]


MODE_NAMES: Final = (
    "super_lio",
    "small_point_lio",
    "replay",
    "bench_loopback",
    "hardware_smoke",
    "disabled",
)
BACKENDS: Final = frozenset(("super_lio", "small_point_lio", "disabled"))
RELOCALIZATION_ALLOWED: Final = ("none", "small_gicp", "shinji", "auto")
RELOCALIZATION_OWNERS: Final = {
    "small_gicp": ("small_gicp_relocalization",),
    "shinji": ("shinji",),
    "auto": ("small_gicp_relocalization",),
}
RELOCALIZATION_SEED_PROVIDERS: Final = {
    "auto": ("shinji",),
}
TRUSTED_OWNERS: Final = frozenset(
    (
        "none",
        "super_lio",
        "small_point_lio",
        "selected_backend",
        "robot_state_publisher",
        "replay_source",
        "nav2_controller",
        "test_command_source",
        "bench_reference_source",
        "teleop_command_source",
        "fake_vel_transform",
        "hardware_bridge",
        "small_gicp_relocalization",
        "shinji",
    )
)

MODE_SPECS: Final = {
    "super_lio": ModeSpec(
        backend="super_lio",
        allowlist=("super_lio", "robot_state_publisher"),
        required=("super_lio", "robot_state_publisher"),
        owners=("super_lio", "robot_state_publisher", "none", "none"),
        profile_requirement="validated_profile",
        serial=("forbidden", "none"),
        permitted_publishers=(
            "super_lio -> /localization/odometry",
            "super_lio -> /localization/cloud_registered",
            "super_lio -> /tf",
            "robot_state_publisher -> /tf_static",
        ),
        forbidden_publishers=(
            "super_lio -> /tf_static",
            "super_lio -> /control/chassis_cmd_vel",
            "super_lio -> mcu",
        ),
        motion=("no_motion", "none"),
    ),
    "small_point_lio": ModeSpec(
        backend="small_point_lio",
        allowlist=("small_point_lio", "robot_state_publisher"),
        required=("small_point_lio", "robot_state_publisher"),
        owners=("small_point_lio", "robot_state_publisher", "none", "none"),
        profile_requirement="validated_profile",
        serial=("forbidden", "none"),
        permitted_publishers=(
            "small_point_lio -> /localization/odometry",
            "small_point_lio -> /localization/cloud_registered",
            "small_point_lio -> /tf",
            "robot_state_publisher -> /tf_static",
        ),
        forbidden_publishers=(
            "small_point_lio -> /tf_static",
            "small_point_lio -> /control/chassis_cmd_vel",
            "small_point_lio -> mcu",
        ),
        motion=("no_motion", "none"),
    ),
    "replay": ModeSpec(
        backend="super_lio",
        allowlist=("replay_source", "super_lio", "robot_state_publisher"),
        required=("replay_source", "super_lio", "robot_state_publisher"),
        owners=("super_lio", "robot_state_publisher", "none", "none"),
        profile_requirement="none",
        serial=("forbidden", "none"),
        permitted_publishers=(
            "replay_source -> /sensors/lidar",
            "replay_source -> /sensors/imu",
            "super_lio -> /localization/odometry",
            "super_lio -> /localization/cloud_registered",
            "super_lio -> /tf",
            "robot_state_publisher -> /tf_static",
        ),
        forbidden_publishers=(
            "replay_source -> /control/chassis_cmd_vel",
            "replay_source -> mcu",
            "super_lio -> /tf_static",
        ),
        motion=("no_motion", "none"),
    ),
    "bench_loopback": ModeSpec(
        backend="disabled",
        allowlist=("test_command_source", "bench_reference_source", "fake_vel_transform", "hardware_bridge"),
        required=("test_command_source", "bench_reference_source", "fake_vel_transform", "hardware_bridge"),
        owners=("none", "none", "fake_vel_transform", "hardware_bridge"),
        profile_requirement="none",
        serial=("required", "pty"),
        permitted_publishers=(
            "test_command_source -> /control/nav_cmd_vel",
            "bench_reference_source -> /localization/odometry",
            "bench_reference_source -> /local_plan",
            "fake_vel_transform -> /control/chassis_cmd_vel",
        ),
        forbidden_publishers=(
            "test_command_source -> /control/chassis_cmd_vel",
            "test_command_source -> mcu",
        ),
        motion=("synthetic_only", "synthetic_fixture"),
    ),
    "hardware_smoke": ModeSpec(
        backend="super_lio",
        allowlist=(
            "super_lio",
            "robot_state_publisher",
            "nav2_controller",
            "test_command_source",
            "bench_reference_source",
            "fake_vel_transform",
            "hardware_bridge",
        ),
        required=(
            "super_lio",
            "robot_state_publisher",
            "fake_vel_transform",
            "hardware_bridge",
        ),
        owners=(
            "super_lio",
            "robot_state_publisher",
            "fake_vel_transform",
            "hardware_bridge",
        ),
        profile_requirement="validated_profile",
        serial=("required", "profile_device"),
        permitted_publishers=(
            "super_lio -> /localization/odometry",
            "super_lio -> /localization/cloud_registered",
            "super_lio -> /tf",
            "robot_state_publisher -> /tf_static",
            "nav2_controller -> /control/nav_cmd_vel",
            "test_command_source -> /control/nav_cmd_vel",
            "bench_reference_source -> /localization/odometry",
            "bench_reference_source -> /local_plan",
            "fake_vel_transform -> /control/chassis_cmd_vel",
        ),
        forbidden_publishers=(
            "super_lio -> /tf_static",
            "nav2_controller -> /control/chassis_cmd_vel",
            "nav2_controller -> mcu",
            "test_command_source -> /control/chassis_cmd_vel",
            "test_command_source -> mcu",
            "fake_vel_transform -> mcu",
        ),
        motion=("profile_bounded", "robot_profile"),
    ),
    "disabled": ModeSpec(
        backend="disabled",
        allowlist=(),
        required=(),
        owners=("none", "none", "none", "none"),
        profile_requirement="none",
        serial=("forbidden", "none"),
        permitted_publishers=(),
        forbidden_publishers=(
            "any -> /localization/odometry",
            "any -> /localization/cloud_registered",
            "any -> /control/nav_cmd_vel",
            "any -> /control/chassis_cmd_vel",
            "any -> mcu",
        ),
        motion=("no_motion", "none"),
    ),
}
