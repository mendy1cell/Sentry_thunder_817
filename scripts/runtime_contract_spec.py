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
    "vision_standalone",
    "disabled",
)
BACKENDS: Final = frozenset(("super_lio", "small_point_lio", "disabled"))
RELOCALIZATION_ALLOWED: Final = ("none", "small_gicp", "shinji", "auto")
RELOCALIZATION_OWNERS: Final = {
    "none": ("map_odom_identity",),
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
        "rm_serial_driver",
        "small_gicp_relocalization",
        "shinji",
        "map_odom_identity",
        "target_adapter",
        "autoaim_tracker",
    )
)

MODE_SPECS: Final = {
    "super_lio": ModeSpec(
        backend="super_lio",
        allowlist=("super_lio", "robot_state_publisher", "map_odom_identity",
                   "target_adapter", "autoaim_tracker"),
        required=("super_lio", "robot_state_publisher"),
        owners=("super_lio", "robot_state_publisher", "none", "none"),
        profile_requirement="validated_profile",
        serial=("forbidden", "none"),
        permitted_publishers=(
            "super_lio -> /localization/odometry",
            "super_lio -> /localization/cloud_registered",
            "super_lio -> /tf",
            "robot_state_publisher -> /tf_static",
            "target_adapter -> /tracker/autoaim",
            "autoaim_tracker -> /global_targets",
            "autoaim_tracker -> /MaskID",
            "autoaim_tracker -> /autoaim_tracker/global_targets_marker",
            "map_odom_identity -> /tf_static",
        ),
        forbidden_publishers=(
            "super_lio -> /tf_static",
            "super_lio -> /control/chassis_cmd_vel",
            "super_lio -> mcu",
            "hardware_bridge -> mcu",
            "rm_serial_driver -> mcu",
        ),
        motion=("no_motion", "none"),
    ),
    "small_point_lio": ModeSpec(
        backend="small_point_lio",
        allowlist=("small_point_lio", "robot_state_publisher",
                   "map_odom_identity", "target_adapter", "autoaim_tracker"),
        required=("small_point_lio", "robot_state_publisher"),
        owners=("small_point_lio", "robot_state_publisher", "none", "none"),
        profile_requirement="validated_profile",
        serial=("forbidden", "none"),
        permitted_publishers=(
            "small_point_lio -> /localization/odometry",
            "small_point_lio -> /localization/cloud_registered",
            "small_point_lio -> /tf",
            "robot_state_publisher -> /tf_static",
            "target_adapter -> /tracker/autoaim",
            "autoaim_tracker -> /global_targets",
            "autoaim_tracker -> /MaskID",
            "autoaim_tracker -> /autoaim_tracker/global_targets_marker",
            "map_odom_identity -> /tf_static",
        ),
        forbidden_publishers=(
            "small_point_lio -> /tf_static",
            "small_point_lio -> /control/chassis_cmd_vel",
            "small_point_lio -> mcu",
            "hardware_bridge -> mcu",
            "rm_serial_driver -> mcu",
        ),
        motion=("no_motion", "none"),
    ),
    "replay": ModeSpec(
        backend="super_lio",
        allowlist=("replay_source", "super_lio", "robot_state_publisher",
                   "map_odom_identity", "target_adapter", "autoaim_tracker"),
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
            "target_adapter -> /tracker/autoaim",
            "autoaim_tracker -> /global_targets",
            "autoaim_tracker -> /MaskID",
            "autoaim_tracker -> /autoaim_tracker/global_targets_marker",
            "map_odom_identity -> /tf_static",
        ),
        forbidden_publishers=(
            "replay_source -> /control/chassis_cmd_vel",
            "replay_source -> mcu",
            "super_lio -> /tf_static",
            "hardware_bridge -> mcu",
            "rm_serial_driver -> mcu",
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
            "hardware_bridge -> /vision_state",
            "hardware_bridge -> /gimbal_state",
            "hardware_bridge -> /tf",
            "hardware_bridge -> /aiming_point",
            "hardware_bridge -> /all_robot_hp",
            "hardware_bridge -> /robot_status",
            "hardware_bridge -> /game_status",
        ),
        forbidden_publishers=(
            "test_command_source -> /control/chassis_cmd_vel",
            "test_command_source -> mcu",
            "rm_serial_driver -> mcu",
        ),
        motion=("synthetic_only", "synthetic_fixture"),
    ),
    "hardware_smoke": ModeSpec(
        backend="super_lio",
        allowlist=(
            "super_lio",
            "robot_state_publisher",
            "map_odom_identity",
            "nav2_controller",
            "test_command_source",
            "bench_reference_source",
            "fake_vel_transform",
            "hardware_bridge",
            "target_adapter",
            "autoaim_tracker",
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
            "map_odom_identity -> /tf_static",
            "nav2_controller -> /control/nav_cmd_vel",
            "test_command_source -> /control/nav_cmd_vel",
            "bench_reference_source -> /localization/odometry",
            "bench_reference_source -> /local_plan",
            "fake_vel_transform -> /control/chassis_cmd_vel",
            "hardware_bridge -> /vision_state",
            "hardware_bridge -> /gimbal_state",
            "hardware_bridge -> /tf",
            "hardware_bridge -> /aiming_point",
            "hardware_bridge -> /all_robot_hp",
            "hardware_bridge -> /robot_status",
            "hardware_bridge -> /game_status",
            "target_adapter -> /tracker/autoaim",
            "autoaim_tracker -> /global_targets",
            "autoaim_tracker -> /MaskID",
            "autoaim_tracker -> /autoaim_tracker/global_targets_marker",
        ),
        forbidden_publishers=(
            "super_lio -> /tf_static",
            "nav2_controller -> /control/chassis_cmd_vel",
            "nav2_controller -> mcu",
            "test_command_source -> /control/chassis_cmd_vel",
            "test_command_source -> mcu",
            "fake_vel_transform -> mcu",
            "rm_serial_driver -> mcu",
        ),
        motion=("profile_bounded", "robot_profile"),
    ),
    "vision_standalone": ModeSpec(
        backend="disabled",
        allowlist=("rm_serial_driver",),
        required=("rm_serial_driver",),
        owners=("none", "none", "none", "rm_serial_driver"),
        profile_requirement="none",
        serial=("required", "pty"),
        permitted_publishers=(
            "rm_serial_driver -> /tracker/target",
            "rm_serial_driver -> /all_robot_hp",
            "rm_serial_driver -> /robot_status",
            "rm_serial_driver -> /game_status",
            "rm_serial_driver -> /tf",
            "rm_serial_driver -> /aiming_point",
            "rm_serial_driver -> /latency",
            "rm_serial_driver -> /tracker/rear_debug",
        ),
        forbidden_publishers=(
            "hardware_bridge -> mcu",
        ),
        motion=("no_motion", "none"),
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
