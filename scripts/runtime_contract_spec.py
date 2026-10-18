from __future__ import annotations

from dataclasses import dataclass
from typing import Final


@dataclass(frozen=True, slots=True)
class TopLevelModeSpec:
    composes: str
    underlying_modes: tuple[str, ...]
    required_owners: tuple[tuple[str, str], ...]
    serial: tuple[str, str]
    fail_closed: tuple[tuple[str, str], ...]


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

# Legacy 526 command names exist only as launch remap targets: remapping is
# the single seam where canonical -> legacy naming converges, so a source-level
# topic rename (which would reintroduce ghost subscribers) is a contract break.
COMMAND_NAMING: Final = {
    "canonical_chassis": "/control/chassis_cmd_vel",
    "canonical_spin": "/control/spin_cmd",
    "canonical_robot_control": "/robot_control",
    "remap_policy": "launch_remap_only",
    "single_chassis_publisher": "fake_vel_transform",
}
LEGACY_COMMAND_ALIASES: Final = (
    ("/cmd_vel_chassis", "/control/chassis_cmd_vel", "rm_serial_driver"),
    ("/cmd_spin", "/control/spin_cmd", "rm_serial_driver"),
)

# Task 8 F2: /tovision -> bridge-owned 0xA3 routing. The frozen MCU protocol
# hero_mapping (sentry_hardware_bridge/config/mcu_protocol.yaml) marks every
# Tovision field unsupported_by_source_protocol with behavior
# leave_unavailable_and_emit_diagnostic, so the adapter forwards only the
# provably-safe zero projection and refuses degree->rad/s translation.
TOVISION_ADAPTER: Final = {
    "node": "tovision_adapter",
    "input_topic": "/tovision",
    "input_type": "serial_interfaces/msg/Tovision",
    "output_topic": "/robot_control",
    "output_type": "rm_decision_interfaces/msg/RobotControl",
    "spin_translation": "forbidden_by_frozen_protocol",
    "publisher": "decision_node",
}

# Task 5 C1: single referee track. Exactly one rm_decision_interfaces
# publisher per mode (bridge in integrated, driver in vision_standalone); the
# referee_adapter converts those three packets into the legacy refree_msg that
# the behavior tree's blackboard already consumes.
REFEREE_TOPICS: Final = {
    "all_robot_hp": ("/all_robot_hp", "rm_decision_interfaces/msg/AllRobotHP", ("reliable", "volatile", "keep_last", 3)),
    "robot_status": ("/robot_status", "rm_decision_interfaces/msg/RobotStatus", ("reliable", "volatile", "keep_last", 10)),
    "game_status": ("/game_status", "rm_decision_interfaces/msg/GameStatus", ("reliable", "volatile", "keep_last", 1)),
    "refree_msg": ("refree_msg", "serial_interfaces/msg/Refree", ("reliable", "volatile", "keep_last", 10)),
}
REFEREE_SOURCES: Final = {
    "integrated": ("hardware_bridge",),
    "vision_standalone": ("rm_serial_driver",),
}
REFEREE_ADAPTER: Final = {
    "node": "referee_adapter",
    "inputs": ("/all_robot_hp", "/robot_status", "/game_status"),
    "output_topic": "refree_msg",
    "output_type": "serial_interfaces/msg/Refree",
    "consumer": "decision_node",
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
        "controller_server",
        "smoother_server",
        "planner_server",
        "behavior_server",
        "bt_navigator",
        "waypoint_follower",
        "velocity_smoother",
        "lifecycle_manager_navigation",
        "map_server",
        "dog_map_node",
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
        "referee_adapter",
        "decision_node",
        "tovision_adapter",
        "hero_mpc_controller",
        "lidar_driver",
    )
)

MODE_SPECS: Final = {
    "super_lio": ModeSpec(
        backend="super_lio",
        allowlist=("super_lio", "robot_state_publisher", "map_odom_identity",
                   "target_adapter", "autoaim_tracker", "lidar_driver"),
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
            "lidar_driver -> /sensors/lidar",
            "lidar_driver -> /sensors/imu",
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
                   "map_odom_identity", "target_adapter", "autoaim_tracker",
                   "lidar_driver"),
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
            "lidar_driver -> /sensors/lidar",
            "lidar_driver -> /sensors/imu",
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
        allowlist=("test_command_source", "bench_reference_source", "fake_vel_transform", "hardware_bridge", "referee_adapter", "decision_node", "tovision_adapter"),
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
            "referee_adapter -> /refree_msg",
            "decision_node -> /tovision",
            "decision_node -> /rune_carrot_pose",
            "decision_node -> /nav_output",
            "decision_node -> /RuneActivateCommand",
            "decision_node -> /arrived_at_goal",
            "decision_node -> /hp_danger_status",
            "decision_node -> /guard_attack_vis",
            "tovision_adapter -> /robot_control",
        ),
        forbidden_publishers=(
            "test_command_source -> /control/chassis_cmd_vel",
            "test_command_source -> mcu",
            "rm_serial_driver -> mcu",
            "decision_node -> /control/chassis_cmd_vel",
            "decision_node -> mcu",
            "tovision_adapter -> mcu",
        ),
        motion=("synthetic_only", "synthetic_fixture"),
    ),
    "hardware_smoke": ModeSpec(
        backend="super_lio",
        allowlist=(
            "super_lio",
            "robot_state_publisher",
            "map_odom_identity",
            "controller_server",
            "smoother_server",
            "planner_server",
            "behavior_server",
            "bt_navigator",
            "waypoint_follower",
            "velocity_smoother",
            "lifecycle_manager_navigation",
            "map_server",
            "dog_map_node",
            "test_command_source",
            "bench_reference_source",
            "fake_vel_transform",
            "hardware_bridge",
            "target_adapter",
            "autoaim_tracker",
            "referee_adapter",
            "decision_node",
            "tovision_adapter",
            "lidar_driver",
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
            "velocity_smoother -> /control/nav_cmd_vel",
            "dog_map_node -> /rog_map/inf_occ",
            "map_server -> /map",
            "controller_server -> /cmd_vel_controller",
            "planner_server -> /plan",
            "smoother_server -> /smoother_server/minco_polynomial_trajectory",
            "bt_navigator -> /navigate_to_pose",
            "bt_navigator -> /navigate_through_poses",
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
            "referee_adapter -> /refree_msg",
            "decision_node -> /tovision",
            "decision_node -> /rune_carrot_pose",
            "decision_node -> /nav_output",
            "decision_node -> /RuneActivateCommand",
            "decision_node -> /arrived_at_goal",
            "decision_node -> /hp_danger_status",
            "decision_node -> /guard_attack_vis",
            "tovision_adapter -> /robot_control",
            "lidar_driver -> /sensors/lidar",
            "lidar_driver -> /sensors/imu",
        ),
        forbidden_publishers=(
            "super_lio -> /tf_static",
            "velocity_smoother -> /control/chassis_cmd_vel",
            "velocity_smoother -> mcu",
            "test_command_source -> /control/chassis_cmd_vel",
            "test_command_source -> mcu",
            "fake_vel_transform -> mcu",
            "rm_serial_driver -> mcu",
            "decision_node -> /control/chassis_cmd_vel",
            "decision_node -> mcu",
            "tovision_adapter -> mcu",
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

# Task 9 unified top-level bringup (plan phase G1): sentry_bringup.launch.py
# composes the six-mode contract surface into exactly three user-facing
# modes. The top level owns NO graph nodes of its own — every node, serial
# policy, and ownership invariant is delegated to the underlying
# launch_modes.yaml contract entries referenced here.
TOP_LEVEL_MODE_NAMES: Final = ("integrated", "vision_standalone", "sim")
TOP_LEVEL_ENTRYPOINT: Final = "sentry_bringup.launch.py"
TOP_LEVEL_DEFAULT_SELECTION: Final = {
    "mode": "",
    "launches_nodes": False,
    "opens_serial": False,
    "policy": "zero_node_safe_state",
}
TOP_LEVEL_MODE_SPECS: Final = {
    "integrated": TopLevelModeSpec(
        composes="modes_launch.py",
        underlying_modes=("hardware_smoke", "bench_loopback"),
        required_owners=(
            ("mcu_writer", "hardware_bridge"),
            ("chassis_command_publisher", "fake_vel_transform"),
            ("referee_publisher", "hardware_bridge"),
            ("carrot_pose_publisher", "hero_mpc_controller"),
            ("rune_carrot_pose_publisher", "decision_node"),
        ),
        serial=("required", "pty_or_profile_device"),
        fail_closed=(
            ("no_device_path_profile_gate", "validated_profile_required_before_serial"),
            ("device_path_selection", "bench_loopback_pty_semantics"),
            ("default_motion", "zero"),
        ),
    ),
    "vision_standalone": TopLevelModeSpec(
        composes="modes_launch.py",
        underlying_modes=("vision_standalone",),
        required_owners=(
            ("mcu_writer", "rm_serial_driver"),
            ("chassis_command_publisher", "none"),
            ("referee_publisher", "rm_serial_driver"),
            ("carrot_pose_publisher", "none"),
            ("rune_carrot_pose_publisher", "none"),
        ),
        serial=("required", "explicit_device"),
        fail_closed=(
            ("device_path_required", "explicit_no_fallback"),
            ("bridge_serial", "forbidden"),
        ),
    ),
    "sim": TopLevelModeSpec(
        composes="sim_launch.py",
        underlying_modes=(),
        required_owners=(
            ("mcu_writer", "none"),
            ("chassis_command_publisher", "none"),
            ("referee_publisher", "none"),
            ("carrot_pose_publisher", "none"),
            ("rune_carrot_pose_publisher", "none"),
        ),
        serial=("forbidden", "none"),
        fail_closed=(
            ("physical_serial", "forbidden"),
        ),
    ),
}
