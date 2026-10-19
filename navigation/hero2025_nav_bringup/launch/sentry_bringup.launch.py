"""Unified Sentry27 top-level bringup (plan phase G1, task 9).

Exactly three user-facing modes compose the contract-driven six-mode
surface in ``modes_launch.py`` (plus the standalone sim entry); this file
owns no nodes, so every serial-ownership and fail-closed invariant is
inherited from the per-mode contracts in
``config/contracts/{launch_modes,sentry_bringup}.yaml``:

    integrated        full robot graph behind the bridge.
                      - device_path given  -> modes_launch mode:=bench_loopback
                        (PTY bench semantics: command chain + decision layer,
                        no localization; vision_targets impossible without
                        the map->odom->base_link chain);
                      - device_path absent -> modes_launch mode:=hardware_smoke
                        with vision_targets + decision composed. hardware_smoke
                        REQUIRES the validated robot profile and refuses before
                        any serial open while sentry27.yaml is configured:false
                        (fail-closed; see docs/deployment/sentry27-bringup.md).
                      Sole MCU writer: hardware_bridge. Sole chassis publisher:
                      fake_vel_transform. Sole referee publisher: hardware_bridge.
    vision_standalone legacy auto-aim only: modes_launch mode:=vision_standalone
                      with rm_serial_driver as the sole MCU writer (explicit
                      device_path, no fallback). hardware_bridge never runs.
    sim               Gazebo Sim 8 arena via sim_launch.py (world/backend/
                      headless pass-through). No physical serial of any kind.

Default (no ``mode`` argument) is the zero-node safe state: nothing
launches, no motion, no serial. Unknown mode names fail the launch before
any node activates.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression

TOP_LEVEL_MODES = ('integrated', 'vision_standalone', 'sim')


def validate_selection(context, *args, **kwargs):
    mode = LaunchConfiguration('mode').perform(context)
    if mode == '':
        return []
    if mode not in TOP_LEVEL_MODES:
        raise RuntimeError(
            f"unsupported top-level mode '{mode}': expected one of "
            f"{', '.join(TOP_LEVEL_MODES)} (or no mode argument for the "
            "zero-node safe default)"
        )
    device = LaunchConfiguration('device_path').perform(context)
    if mode == 'vision_standalone' and not device:
        raise RuntimeError(
            "vision_standalone requires an explicit device_path: "
            "rm_serial_driver opens the MCU serial directly and has no "
            "fallback device"
        )
    if mode == 'sim' and device:
        raise RuntimeError(
            "sim opens no physical serial: unset device_path (the gz arena "
            "is driven by /cmd_vel_chassis, not by a serial transport)"
        )
    return []


def generate_launch_description():
    bringup_pkg = get_package_share_directory('hero2025_nav_bringup')
    mode = LaunchConfiguration('mode')
    namespace = LaunchConfiguration('namespace')
    backend = LaunchConfiguration('backend')
    device_path = LaunchConfiguration('device_path')
    profile_path = LaunchConfiguration('profile_path')
    use_sim_time = LaunchConfiguration('use_sim_time')

    # integrated bench/hardware split: an explicit device_path selects
    # bench_loopback PTY semantics; without one the profile-gated
    # hardware_smoke path runs (bridge refuses before opening serial while
    # the profile is configured:false).
    integrated_mode_value = PythonExpression([
        "'bench_loopback' if '", device_path, "' else 'hardware_smoke'"
    ])
    # target_adapter needs the frame chain bench_loopback does not publish,
    # so vision targets compose on the hardware_smoke path only.
    integrated_vision_targets = PythonExpression([
        "'false' if '", device_path, "' else 'true'"
    ])

    # Perception pass-through (F2 B1): defaults mirror the sentry27 profile
    # facts (mask_id_enabled false, null color-map paths), so the integrated
    # vision seam starts cleanly. Enabling mask_id_enabled:=true here
    # requires profile-backed color_map_file/yaml_file (validated per
    # profile by scripts/robot_profile_validation.py); the node fails
    # closed loudly without them.
    integrated_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_pkg, 'launch', 'modes_launch.py')
        ),
        launch_arguments={
            'mode': integrated_mode_value,
            'namespace': namespace,
            'vision_targets': integrated_vision_targets,
            'decision': 'true',
            'backend': backend,
            'device_path': device_path,
            'profile_path': profile_path,
            'relocalization': LaunchConfiguration('relocalization'),
            'prior_map': LaunchConfiguration('prior_map'),
            'bench_fixture': LaunchConfiguration('bench_fixture'),
            'mask_id_enabled': LaunchConfiguration('mask_id_enabled'),
            'color_map_file': LaunchConfiguration('color_map_file'),
            'yaml_file': LaunchConfiguration('yaml_file'),
            'nav2': LaunchConfiguration('nav2'),
            'lidar_driver': LaunchConfiguration('lidar_driver'),
            'use_sim_time': use_sim_time,
        }.items(),
        condition=IfCondition(
            PythonExpression(["'", mode, "' == 'integrated'"])
        ),
    )

    vision_standalone_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_pkg, 'launch', 'modes_launch.py')
        ),
        launch_arguments={
            'mode': 'vision_standalone',
            'namespace': namespace,
            'device_path': device_path,
            'use_sim_time': use_sim_time,
        }.items(),
        condition=IfCondition(
            PythonExpression(["'", mode, "' == 'vision_standalone'"])
        ),
    )

    # sim owns its clock (sim_launch use_sim_time defaults true); only the
    # arena selection arguments pass through.
    sim_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_pkg, 'launch', 'sim_launch.py')
        ),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'namespace': namespace,
            'backend': backend,
            'headless': LaunchConfiguration('headless'),
        }.items(),
        condition=IfCondition(PythonExpression(["'", mode, "' == 'sim'"])),
    )

    default_log = LogInfo(
        msg='sentry_bringup: no mode selected: zero nodes, no motion, no '
            'serial (pass mode:=integrated | vision_standalone | sim)',
        condition=IfCondition(PythonExpression(["'", mode, "' == ''"])),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace', default_value='',
            description='Top-level namespace for navigation nodes'),
        DeclareLaunchArgument(
            'mode', default_value='',
            description='integrated | vision_standalone | sim; empty default '
                        'is the zero-node safe state'),
        DeclareLaunchArgument(
            'backend', default_value='small_point_lio',
            description='LIO backend for integrated localization and sim'),
        DeclareLaunchArgument(
            'device_path', default_value='',
            description='integrated: PTY slave selects bench_loopback '
                        'semantics; vision_standalone: MCU serial device '
                        '(required); sim: forbidden'),
        DeclareLaunchArgument(
            'profile_path',
            default_value=os.path.join(
                bringup_pkg, 'config', 'robot_profiles', 'sentry27.yaml')),
        DeclareLaunchArgument(
            'relocalization', default_value='none',
            description='integrated/hardware path only: none | small_gicp | '
                        'shinji | auto'),
        DeclareLaunchArgument(
            'prior_map', default_value='',
            description='required when relocalization != none'),
        DeclareLaunchArgument(
            'bench_fixture', default_value='false',
            description='hardware_smoke synthetic bench fixture (integrated '
                        'without device_path only); default off keeps '
                        'zeros-only behavior'),
        DeclareLaunchArgument(
            'mask_id_enabled', default_value='false',
            description='integrated vision seam: autoaim_tracker MaskID '
                        'masking (sentry27 profile perception fact); true '
                        'requires profile-backed color_map_file + yaml_file '
                        'and fails closed without them'),
        DeclareLaunchArgument(
            'color_map_file', default_value='',
            description='color-map image for MaskID masking (required when '
                        'mask_id_enabled:=true)'),
        DeclareLaunchArgument(
            'yaml_file', default_value='',
            description='color-map YAML for MaskID masking (required when '
                        'mask_id_enabled:=true)'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='must stay false outside sim'),
        DeclareLaunchArgument(
            'nav2', default_value='false',
            description='integrated only: compose the full nav2 stack '
                        '(navigation_launch.py + map_server + dog_map) on the '
                        'command chain; default false keeps it fail-closed'),
        DeclareLaunchArgument(
            'lidar_driver', default_value='false',
            description='integrated only: launch the livox lidar driver with '
                        '/sensors remaps; default false keeps it fail-closed'),
        DeclareLaunchArgument(
            'world', default_value='rmuc_2026',
            description='sim arena world'),
        DeclareLaunchArgument(
            'headless', default_value='true',
            description='sim: run only the gz server (no GUI)'),
        OpaqueFunction(function=validate_selection),
        integrated_include,
        vision_standalone_include,
        sim_include,
        default_log,
    ])
