"""Vision target seam composition (task 6, D1-lite; F2 B1 fix).

Opt-in include from modes_launch.py (`vision_targets:=true`, default false;
localization-running modes only). Composes:

    target_adapter  /tracker/target (auto_aim_interfaces/Target, vision
                    odom frame from the message header)
                    -> /tracker/autoaim (interfaces/TrackerOutput,
                    base_link), fail-closed on missing/stale TF.
    autoaim_tracker /tracker/autoaim + /tracker/radar -> /global_targets
                    (map frame) for the behavior tree.

Perception arguments (F2 B1): `mask_id_enabled` defaults to 'false' — the
sentry27.yaml robot-profile fact `perception.mask_id_enabled: false` with
null color-map paths. With the mask disabled the node starts cleanly on
empty paths (no color map required). Enabling `mask_id_enabled:=true`
requires supplying profile-backed `color_map_file`/`yaml_file` artifacts
(readable files validated per profile by scripts/robot_profile_validation.py);
without them the node fails closed loudly at startup by design (task 7).
Other nav_cv_bridge parameters (radar thresholds) stay at their package
defaults here. AutoAim (camera, detector, tracker) is not composed here: it
runs as a separate process from vision/autoaim and talks to hardware_bridge
over shared memory (bridge republishes its target on /tracker/target).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    mask_id_enabled = LaunchConfiguration('mask_id_enabled')
    color_map_file = LaunchConfiguration('color_map_file')
    yaml_file = LaunchConfiguration('yaml_file')

    target_adapter = Node(
        package='target_adapter',
        executable='target_adapter_node',
        name='target_adapter',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'child_frame': 'base_link',
            'timeout_sec': 0.05,
            'stale_age_sec': 1.0,
        }],
    )

    autoaim_tracker = Node(
        package='nav_cv_bridge',
        executable='autoaim_tracker_node',
        name='autoaim_tracker',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'mask_id_enabled': mask_id_enabled,
            # value_type=str keeps empty and numeric-looking paths strings
            # (plain substitutions would be YAML-evaluated: '' -> null).
            'color_map_file':
                ParameterValue(color_map_file, value_type=str),
            'yaml_file': ParameterValue(yaml_file, value_type=str),
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'mask_id_enabled', default_value='false',
            description='sentry27 profile perception.mask_id_enabled fact; '
                        'true requires color_map_file + yaml_file (fails '
                        'closed without them)'),
        DeclareLaunchArgument(
            'color_map_file', default_value='',
            description='profile-backed color-map image path (required '
                        'when mask_id_enabled:=true)'),
        DeclareLaunchArgument(
            'yaml_file', default_value='',
            description='profile-backed color-map YAML path (required '
                        'when mask_id_enabled:=true)'),
        target_adapter,
        autoaim_tracker,
    ])
