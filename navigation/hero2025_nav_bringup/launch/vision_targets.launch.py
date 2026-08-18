"""Vision target seam composition (task 6, D1-lite).

Opt-in include from modes_launch.py (`vision_targets:=true`, default false;
localization-running modes only). Composes:

    target_adapter  /tracker/target (auto_aim_interfaces/Target, vision
                    odom frame from the message header)
                    -> /tracker/autoaim (interfaces/TrackerOutput,
                    base_link), fail-closed on missing/stale TF.
    autoaim_tracker /tracker/autoaim + /tracker/radar -> /global_targets
                    (map frame) for the behavior tree.

nav_cv_bridge node parameters (color maps, radar thresholds) stay at their
package defaults here; task 7 moves them into the robot profile. The full
integrated vision bringup (camera, tracker, serial) is task 9's scope.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')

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
        parameters=[{'use_sim_time': use_sim_time}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        target_adapter,
        autoaim_tracker,
    ])
