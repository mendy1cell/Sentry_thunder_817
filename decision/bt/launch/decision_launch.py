"""Decision-layer composition (bt package, plan phase F).

Composes the referee single-track adapter (task 5), the behavior-tree
decision node, and the tovision routing adapter (task 8 F2):

    hardware_bridge (PTY uplink)
        -> /all_robot_hp /robot_status /game_status
        -> referee_adapter -> refree_msg (serial_interfaces/msg/Refree)
        -> decision_node (behavior-tree blackboard consumer)
        -> /tovision (serial_interfaces/msg/Tovision)
        -> tovision_adapter -> /robot_control (the bridge-owned 0xA3
           downlink surface; zero-safe projection only because the frozen
           mcu_protocol.yaml hero_mapping marks every Tovision field
           unsupported_by_source_protocol)

Fail-closed idle (plan phase F1): without referee input the blackboard
keeps its zero-value defaults, the gated trees never reach action nodes,
and the only control output is the zero-safe /robot_control projection —
decision startup cannot move hardware. Un-equipped radar/trigger inputs
stay defined-empty (phase F4).

Included from hero2025_nav_bringup/launch/modes_launch.py behind the
explicit ``decision:=true`` flag (bench_loopback / hardware_smoke only).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bt_share = get_package_share_directory('bt')
    # Practice tree (no referee needed). Match: xml_config_path:=.../RMUL_26_11_13.xml
    default_tree = os.path.join(bt_share, 'config', 'xml', 'PatrolSpin.xml')
    use_sim_time = LaunchConfiguration('use_sim_time')

    referee_adapter = Node(
        package='bt',
        executable='referee_adapter',
        name='referee_adapter',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'competition_type': 1,
            'rune_available': 1,
            'dart_target': 0,
            'max_hp': 600,
        }],
    )

    decision_node = Node(
        package='bt',
        executable='decision_node',
        name='decision_node',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'xml_config_path': LaunchConfiguration('xml_config_path'),
            'is_red_team_': False,
            'cruise_state': 0,
            'global_total_points': 4,
            'radar_equipped': False,
            'trigger_input_enabled': False,
        }],
    )

    tovision_adapter = Node(
        package='bt',
        executable='tovision_adapter',
        name='tovision_adapter',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'xml_config_path', default_value=default_tree,
            description='behavior-tree XML; defaults to the installed '
                        'config/xml/PatrolSpin.xml (practice, no referee); '
                        'use RMUL_26_11_13.xml for matches'),
        referee_adapter,
        decision_node,
        tovision_adapter,
    ])
