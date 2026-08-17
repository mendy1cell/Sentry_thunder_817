"""HERO normalized small_gicp first-tier relocalization launch.

Requires an explicit prior map path; the node fails closed without one.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def validate_prior_map(context, *args, **kwargs):
    prior_map = LaunchConfiguration('prior_pcd').perform(context)
    if not prior_map:
        raise RuntimeError(
            'prior_map is required for small_gicp relocalization: '
            'pass prior_pcd:=/path/to/prior.pcd')
    if not os.path.isfile(prior_map):
        raise RuntimeError(f'prior_map does not exist: {prior_map}')
    return []


def generate_launch_description():
    pkg = get_package_share_directory('small_gicp_relocalization')
    config_yaml = os.path.join(pkg, 'config', 'hero_normalized.yaml')
    prior_pcd = LaunchConfiguration('prior_pcd')
    use_sim_time = LaunchConfiguration('use_sim_time')
    publish_status = LaunchConfiguration('publish_status')
    require_seed = LaunchConfiguration('require_seed')

    node = Node(
        package='small_gicp_relocalization',
        executable='small_gicp_relocalization_node',
        name='small_gicp_relocalization',
        output='screen',
        parameters=[config_yaml,
                    {'prior_pcd_file': prior_pcd,
                     'use_sim_time': use_sim_time,
                     'publish_status': publish_status,
                     'require_seed_for_initial_alignment': require_seed}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('prior_pcd', default_value='',
                              description='Path to the prior PCD map'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('publish_status', default_value='false',
                              description='publish accept/reject status for '
                                          'the escalation supervisor'),
        DeclareLaunchArgument('require_seed', default_value='false',
                              description='skip first alignment until a seed '
                                          'arrives (auto mode anti-blind)'),
        OpaqueFunction(function=validate_prior_map),
        node,
    ])
