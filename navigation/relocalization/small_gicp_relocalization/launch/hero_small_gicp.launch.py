"""HERO normalized small_gicp first-tier relocalization launch.

Requires an explicit prior map path; the node fails closed without one.
The only exception is `self_map:=true` (no prior map at all: the map frame is
the LIO odom frame at the start and the node builds a map of its own scans);
it excludes `prior_pcd` and `map_bundle`.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def validate_prior_map(context, *args, **kwargs):
    prior_map = LaunchConfiguration('prior_pcd').perform(context)
    map_bundle = LaunchConfiguration('map_bundle').perform(context)
    self_map = LaunchConfiguration('self_map').perform(context)
    if self_map not in ('true', 'false'):
        raise RuntimeError(
            f"self_map must be 'true' or 'false', got '{self_map}'")
    if self_map == 'true':
        # The self map is the only map: a prior would be a second definition
        # of the map frame (the node refuses it too).
        if prior_map or map_bundle:
            raise RuntimeError(
                'self_map:=true builds its own map and excludes a prior map: '
                'do not pass prior_pcd or map_bundle')
        return []
    if map_bundle:
        # Global relocalization data; the node validates the contents and
        # fails fast on a broken bundle.
        if not os.path.isfile(os.path.join(map_bundle, 'bundle.yaml')):
            raise RuntimeError(
                f'map_bundle is not a bundle directory (no bundle.yaml): '
                f'{map_bundle}; build it with build_map_bundle')
    if not prior_map:
        # An empty prior_pcd falls back to the map.pcd inside the bundle.
        if map_bundle and os.path.isfile(os.path.join(map_bundle, 'map.pcd')):
            return []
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
    map_bundle = LaunchConfiguration('map_bundle')
    self_map = LaunchConfiguration('self_map')

    node = Node(
        package='small_gicp_relocalization',
        executable='small_gicp_relocalization_node',
        name='small_gicp_relocalization',
        output='screen',
        parameters=[config_yaml,
                    {'prior_pcd_file': prior_pcd,
                     'use_sim_time': use_sim_time,
                     'publish_status': publish_status,
                     'require_seed_for_initial_alignment': require_seed,
                     'map_bundle': map_bundle,
                     'self_map.enabled': self_map}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('prior_pcd', default_value='',
                              description='Path to the prior PCD map'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('publish_status', default_value='false',
                              description='publish accept/reject status'),
        DeclareLaunchArgument('require_seed', default_value='false',
                              description='skip first alignment until a seed '
                                          'arrives'),
        DeclareLaunchArgument('map_bundle', default_value='',
                              description='build_map_bundle output directory '
                                          'for global relocalization (same '
                                          'map frame as the prior PCD); '
                                          'empty disables it'),
        DeclareLaunchArgument('self_map', default_value='false',
                              description='no prior map: the map frame is '
                                          'the LIO odom frame at the start '
                                          'and the node builds a self map '
                                          '(excludes prior_pcd and '
                                          'map_bundle)'),
        OpaqueFunction(function=validate_prior_map),
        node,
    ])
