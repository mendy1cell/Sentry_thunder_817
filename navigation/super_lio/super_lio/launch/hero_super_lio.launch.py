import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import EqualsSubstitution, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_super_lio = get_package_share_directory('super_lio')
    config_yaml = os.path.join(pkg_super_lio, 'config', 'hero_normalized.yaml')

    backend = LaunchConfiguration('backend', default='enabled')
    world_frame = LaunchConfiguration('world_frame', default='map')
    lidar_topic = LaunchConfiguration('lidar_topic', default='/sensors/lidar')
    imu_topic = LaunchConfiguration('imu_topic', default='/sensors/imu')
    lidar_type = LaunchConfiguration('lidar_type', default='3')
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')

    super_lio_node = Node(
        package='super_lio',
        executable='super_lio_node',
        name='super_lio',
        output='screen',
        parameters=[config_yaml, LaunchConfiguration('extra_params_file'),
                    {'lio.ros.world_frame': world_frame,
                     'lio.ros.lidar_topic': lidar_topic,
                     'lio.ros.imu_topic': imu_topic,
                     'lio.sensor.lidar_type': lidar_type,
                     'use_sim_time': use_sim_time}],
        remappings=[('/lio/odom', '/localization/odometry'),
                    ('/lio/cloud_world', '/localization/cloud_registered')],
        condition=IfCondition(
            EqualsSubstitution(backend, 'enabled')),
    )

    disabled_log = LogInfo(
        msg='super_lio backend disabled: no node launched, no sensor input opened',
        condition=IfCondition(
            EqualsSubstitution(backend, 'disabled')),
    )

    return LaunchDescription([
        DeclareLaunchArgument('backend', default_value='enabled',
                              description='enabled|disabled; disabled opens no sensor input'),
        DeclareLaunchArgument('world_frame', default_value='map',
                              description='world frame: map (default) or odom '
                                          'when a relocalization node owns map->odom'),
        DeclareLaunchArgument('lidar_topic', default_value='/sensors/lidar'),
        DeclareLaunchArgument('imu_topic', default_value='/sensors/imu'),
        DeclareLaunchArgument('lidar_type', default_value='3',
                              description='LID_TYPE enum: 1=LIVOX CustomMsg '
                                          '(SENTRY_LIVOX_DRIVER build), '
                                          '3=VELO16 PointCloud2 (default)'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('extra_params_file', default_value=config_yaml,
                              description='Optional environment-specific parameter overrides'),
        super_lio_node,
        disabled_log,
    ])
