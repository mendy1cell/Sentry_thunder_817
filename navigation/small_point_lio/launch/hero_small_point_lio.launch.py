import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import EqualsSubstitution, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('small_point_lio')
    config_yaml = os.path.join(pkg, 'config', 'hero_normalized.yaml')

    backend = LaunchConfiguration('backend', default='enabled')
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    world_frame = LaunchConfiguration('world_frame', default='map')
    lidar_topic = LaunchConfiguration('lidar_topic', default='/sensors/lidar')
    imu_topic = LaunchConfiguration('imu_topic', default='/sensors/imu')
    lidar_type = LaunchConfiguration('lidar_type', default='livox_pointcloud2')
    save_pcd = LaunchConfiguration('save_pcd', default='false')
    imu_acc_norm = LaunchConfiguration('imu_acc_norm', default='1.0')
    imu_satu_acc = LaunchConfiguration('imu_satu_acc', default='3.0')
    imu_extrinsic_T = LaunchConfiguration(
        'imu_extrinsic_T', default='[-0.011, 0.02329, -0.04412]')

    lm_node = Node(
        package='small_point_lio',
        executable='small_point_lio_node',
        name='small_point_lio',
        output='screen',
        parameters=[
            config_yaml,
            {
                'small_point_lio.world_frame': world_frame,
                'small_point_lio.lidar_topic': lidar_topic,
                'small_point_lio.imu_topic': imu_topic,
                'small_point_lio.lidar_type': lidar_type,
                'small_point_lio.save_pcd': save_pcd,
                'small_point_lio.acc_norm': imu_acc_norm,
                'small_point_lio.satu_acc': imu_satu_acc,
                'small_point_lio.extrinsic_T': imu_extrinsic_T,
                'use_sim_time': use_sim_time,
            },
        ],
        condition=IfCondition(EqualsSubstitution(backend, 'enabled')),
    )

    disabled_log = LogInfo(
        msg='small_point_lio backend disabled: no node launched, no sensor input opened',
        condition=IfCondition(EqualsSubstitution(backend, 'disabled')),
    )

    return LaunchDescription([
        DeclareLaunchArgument('backend', default_value='enabled',
                              description='enabled|disabled; disabled opens no sensor input'),
        DeclareLaunchArgument('world_frame', default_value='map',
                              description='world frame: map (default) or odom '
                                          'when a relocalization node owns map->odom'),
        DeclareLaunchArgument('lidar_topic', default_value='/sensors/lidar'),
        DeclareLaunchArgument('imu_topic', default_value='/sensors/imu'),
        DeclareLaunchArgument('lidar_type', default_value='livox_pointcloud2'),
        DeclareLaunchArgument('save_pcd', default_value='false'),
        DeclareLaunchArgument(
            'imu_acc_norm', default_value='1.0',
            description='raw accelerometer magnitude: 1.0 for g, 9.81 for m/s^2'),
        DeclareLaunchArgument(
            'imu_satu_acc', default_value='3.0',
            description='raw accelerometer saturation threshold in the input unit'),
        DeclareLaunchArgument(
            'imu_extrinsic_T', default_value='[-0.011, 0.02329, -0.04412]',
            description='lidar origin in the IMU frame; default = inverted '
                        'real-car Mid-360 (see hero_normalized.yaml)'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        lm_node,
        disabled_log,
    ])
