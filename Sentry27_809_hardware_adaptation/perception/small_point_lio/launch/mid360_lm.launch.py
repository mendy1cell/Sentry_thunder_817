import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import EqualsSubstitution, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('small_point_lio')
    config_yaml = os.path.join(pkg, 'config', 'mid360_lm.yaml')

    backend = LaunchConfiguration('backend', default='enabled')
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    lidar_type = LaunchConfiguration('lidar_type', default='livox_custom_msg')

    lm_node = Node(
        package='small_point_lio',
        executable='small_point_lio_node',
        name='rose_navigation_lm_node',
        output='screen',
        parameters=[config_yaml,
                    {'use_sim_time': use_sim_time,
                     'small_point_lio.lidar_type': lidar_type}],
        condition=IfCondition(EqualsSubstitution(backend, 'enabled')),
    )

    return LaunchDescription([
        # The upstream launch published an identity static TF
        # base_link -> livox_frame. The HERO adaptation removes it: static
        # transforms come from the robot profile / robot_state_publisher,
        # and only the selected localization backend owns dynamic TF.
        DeclareLaunchArgument('backend', default_value='enabled',
                              description='enabled|disabled'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('lidar_type', default_value='livox_custom_msg'),
        lm_node,
    ])
