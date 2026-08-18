import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory('shinji'), 'config', 'config.json')

    config_file = LaunchConfiguration('config_file')

    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file',
            default_value=default_config,
            description='Path to shinji config JSON file'),

        ComposableNodeContainer(
            name='shinji_container',
            namespace='',
            package='rclcpp_components',
            executable='component_container',
            composable_node_descriptions=[
                ComposableNode(
                    package='shinji',
                    plugin='shinji::ShinjiNode',
                    name='shinji',
                    parameters=[{'config_file': config_file}],
                ),
            ],
            output='screen',
        ),
    ])
