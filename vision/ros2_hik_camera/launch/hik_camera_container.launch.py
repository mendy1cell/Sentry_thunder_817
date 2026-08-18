from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

def generate_launch_description():
    return LaunchDescription([
        ComposableNodeContainer(
            name='hik_camera_omponent_container',
            namespace='',
            package='rclcpp_components',
            executable='component_container',
            composable_node_descriptions=[
                ComposableNode(
                    package='hik_camera',
                    plugin='hik_camera::HikCameraNode',
                    name='hik_camera',
                    parameters=[{
                        'use_sensor_data_qos': True,
                        'camera_info_url': 'package://hik_camera/config/camera_info.yaml',
                        'params_file': 'package://hik_camera/config/camera_params.yaml'
                    }]
                )
            ]
        )
    ])