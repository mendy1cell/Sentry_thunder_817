"""Start only hardware_bridge (sole MCU writer) with the AutoAim shm link.

For tuning vision without the navigation stack:
  ros2 launch sentry_hardware_bridge bridge_only.launch.py \
      device_path:=/dev/ttyACM0 profile_path:=<sentry27.yaml>
The bridge creates /sentry_b2v and /sentry_v2b; start AutoAim afterwards.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='hardware_smoke'),
        DeclareLaunchArgument('profile_path', default_value=''),
        DeclareLaunchArgument('device_path', default_value=''),
        DeclareLaunchArgument('watchdog_timeout', default_value='0.2'),
        DeclareLaunchArgument('shm_enable', default_value='true'),
        DeclareLaunchArgument('shm_b2v_name', default_value='/sentry_b2v'),
        DeclareLaunchArgument('shm_v2b_name', default_value='/sentry_v2b'),
        # '' = do not publish the shm selected target to ROS; set e.g.
        # /tracker/target for the decision's target_adapter.
        DeclareLaunchArgument('shm_publish_selected_target_topic',
                              default_value=''),
        Node(
            package='sentry_hardware_bridge',
            executable='hardware_bridge',
            name='hardware_bridge',
            output='screen',
            parameters=[{
                'mode': ParameterValue(
                    LaunchConfiguration('mode'), value_type=str),
                'profile_path': ParameterValue(
                    LaunchConfiguration('profile_path'), value_type=str),
                'device_path': ParameterValue(
                    LaunchConfiguration('device_path'), value_type=str),
                'watchdog_timeout': ParameterValue(
                    LaunchConfiguration('watchdog_timeout'), value_type=float),
                'linear_limit': 0.5,
                'angular_limit': 1.0,
                'shm_enable': ParameterValue(
                    LaunchConfiguration('shm_enable'), value_type=bool),
                'shm_b2v_name': ParameterValue(
                    LaunchConfiguration('shm_b2v_name'), value_type=str),
                'shm_v2b_name': ParameterValue(
                    LaunchConfiguration('shm_v2b_name'), value_type=str),
                'shm_publish_selected_target_topic': ParameterValue(
                    LaunchConfiguration('shm_publish_selected_target_topic'),
                    value_type=str),
            }],
        ),
    ])
