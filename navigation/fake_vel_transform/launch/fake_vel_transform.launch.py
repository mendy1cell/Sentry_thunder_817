import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, NotEqualsSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    mode = LaunchConfiguration("mode")
    profile_path = LaunchConfiguration("profile_path")
    package_share = get_package_share_directory("fake_vel_transform")
    bench_config = os.path.join(package_share, "config", "bench_loopback.yaml")
    transform = Node(
        package="fake_vel_transform",
        executable="fake_vel_transform_node",
        name="fake_vel_transform",
        output="screen",
        condition=IfCondition(NotEqualsSubstitution(mode, "disabled")),
        parameters=[
            bench_config,
            {"mode": mode, "profile_path": profile_path, "use_sim_time": False},
        ],
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("mode", default_value=""),
            DeclareLaunchArgument("profile_path", default_value=""),
            transform,
        ]
    )
