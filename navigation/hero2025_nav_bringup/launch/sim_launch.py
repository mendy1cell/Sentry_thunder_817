"""Sentry27 Gazebo Sim 8 (Harmonic) bringup for the hardware-adaptation worktree.

This is a standalone sim entry point, intentionally NOT part of the
contract-driven `modes_launch.py` six-mode set (which stays hardware-only).
It wires the ported `gz_livox_simulation` + `pb_rm_simulation` arena into the
normalized HERO localization contract:

    gz sim (world)  --/livox/lidar/pointcloud, /livox/imu, /cmd_vel_chassis-->
        |
        +-- remap: backend lidar_topic := /livox/lidar/pointcloud
        +-- remap: backend imu_topic    := /livox/imu
        +-- static TF: base_link -> lidar_link / imu_link (aligned to
            sentry27.urdf by the sim launch itself)
        +-- test_command_source --/control/nav_cmd_vel remapped to
            /cmd_vel_chassis--> gz HolonomicPoseSystem drives the chassis

Sensor frames in the sim model (sentry_robot/model.sdf) are aligned to the
real-car URDF, so the backend's source-proven extrinsic
lidar->imu = [-0.011, -0.02329, 0.04412] holds without any remapping.

Run:
    ros2 launch hero2025_nav_bringup sim_launch.py
    ros2 launch hero2025_nav_bringup sim_launch.py world:=rmuc_2026 headless:=true
    ros2 launch hero2025_nav_bringup sim_launch.py backend:=small_point_lio
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    EqualsSubstitution,
    LaunchConfiguration,
    PythonExpression,
)
from launch_ros.actions import Node

ALLOWED_WORLDS = ('RMUC', 'rmuc_2024', 'rmuc_2025', 'RMUL', 'rmul_2024',
                  'rmul_2025', 'rmuc_2026')


def generate_launch_description():
    bringup_pkg = get_package_share_directory('hero2025_nav_bringup')
    world = LaunchConfiguration('world')
    backend = LaunchConfiguration('backend')
    headless = LaunchConfiguration('headless')
    use_sim_time = LaunchConfiguration('use_sim_time')

    gz_sim_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('gz_livox_simulation'),
                'launch',
                'gz_simulation.launch.py',
            )
        ),
        launch_arguments={
            'world': world,
            'headless': headless,
            'use_sim_time': use_sim_time,
        }.items(),
    )

    # Backend subscribes the sim's native topics. super_lio uses the LIVOX
    # CustomMsg input path (SENTRY_LIVOX_DRIVER build, lidar_type=1), which
    # the gz plugin publishes natively on /livox/lidar with per-point
    # offset_time semantics. small_point_lio reads its yaml.
    super_lio_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('super_lio'),
                'launch',
                'hero_super_lio.launch.py',
            )
        ),
        launch_arguments={
            'backend': 'enabled',
            'lidar_topic': '/livox/lidar',
            'imu_topic': '/livox/imu',
            'lidar_type': '1',
            'use_sim_time': use_sim_time,
            'world_frame': 'map',
        }.items(),
        condition=IfCondition(
            EqualsSubstitution(backend, 'super_lio')
        ),
    )

    small_point_lio_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('small_point_lio'),
                'launch',
                'hero_small_point_lio.launch.py',
            )
        ),
        launch_arguments={
            'backend': 'enabled',
            'use_sim_time': use_sim_time,
            'world_frame': 'map',
        }.items(),
        condition=IfCondition(
            EqualsSubstitution(backend, 'small_point_lio')
        ),
    )

    # Drive the sim chassis: test_command_source -> /cmd_vel_chassis (the gz
    # HolonomicPoseSystem input), bypassing the hardware-only command chain.
    # Circular motion keeps the robot inside the arena; a straight-line
    # fixture would drive it out of the mesh and starve LIO of features.
    test_command_source = Node(
        package='sentry_bench_nodes',
        executable='test_command_source',
        name='test_command_source',
        parameters=[{'linear_x': 0.3, 'angular_z': 0.2}],
        remappings=[('/control/nav_cmd_vel', '/cmd_vel_chassis')],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'world', default_value='rmuc_2026',
            description=' | '.join(ALLOWED_WORLDS)),
        DeclareLaunchArgument(
            'backend', default_value='super_lio',
            description='super_lio | small_point_lio'),
        DeclareLaunchArgument(
            'headless', default_value='false',
            description='run only the gz server (no GUI)'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='gazebo sim clock is the only clock in sim mode'),
        gz_sim_include,
        super_lio_include,
        small_point_lio_include,
        test_command_source,
        LogInfo(
            msg='Sentry27 sim bringup: gz sim + backend + synthetic command '
                'drive',
            condition=IfCondition(
                PythonExpression([
                    "'", backend, "' in ['super_lio', 'small_point_lio']"
                ])
            ),
        ),
    ])
