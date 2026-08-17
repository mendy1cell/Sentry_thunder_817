"""Exclusive LIO backend selector for the normalized HERO localization contract.

Exactly one backend may run: `super_lio`, `small_point_lio`, or `disabled`.
Unknown or ambiguous selections fail the launch before any node is activated.
Both backends publish the normalized /localization/odometry and
/localization/cloud_registered topics and own the dynamic map->base_link TF;
robot_state_publisher must not publish that transform (Task 15 wiring).
"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.substitutions import FindPackageShare

ALLOWED_BACKENDS = ('super_lio', 'small_point_lio', 'disabled')


def validate_backend(context, *args, **kwargs):
    backend = LaunchConfiguration('lio_backend').perform(context)
    if backend not in ALLOWED_BACKENDS:
        raise RuntimeError(
            f"unsupported lio_backend '{backend}': "
            f"expected one of {', '.join(ALLOWED_BACKENDS)}"
        )
    return []


def generate_launch_description():
    backend = LaunchConfiguration('lio_backend')
    use_sim_time = LaunchConfiguration('use_sim_time')
    world_frame = LaunchConfiguration('world_frame')

    super_lio_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('super_lio'),
                'launch',
                'hero_super_lio.launch.py',
            ])
        ),
        launch_arguments={'backend': 'enabled',
                          'use_sim_time': use_sim_time,
                          'world_frame': world_frame}.items(),
        condition=IfCondition(
            PythonExpression(["'", backend, "' == 'super_lio'"])
        ),
    )

    small_point_lio_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('small_point_lio'),
                'launch',
                'hero_small_point_lio.launch.py',
            ])
        ),
        launch_arguments={'backend': 'enabled',
                          'use_sim_time': use_sim_time,
                          'world_frame': world_frame}.items(),
        condition=IfCondition(
            PythonExpression(["'", backend, "' == 'small_point_lio'"])
        ),
    )

    disabled_log = LogInfo(
        msg='lio backend disabled: no localization node launched, '
            'no sensor input opened',
        condition=IfCondition(
            PythonExpression(["'", backend, "' == 'disabled'"])
        ),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'lio_backend', default_value='disabled',
            description='super_lio | small_point_lio | disabled'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('world_frame', default_value='map',
                              description='world frame for the backend: map '
                                          '(default) or odom when a '
                                          'relocalization node owns map->odom'),
        OpaqueFunction(function=validate_backend),
        super_lio_include,
        small_point_lio_include,
        disabled_log,
    ])
