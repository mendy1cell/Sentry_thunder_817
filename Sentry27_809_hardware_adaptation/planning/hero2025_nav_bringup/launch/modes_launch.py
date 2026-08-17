"""HERO bringup mode composition (Task 16).

`mode` accepts exactly the Task 4 launch-mode contract values:
    super_lio | small_point_lio | replay | bench_loopback | hardware_smoke
    | disabled
Default is `disabled` (no motion, no sensor input). Unknown modes fail the
launch before any node is activated. Serial policy per mode:
    - bench_loopback requires an explicit PTY slave device_path;
    - hardware_smoke requires the validated robot profile and fails closed
      before any open while the profile is incomplete (configured:false);
    - all other modes never launch the hardware bridge.
"""

import os

from ament_index_python.packages import get_package_share_directory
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
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

ALLOWED_MODES = (
    'super_lio',
    'small_point_lio',
    'replay',
    'bench_loopback',
    'hardware_smoke',
    'disabled',
)
ALLOWED_RELOCALIZATION = ('none', 'small_gicp', 'shinji', 'auto')


def validate_mode(context, *args, **kwargs):
    mode = LaunchConfiguration('mode').perform(context)
    if mode not in ALLOWED_MODES:
        raise RuntimeError(
            f"unsupported mode '{mode}': expected one of {', '.join(ALLOWED_MODES)}"
        )
    relocalization = LaunchConfiguration('relocalization').perform(context)
    if relocalization not in ALLOWED_RELOCALIZATION:
        raise RuntimeError(
            f"unsupported relocalization '{relocalization}': expected one of "
            f"{', '.join(ALLOWED_RELOCALIZATION)}"
        )
    prior_map = LaunchConfiguration('prior_map').perform(context)
    if relocalization != 'none' and not prior_map:
        raise RuntimeError(
            "prior_map is required when relocalization != none: "
            "pass prior_map:=/path/to/prior.pcd (small_gicp) or "
            "/path/to/map_dir/ (shinji/auto)"
        )
    if relocalization != 'none' and mode not in (
            'super_lio', 'small_point_lio', 'replay', 'hardware_smoke'):
        raise RuntimeError(
            f"relocalization requires a localization mode, got mode '{mode}': "
            "relocalization nodes have no cloud source in bench_loopback/"
            "disabled modes"
        )
    return []


def generate_launch_description():
    bringup_pkg = get_package_share_directory('hero2025_nav_bringup')
    default_urdf_path = os.path.join(bringup_pkg, 'urdf', 'sentry27.urdf')
    mode = LaunchConfiguration('mode')
    backend = LaunchConfiguration('backend')
    profile_path = LaunchConfiguration('profile_path')
    device_path = LaunchConfiguration('device_path')
    use_sim_time = LaunchConfiguration('use_sim_time')
    bench_fixture = LaunchConfiguration('bench_fixture')
    with open(default_urdf_path) as stream:
        robot_description_content = stream.read()

    relocalization = LaunchConfiguration('relocalization')
    prior_map = LaunchConfiguration('prior_map')
    reloc_world_frame = PythonExpression([
        "'odom' if '", LaunchConfiguration('relocalization'),
        "' != 'none' else 'map'"
    ])

    lio_backend_value = PythonExpression([
        "'", mode, "' if '", mode,
        "' in ['super_lio', 'small_point_lio'] else '", backend, "'"
    ])

    lio_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_pkg, 'launch', 'lio_bringup.launch.py')
        ),
        launch_arguments={'lio_backend': lio_backend_value,
                          'use_sim_time': use_sim_time,
                          'world_frame': reloc_world_frame}.items(),
        condition=IfCondition(
            PythonExpression(["'", mode, "' in ['super_lio', 'small_point_lio', 'replay', 'hardware_smoke']"])
        ),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{'robot_description': robot_description_content,
                     'use_sim_time': use_sim_time}],
        condition=IfCondition(
            PythonExpression([
                "'", mode,
                "' in ['super_lio', 'small_point_lio', 'replay', 'hardware_smoke']",
            ])
        ),
    )

    replay_source = Node(
        package='sentry_bench_nodes',
        executable='replay_source',
        name='replay_source',
        condition=IfCondition(
            PythonExpression(["'", mode, "' == 'replay'"])
        ),
    )

    test_command_source = Node(
        package='sentry_bench_nodes',
        executable='test_command_source',
        name='test_command_source',
        condition=IfCondition(
            PythonExpression(["'", mode, "' == 'bench_loopback'"])
        ),
    )

    bench_reference_source = Node(
        package='sentry_bench_nodes',
        executable='bench_reference_source',
        name='bench_reference_source',
        condition=IfCondition(
            PythonExpression(["'", mode, "' == 'bench_loopback'"])
        ),
    )

    # hardware_smoke optional synthetic fixture (default off = zeros only).
    hardware_smoke_fixture = PythonExpression([
        "'", mode, "' == 'hardware_smoke' and '", bench_fixture,
        "' in ['true', '1']"
    ])

    smoke_test_command_source = Node(
        package='sentry_bench_nodes',
        executable='test_command_source',
        name='test_command_source',
        condition=IfCondition(hardware_smoke_fixture),
    )

    smoke_bench_reference_source = Node(
        package='sentry_bench_nodes',
        executable='bench_reference_source',
        name='bench_reference_source',
        condition=IfCondition(hardware_smoke_fixture),
    )

    fake_vel_transform = Node(
        package='fake_vel_transform',
        executable='fake_vel_transform_node',
        name='fake_vel_transform',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'mode': mode,
            'profile_path': profile_path,
            'map_frame': 'map',
            'base_frame': 'base_link',
            'max_linear': 0.5,
            'max_angular': 1.0,
            'command_timeout': 0.05,
            'reference_timeout': 0.08,
            'static_spin': 0.0,
            'forward_input_angular_z': True,
            'odometry_frame': reloc_world_frame,
        }],
        condition=IfCondition(
            PythonExpression(["'", mode, "' in ['bench_loopback', 'hardware_smoke']"])
        ),
    )

    hardware_bridge = Node(
        package='sentry_hardware_bridge',
        executable='hardware_bridge',
        name='hardware_bridge',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'mode': mode,
            'profile_path': profile_path,
            'device_path': device_path,
            'watchdog_timeout': 0.2,
            'linear_limit': 0.5,
            'angular_limit': 1.0,
        }],
        condition=IfCondition(
            PythonExpression(["'", mode, "' in ['bench_loopback', 'hardware_smoke']"])
        ),
    )

    small_gicp_status = PythonExpression([
        "'", relocalization, "' == 'auto'"
    ])
    small_gicp_require_seed = PythonExpression([
        "'", relocalization, "' == 'auto'"
    ])
    shinji_publish_tf = PythonExpression([
        "'", relocalization, "' != 'auto'"
    ])
    shinji_teaser_enabled = LaunchConfiguration('shinji_teaser_enabled')
    small_gicp_prior = PythonExpression([
        "'", prior_map, "/globalmap_filtered.pcd' if '", relocalization,
        "' == 'auto' else '", prior_map, "'"
    ])
    small_gicp_reloc = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('small_gicp_relocalization'),
                'launch',
                'hero_small_gicp.launch.py',
            ])
        ),
        launch_arguments={'prior_pcd': small_gicp_prior,
                          'use_sim_time': use_sim_time,
                          'publish_status': small_gicp_status,
                          'require_seed': small_gicp_require_seed}.items(),
        condition=IfCondition(
            PythonExpression(["'", relocalization,
                              "' in ['small_gicp', 'auto']"])
        ),
    )

    shinji_reloc = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('shinji'),
                'launch',
                'hero_shinji.launch.py',
            ])
        ),
        launch_arguments={'globalmap_directory': prior_map,
                           'use_sim_time': use_sim_time,
                           'publish_tf': shinji_publish_tf,
                           'teaser_enabled': shinji_teaser_enabled}.items(),
        condition=IfCondition(
            PythonExpression(["'", relocalization,
                              "' in ['shinji', 'auto']"])
        ),
    )

    supervisor = Node(
        package='relocalization_supervisor',
        executable='relocalization_supervisor',
        name='relocalization_supervisor',
        output='screen',
        condition=IfCondition(
            PythonExpression(["'", relocalization, "' == 'auto'"])
        ),
    )

    disabled_log = LogInfo(
        msg='bringup mode disabled: no nodes launched, no motion, no sensor input',
        condition=IfCondition(
            PythonExpression(["'", mode, "' == 'disabled'"])
        ),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'mode', default_value='disabled',
            description=' | '.join(ALLOWED_MODES)),
        DeclareLaunchArgument('backend', default_value='super_lio'),
        DeclareLaunchArgument('shinji_teaser_enabled', default_value='true'),
        DeclareLaunchArgument(
            'profile_path',
            default_value=os.path.join(
                bringup_pkg, 'config', 'robot_profiles', 'sentry27.yaml')),
        DeclareLaunchArgument(
            'device_path', default_value='',
            description='bench_loopback PTY slave path (explicit, no fallback)'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'bench_fixture', default_value='false',
            description='hardware_smoke synthetic bench fixture '
                        '(test_command_source + bench_reference_source); '
                        'default off keeps zeros-only behavior'),
        DeclareLaunchArgument(
            'relocalization', default_value='none',
            description=' | '.join(ALLOWED_RELOCALIZATION)),
        DeclareLaunchArgument(
            'prior_map', default_value='',
            description='prior PCD file (small_gicp) or map directory '
                        '(shinji/auto); required when relocalization != none'),
        OpaqueFunction(function=validate_mode),
        lio_include,
        robot_state_publisher,
        small_gicp_reloc,
        shinji_reloc,
        supervisor,
        replay_source,
        test_command_source,
        bench_reference_source,
        smoke_test_command_source,
        smoke_bench_reference_source,
        fake_vel_transform,
        hardware_bridge,
        disabled_log,
    ])
