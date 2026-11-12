"""Sentry27 Gazebo Sim 8 (Harmonic) bringup for the hardware-adaptation worktree.

This is a standalone sim entry point, intentionally NOT part of the
contract-driven `modes_launch.py` six-mode set (which stays hardware-only).
It wires the ported `gz_livox_simulation` + `pb_rm_simulation` arena into the
normalized HERO localization contract.

Two sim modes:

  mode:=mapping (default)
      gz sim + LIO backend with world_frame=map + test_command_source driving
      a circular synthetic trajectory for map coverage. This is the prior-map
      production mode (/localization/save_map).

  mode:=navigation
      gz sim + LIO backend with world_frame=odom + the full nav2 stack
      (navigation_launch.py: planner/controller/smoother/bt_navigator +
      dog_map costmap) + nav_cmd_relay forwarding velocity_smoother output
      (/control/nav_cmd_vel) onto the gz chassis input (/cmd_vel_chassis).
      Goals are sent from RViz (Nav2 Goal / Navigation 2 panel).
      Optional relocalization against a prior map:
          relocalization:=small_gicp prior_map:=/path/to/map.pcd
      Without any prior map (map frame = LIO odom frame at the spawn pose, the
      node builds a map of its own scans for LIO restart recovery):
          relocalization:=small_gicp self_map:=true
      With relocalization:=none (default) an identity map->odom static
      publisher closes the frame chain (map == odom origin == spawn pose).
      test_command_source is NOT launched in navigation mode: nav2 owns the
      chassis command stream.

Sensor frames in the sim model (sentry_robot/model.sdf) are aligned to the
real-car URDF, so the backend's source-proven extrinsic
lidar->imu = [-0.011, -0.02329, 0.04412] holds without any remapping.

Run:
    ros2 launch hero2025_nav_bringup sim_launch.py
    ros2 launch hero2025_nav_bringup sim_launch.py mode:=mapping world:=rmuc_2026 headless:=true
    ros2 launch hero2025_nav_bringup sim_launch.py mode:=navigation
    ros2 launch hero2025_nav_bringup sim_launch.py mode:=navigation \
        relocalization:=small_gicp prior_map:=/path/to/map.pcd
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    EqualsSubstitution,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

ALLOWED_WORLDS = ('RMUC', 'rmuc_2024', 'rmuc_2025', 'RMUL', 'rmul_2024',
                  'rmul_2025', 'rmuc_2026', 'rmuc_2027', 'rmul_2027')
ALLOWED_SIM_MODES = ('mapping', 'navigation')
ALLOWED_SIM_RELOCALIZATION = ('none', 'small_gicp')


def validate_sim_args(context, *args, **kwargs):
    mode = LaunchConfiguration('mode').perform(context)
    if mode not in ALLOWED_SIM_MODES:
        raise RuntimeError(
            f"unsupported sim mode '{mode}': expected one of "
            f"{', '.join(ALLOWED_SIM_MODES)}"
        )
    relocalization = LaunchConfiguration('relocalization').perform(context)
    if relocalization not in ALLOWED_SIM_RELOCALIZATION:
        raise RuntimeError(
            f"unsupported sim relocalization '{relocalization}': expected one "
            f"of {', '.join(ALLOWED_SIM_RELOCALIZATION)}"
        )
    prior_map = LaunchConfiguration('prior_map').perform(context)
    self_map = LaunchConfiguration('self_map').perform(context)
    if self_map not in ('true', 'false'):
        raise RuntimeError(
            f"self_map must be 'true' or 'false', got '{self_map}'")
    if self_map == 'true':
        if relocalization != 'small_gicp':
            raise RuntimeError(
                "self_map:=true requires relocalization:=small_gicp "
                f"(got '{relocalization}')"
            )
        if prior_map or LaunchConfiguration('map_bundle').perform(context):
            raise RuntimeError(
                "self_map:=true excludes a prior map: do not pass prior_map "
                "or map_bundle (the self map builds its own)"
            )
    if relocalization != 'none':
        if mode != 'navigation':
            raise RuntimeError(
                "relocalization requires mode:=navigation: the mapping mode "
                "is the prior-map producer and must not relocalize against "
                "one"
            )
        if not prior_map and self_map != 'true':
            raise RuntimeError(
                "prior_map is required when relocalization != none: "
                "pass prior_map:=/path/to/prior.pcd (or self_map:=true for "
                "no prior map)"
            )
    return []


def generate_launch_description():
    bringup_pkg = get_package_share_directory('hero2025_nav_bringup')
    mode = LaunchConfiguration('mode')
    namespace = LaunchConfiguration('namespace')
    world = LaunchConfiguration('world')
    backend = LaunchConfiguration('backend')
    headless = LaunchConfiguration('headless')
    use_sim_time = LaunchConfiguration('use_sim_time')
    relocalization = LaunchConfiguration('relocalization')
    prior_map = LaunchConfiguration('prior_map')
    map_bundle = LaunchConfiguration('map_bundle')
    self_map = LaunchConfiguration('self_map')
    auto_drive = LaunchConfiguration('auto_drive')

    navigation_condition = PythonExpression(
        ["'", mode, "' == 'navigation'"])
    mapping_condition = PythonExpression(["'", mode, "' == 'mapping'"])

    # Frame contract (mirrors modes_launch.py): mapping mode keeps the
    # backend in world_frame=map (LIO owns map->base_link directly);
    # navigation mode switches the backend to odom and hands map->odom to
    # the relocalization node (small_gicp) or the identity publisher below.
    world_frame_value = PythonExpression(
        ["'map' if '", mode, "' == 'mapping' else 'odom'"])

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

    # Backend subscribes the sim's native topics. small_point_lio (default)
    # reads the PointCloud2 on /livox/lidar/pointcloud. The optional
    # super_lio backend uses the LIVOX CustomMsg path (SENTRY_LIVOX_DRIVER
    # build, lidar_type=1) on /livox/lidar; the gz plugin always publishes
    # both (its publish_custom_msg SDF param defaults to true).
    #
    # The backend start is DELAYED (lio_start_delay, default 10 s): during
    # cold start the gz GUI plus (navigation mode) the nav2 process storm
    # starve the CPU and sim time jitters; a LIO KF initialized inside that
    # window diverges irrecoverably (odom explodes to tens of km; the
    # backend has no in-place reset). Delaying lets gz reach steady RTF
    # first. test_command_source and small_gicp are delayed with it so the
    # robot does not move untracked and relocalization has a cloud source.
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
            'world_frame': world_frame_value,
            'extra_params_file': os.path.join(
                bringup_pkg, 'config', 'super_lio_sim.yaml'),
        }.items(),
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
            'lidar_topic': '/livox/lidar/pointcloud',
            'imu_topic': '/livox/imu',
            'lidar_type': 'pointcloud2_xyz',
            # Gazebo bridge publishes acceleration in m/s^2. Keep the
            # real-robot g defaults in hero_normalized.yaml unchanged.
            'imu_acc_norm': '9.81',
            'imu_satu_acc': '29.43',
            # The sim model's Mid-360 is upright: keep the datasheet lever
            # arm (the real-car default is the inverted-mount value).
            'imu_extrinsic_T': '[-0.011, -0.02329, 0.04412]',
            'use_sim_time': use_sim_time,
            'world_frame': world_frame_value,
            # Sim mapping produces the prior map, so /localization/save_map
            # must work; the real-car default (false) stays untouched.
            'save_pcd': PythonExpression(
                ["'true' if '", mode, "' == 'mapping' else 'false'"]),
        }.items(),
    )

    lio_start_delay = 10.0

    super_lio_timer = TimerAction(
        period=lio_start_delay,
        actions=[super_lio_include],
        condition=IfCondition(
            EqualsSubstitution(backend, 'super_lio')
        ),
    )

    small_point_lio_timer = TimerAction(
        period=lio_start_delay,
        actions=[small_point_lio_include],
        condition=IfCondition(
            EqualsSubstitution(backend, 'small_point_lio')
        ),
    )

    # Mapping mode only: drive the sim chassis in a circle so the LIO map
    # gets full arena coverage. In navigation mode nav2 owns the command
    # stream and this fixture must not fight it for /cmd_vel_chassis.
    # auto_drive:=false leaves /cmd_vel_chassis to a keyboard teleop.
    # Delayed with the backend so the robot never moves before LIO tracks.
    test_command_source = TimerAction(
        period=lio_start_delay,
        actions=[Node(
            package='sentry_bench_nodes',
            executable='test_command_source',
            name='test_command_source',
            parameters=[{'linear_x': 0.3, 'angular_z': 0.2}],
            remappings=[('/control/nav_cmd_vel', '/cmd_vel_chassis')],
        )],
        condition=IfCondition(PythonExpression([
            "'", mode, "' == 'mapping' and '", auto_drive, "' == 'true'"])),
    )

    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_pkg, 'launch', 'rviz_launch.py')),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    # ---- navigation mode composition --------------------------------
    # Identity map->odom when no relocalization node owns it: closes the
    # map -> odom -> base_link chain with map == odom origin == spawn pose.
    map_odom_identity = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_odom_identity',
        arguments=[
            '--x', '0', '--y', '0', '--z', '0',
            '--qx', '0', '--qy', '0', '--qz', '0', '--qw', '1',
            '--frame-id', 'map', '--child-frame-id', 'odom'],
        condition=IfCondition(
            PythonExpression([
                "'", mode, "' == 'navigation' and '", relocalization,
                "' == 'none'",
            ])
        ),
    )

    small_gicp_reloc = TimerAction(
        period=lio_start_delay + 5.0,
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare('small_gicp_relocalization'),
                    'launch',
                    'hero_small_gicp.launch.py',
                ])
            ),
            launch_arguments={'prior_pcd': prior_map,
                              'map_bundle': map_bundle,
                              'self_map': self_map,
                              'use_sim_time': use_sim_time,
                              'publish_status': 'false',
                              'require_seed': 'false'}.items(),
        )],
        condition=IfCondition(
            PythonExpression([
                "'", mode, "' == 'navigation' and '", relocalization,
                "' == 'small_gicp'",
            ])
        ),
    )

    static_map_yaml = PythonExpression(
        ["'", os.path.join(bringup_pkg, 'maps'), "/' + '", world, "' + '.yaml'"])
    world_has_static_map = PythonExpression(
        ["'true' if os.path.isfile('", os.path.join(bringup_pkg, 'maps'),
         "/' + '", world, "' + '.yaml') else 'false'"],
        python_modules=['os'])

    # nav2 stack + dog_map costmap; velocity_smoother output lands on
    # /control/nav_cmd_vel, relayed below onto the gz chassis input.
    # Sim params variant drops the unported update_static_layer plugin.
    # hero_mpc_controller dlopens acados' libhpipm/libacados at runtime.
    navigation_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_pkg, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'namespace': namespace,
            'use_sim_time': use_sim_time,
            'autostart': 'true',
            'world': world,
            'params_file': os.path.join(
                bringup_pkg, 'config', 'nav2_params_sim.yaml'),
            # Worlds with a generated traversability map (maps/<world>.yaml,
            # scripts/stl_to_nav_map.py) get it as the costmap static layer;
            # the others keep the live-only costmap. Looked up by world name.
            'static_map_yaml': static_map_yaml,
            'use_static_layer': world_has_static_map,
            'use_map_server': world_has_static_map,
            'use_composition': LaunchConfiguration('use_composition'),
            'dog_map_shared': LaunchConfiguration('dog_map_shared'),
        }.items(),
        condition=IfCondition(navigation_condition),
    )

    acados_lib_env = AppendEnvironmentVariable(
        'LD_LIBRARY_PATH', LaunchConfiguration('acados_lib_dir'),
        condition=IfCondition(navigation_condition),
    )

    nav_cmd_relay = Node(
        package='sentry_bench_nodes',
        executable='nav_cmd_relay',
        name='nav_cmd_relay',
        output='screen',
        condition=IfCondition(navigation_condition),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_composition', default_value='true',
            description='nav2 only: servers as composable nodes in one '
                        'container (false = one process per server)'),
        DeclareLaunchArgument(
            'dog_map_shared', default_value='true',
            description='nav2 only, needs use_composition: dog_map runs in '
                        'the nav2 container and shares its map in-process '
                        '(false = standalone dog_map_node + rog_map/inf_occ)'),
        DeclareLaunchArgument(
            'namespace', default_value='',
            description='Top-level namespace for the Nav2 stack'),
        DeclareLaunchArgument(
            'mode', default_value='mapping',
            description=' | '.join(ALLOWED_SIM_MODES)),
        DeclareLaunchArgument(
            'world', default_value='rmuc_2026',
            description=' | '.join(ALLOWED_WORLDS)),
        DeclareLaunchArgument(
            'backend', default_value='small_point_lio',
            description='super_lio | small_point_lio'),
        DeclareLaunchArgument(
            'headless', default_value='false',
            description='run only the gz server (no GUI)'),
        DeclareLaunchArgument(
            'auto_drive', default_value='true',
            description='mapping mode: drive the synthetic circle; false '
            'leaves /cmd_vel_chassis to keyboard teleop'),
        DeclareLaunchArgument(
            'rviz', default_value='false',
            description='also start RViz (nav2_default_view, sim time)'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='gazebo sim clock is the only clock in sim mode'),
        DeclareLaunchArgument(
            'relocalization', default_value='none',
            description=' | '.join(ALLOWED_SIM_RELOCALIZATION) +
            ' (navigation mode only)'),
        DeclareLaunchArgument(
            'prior_map', default_value='',
            description='prior PCD for small_gicp; required when '
            'relocalization:=small_gicp'),
        DeclareLaunchArgument(
            'map_bundle', default_value='',
            description='build_map_bundle directory enabling global '
            'relocalization for small_gicp (same map frame as prior_map); '
            'empty disables it'),
        DeclareLaunchArgument(
            'self_map', default_value='false',
            description='relocalization:=small_gicp without any prior map: '
            'the map frame is the LIO odom frame at the spawn pose and the '
            'node builds a self map; excludes prior_map and map_bundle'),
        DeclareLaunchArgument(
            'acados_lib_dir',
            default_value=os.path.join(
                os.environ.get('ACADOS_SOURCE_DIR', '/home/ben/acados'),
                'lib'),
            description='acados lib dir for hero_mpc_controller '
            '(libhpipm/libacados), navigation mode only'),
        OpaqueFunction(function=validate_sim_args),
        gz_sim_include,
        super_lio_timer,
        small_point_lio_timer,
        test_command_source,
        rviz,
        map_odom_identity,
        small_gicp_reloc,
        acados_lib_env,
        navigation_include,
        nav_cmd_relay,
        LogInfo(
            msg='Sentry27 sim bringup: gz sim + backend + synthetic command '
                'drive',
            condition=IfCondition(
                PythonExpression([
                    "'", mode, "' == 'mapping' and '", backend,
                    "' in ['super_lio', 'small_point_lio']"
                ])
            ),
        ),
        LogInfo(
            msg='Sentry27 sim bringup: gz sim + backend + nav2 + dog_map; '
                'send goals from RViz (Nav2 Goal)',
            condition=IfCondition(navigation_condition),
        ),
    ])
