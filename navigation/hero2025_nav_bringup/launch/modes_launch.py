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

Frame chain (task 6): localization-running modes always publish
map -> odom -> base_link. The LIO backend runs world_frame=odom and owns
odom->base_link; map->odom is owned by the relocalization node, or by the
identity static publisher when relocalization:=none.
`relocalization:=small_gicp self_map:=true` needs no prior_map: the map frame is
the LIO odom frame at the start and the node builds a map of its own scans (it
excludes prior_map and map_bundle; default self_map:=false).

`vision_targets:=true` (default false) additionally composes
target_adapter + nav_cv_bridge from launch/vision_targets.launch.py.

`decision:=true` (default false, task 8) composes the decision layer
(referee_adapter + decision_node + tovision_adapter) from the bt package's
decision_launch.py — bench_loopback/hardware_smoke only, rejected anywhere
else before any node activates. Without referee input the tree idles
fail-closed (zero-safe /robot_control only).
"""

import ctypes.util
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

ALLOWED_MODES = (
    'super_lio',
    'small_point_lio',
    'replay',
    'bench_loopback',
    'hardware_smoke',
    'disabled',
)
ALLOWED_RELOCALIZATION = ('none', 'small_gicp')


def ld_library_path_without_vendor_libusb():
    """LD_LIBRARY_PATH minus dirs that ship their own libusb-1.0.

    Camera SDKs (Hikrobot MVS in /opt/MVS) put an old libusb ahead of the
    system one; PCL's libpcl_io then fails with `undefined symbol:
    libusb_set_option`, killing the relocalization node and the LIO.
    """
    return os.pathsep.join(
        entry for entry in os.environ.get('LD_LIBRARY_PATH', '').split(os.pathsep)
        if entry and not os.path.exists(os.path.join(entry, 'libusb-1.0.so.0')))


def livox_driver_env():
    """Preload the system spdlog for the livox driver.

    The prebuilt liblivox_lidar_sdk_shared.so exports its own spdlog; without
    the system copy first, rcl_logging_spdlog binds to it and the driver
    segfaults in rclcpp::init.
    """
    spdlog = ctypes.util.find_library('spdlog')
    return {'LD_PRELOAD': spdlog} if spdlog else {}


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
    map_bundle = LaunchConfiguration('map_bundle').perform(context)
    save_pcd = LaunchConfiguration('save_pcd').perform(context)
    if save_pcd not in ('true', 'false'):
        raise RuntimeError(
            f"save_pcd must be 'true' or 'false', got '{save_pcd}'")
    self_map = LaunchConfiguration('self_map').perform(context)
    if self_map not in ('true', 'false'):
        raise RuntimeError(
            f"self_map must be 'true' or 'false', got '{self_map}'")
    if self_map == 'true':
        # No prior map at all: the map frame is the LIO odom frame at the start
        # and small_gicp builds a map of its own scans.
        if relocalization != 'small_gicp':
            raise RuntimeError(
                "self_map:=true requires relocalization:=small_gicp "
                f"(got '{relocalization}')"
            )
        if prior_map or map_bundle:
            raise RuntimeError(
                "self_map:=true excludes a prior map: do not pass prior_map "
                "or map_bundle (the self map builds its own)"
            )
    elif relocalization != 'none' and not prior_map:
        raise RuntimeError(
            "prior_map is required when relocalization != none: "
            "pass prior_map:=/path/to/prior.pcd (small_gicp), or "
            "relocalization:=small_gicp self_map:=true for a match without "
            "a prior map"
        )
    if relocalization != 'none' and mode not in (
            'super_lio', 'small_point_lio', 'replay', 'hardware_smoke'):
        raise RuntimeError(
            f"relocalization requires a localization mode, got mode '{mode}': "
            "relocalization nodes have no cloud source in bench_loopback/"
            "disabled modes"
        )
    vision_targets = LaunchConfiguration('vision_targets').perform(context)
    if vision_targets == 'true' and mode not in (
            'super_lio', 'small_point_lio', 'replay', 'hardware_smoke'):
        raise RuntimeError(
            f"vision_targets requires a localization mode, got mode '{mode}': "
            "target_adapter needs the map->odom->base_link frame chain that "
            "bench_loopback/disabled modes do not publish"
        )
    decision = LaunchConfiguration('decision').perform(context)
    if decision == 'true' and mode not in ('bench_loopback', 'hardware_smoke'):
        raise RuntimeError(
            "decision requires a referee-data owner (bench_loopback or "
            f"hardware_smoke), got mode '{mode}': without the bridge referee "
            "uplink the decision layer has no canonical referee track and "
            "must not run"
        )
    return []


def generate_launch_description():
    bringup_pkg = get_package_share_directory('hero2025_nav_bringup')
    default_urdf_path = os.path.join(bringup_pkg, 'urdf', 'sentry27.urdf')
    mode = LaunchConfiguration('mode')
    namespace = LaunchConfiguration('namespace')
    backend = LaunchConfiguration('backend')
    profile_path = LaunchConfiguration('profile_path')
    device_path = LaunchConfiguration('device_path')
    use_sim_time = LaunchConfiguration('use_sim_time')
    bench_fixture = LaunchConfiguration('bench_fixture')
    with open(default_urdf_path) as stream:
        robot_description_content = stream.read()

    relocalization = LaunchConfiguration('relocalization')
    prior_map = LaunchConfiguration('prior_map')
    map_bundle = LaunchConfiguration('map_bundle')
    self_map = LaunchConfiguration('self_map')
    lio_modes = PythonExpression([
        "'", mode, "' in ['super_lio', 'small_point_lio', "
        "'replay', 'hardware_smoke']"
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
                          'world_frame': 'odom',
                          'save_pcd': LaunchConfiguration('save_pcd')}.items(),
        condition=IfCondition(lio_modes),
    )

    # TF ownership invariant: backend owns odom->base_link; map->odom is
    # owned by the relocalization node, or by this identity publisher when
    # relocalization:=none.
    identity_condition = PythonExpression([
        "'", relocalization, "' == 'none' and '", mode,
        "' in ['super_lio', 'small_point_lio', 'replay', 'hardware_smoke']",
    ])
    map_odom_identity = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_odom_identity',
        arguments=[
            '--x', '0', '--y', '0', '--z', '0',
            '--qx', '0', '--qy', '0', '--qz', '0', '--qw', '1',
            '--frame-id', 'map', '--child-frame-id', 'odom'],
        condition=IfCondition(identity_condition),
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
        parameters=[{'odom_frame': 'odom'}],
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
        parameters=[{'odom_frame': 'odom'}],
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
            'max_linear': 1.5,  # = profile chassis.max_linear_speed (was 0.5)
            'max_angular': 8.0,  # = profile chassis.max_angular_speed (was 1.0); spin goes through this cap
            'command_timeout': 0.05,
            'reference_timeout': 0.08,
            'static_spin': 0.0,
            'forward_input_angular_z': False,
            'odometry_frame': 'odom',
            # The MPC already outputs base_link velocity (world->base_link
            # with the LIO yaw; base_link = the big-yaw/gimbal frame the MCU
            # expects), so no second plan-heading rotation and no /local_plan.
            'plan_heading_rotation': False,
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
            'twist_spin_control': True,
            'linear_limit': 0.5,
            'angular_limit': 1.0,
            # Opt-in compensation for the MCU firmware conventions (identity by
            # default): see sentry_hardware_bridge/chassis_calibration.hpp.
            # autoaim_shm: republish the AutoAim shared-memory selected target
            # on /tracker/target for target_adapter (no ROS tracker is started
            # by this bringup; vision/autoaim is a separate process).
            'shm_publish_selected_target_topic': '/tracker/target',
            # 0x5F wheel odometry -> /chassis/wheel_odom. Off by default; the
            # consumers (small_point_lio use_wheel_odom, AutoAim) have their
            # own switches, so this only controls whether it is published.
            'publish_wheel_odom': ParameterValue(
                LaunchConfiguration('publish_wheel_odom'), value_type=bool),
            'chassis_linear_gain': ParameterValue(
                LaunchConfiguration('chassis_linear_gain'), value_type=float),
            'chassis_axis_rotation_deg': ParameterValue(
                LaunchConfiguration('chassis_axis_rotation_deg'),
                value_type=float),
        }],
        condition=IfCondition(
            PythonExpression(["'", mode, "' in ['bench_loopback', 'hardware_smoke']"])
        ),
    )

    small_gicp_reloc = IncludeLaunchDescription(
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
                          'use_sim_time': use_sim_time}.items(),
        condition=IfCondition(
            PythonExpression(["'", relocalization, "' == 'small_gicp'"])
        ),
    )

    # Opt-in vision target seam (task 6 D1-lite): target_adapter +
    # nav_cv_bridge fusion; task 9 owns the full integrated vision bringup.
    # Perception pass-through (F2 B1): defaults mirror the sentry27 profile
    # facts (mask_id_enabled false, no color map). Enabling
    # mask_id_enabled:=true requires profile-backed color_map_file/yaml_file
    # (validated per profile by scripts/robot_profile_validation.py); the
    # node fails closed loudly without them.
    vision_targets_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_pkg, 'launch', 'vision_targets.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'mask_id_enabled': LaunchConfiguration('mask_id_enabled'),
            'color_map_file': LaunchConfiguration('color_map_file'),
            'yaml_file': LaunchConfiguration('yaml_file'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('vision_targets')),
    )

    # Opt-in decision layer (task 8 F1): referee_adapter + decision_node +
    # tovision_adapter, allowed only where the bridge referee uplink exists.
    # Fail-closed default false; the tree idles safely without referee data.
    decision_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('bt'),
                'launch',
                'decision_launch.py',
            ])
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'xml_config_path': LaunchConfiguration('decision_xml'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('decision')),
    )

    # Opt-in real-car nav2 stack (task 5 F2): composed only on the serial
    # modes that own the command chain, and only when nav2:=true (fail-closed
    # default off). map_server is enabled here (real-car prior map) and the
    # real-car nav2_params.yaml is used; sim composes its own navigation_launch
    # include in sim_launch.py with use_map_server defaulting off.
    nav2 = LaunchConfiguration('nav2')
    nav2_condition = PythonExpression([
        "'", mode, "' in ['bench_loopback', 'hardware_smoke'] and '",
        nav2, "' == 'true'",
    ])

    navigation_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_pkg, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'namespace': namespace,
            'use_map_server': LaunchConfiguration('use_map_server'),
            'use_composition': LaunchConfiguration('use_composition'),
            'dog_map_shared': LaunchConfiguration('dog_map_shared'),
            'use_static_layer': LaunchConfiguration('use_static_layer'),
            'params_file': os.path.join(
                bringup_pkg, 'config', 'nav2_params.yaml'),
            'use_sim_time': 'false',
            'static_map_yaml': LaunchConfiguration('static_map_yaml'),
            # An empty path puts dog_map in live-occupancy-only mode.
            'map_yaml_path': PythonExpression([
                "'' if '", LaunchConfiguration('use_static_layer'),
                "' == 'false' else '", LaunchConfiguration('static_map_yaml'),
                "'"]),
        }.items(),
        condition=IfCondition(nav2_condition),
    )

    # hero_mpc_controller (controller_server FollowPath plugin) dlopens acados'
    # libhpipm/libacados at runtime; mirror sim_launch.py's LD_LIBRARY_PATH
    # injection so the real-car nav2 stack can resolve them.
    acados_lib_env = AppendEnvironmentVariable(
        'LD_LIBRARY_PATH', LaunchConfiguration('acados_lib_dir'),
        condition=IfCondition(nav2_condition),
    )

    # Opt-in real-car livox lidar driver (task 6 F2): composes the
    # livox_ros_driver2 MID360 driver directly (equivalent to its
    # msg_MID360_launch.py) with xfer_format=4 (kAllMsg: dual output of
    # CustomMsg /livox/lidar + PointCloud2 /livox/lidar/pointcloud, see
    # lddc.cpp GetCurrentPublisher), remapped onto the contracted /sensors/*
    # interface. Only hardware_smoke and only when lidar_driver:=true
    # (fail-closed default off).
    lidar_driver = LaunchConfiguration('lidar_driver')
    lidar_driver_condition = PythonExpression([
        "'", mode, "' == 'hardware_smoke' and '",
        lidar_driver, "' == 'true'",
    ])

    livox_lidar_driver = Node(
        package='livox_ros_driver2',
        executable='livox_ros_driver2_standalone',
        name='lidar_driver',
        output='screen',
        parameters=[{
            'xfer_format': 4,
            'multi_topic': 0,
            'data_src': 0,
            # 20 Hz: with 10 Hz a single late/lost frame already makes a 200 ms
            # odometry gap (the fake_vel_transform stale limit); 20 Hz keeps the
            # worst single-frame gap near 100 ms.
            'publish_freq': 20.0,
            'output_data_type': 0,
            'frame_id': 'livox_frame',
            'user_config_path': PathJoinSubstitution([
                FindPackageShare('livox_ros_driver2'),
                'config',
                'MID360_config.json',
            ]),
        }],
        remappings=[
            ('/livox/lidar/pointcloud', '/sensors/lidar'),
            ('/livox/imu', '/sensors/imu'),
        ],
        additional_env=livox_driver_env(),
        condition=IfCondition(lidar_driver_condition),
    )

    disabled_log = LogInfo(
        msg='bringup mode disabled: no nodes launched, no motion, no sensor input',
        condition=IfCondition(
            PythonExpression(["'", mode, "' == 'disabled'"])
        ),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace', default_value='',
            description='Top-level namespace for the Nav2 stack'),
        DeclareLaunchArgument(
            'mode', default_value='disabled',
            description=' | '.join(ALLOWED_MODES)),
        DeclareLaunchArgument('backend', default_value='small_point_lio'),
        DeclareLaunchArgument(
            'profile_path',
            default_value=os.path.join(
                bringup_pkg, 'config', 'robot_profiles', 'sentry27.yaml')),
        DeclareLaunchArgument(
            'device_path', default_value='',
            description='bench_loopback PTY slave path'),
        DeclareLaunchArgument(
            'chassis_linear_gain', default_value='1.0',
            description='hardware_bridge only: multiply the chassis linear '
                        'command to compensate the firmware 0.2x auto-mode '
                        'scale (use 5.0 until the firmware is fixed, then '
                        'back to 1.0); the profile speed cap still applies '
                        'to the uncompensated command'),
        DeclareLaunchArgument(
            'chassis_axis_rotation_deg', default_value='0.0',
            description='hardware_bridge only: rotate the chassis command '
                        '(counter-clockwise, degrees) to match the firmware '
                        'axes (vx=left, vy=back on this car: use -90.0 until '
                        'the firmware is fixed, then back to 0.0)'),
        DeclareLaunchArgument(
            'publish_wheel_odom', default_value='false',
            description='hardware_bridge only: publish the MCU 0x5F wheel '
                        'odometry on /chassis/wheel_odom (default off)'),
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
            description='prior PCD file path (small_gicp); required when '
                        'relocalization != none'),
        DeclareLaunchArgument(
            'map_bundle', default_value='',
            description='build_map_bundle directory enabling global '
                        'relocalization (small_gicp); same map frame as '
                        'prior_map; empty disables it'),
        DeclareLaunchArgument(
            'save_pcd', default_value='false',
            description='small_point_lio only: keep the whole map in memory '
                        'so /localization/save_map (onsite_map) works. Pass '
                        'true only for the mapping run; default false keeps '
                        'navigation unchanged'),
        DeclareLaunchArgument(
            'self_map', default_value='false',
            description='small_gicp without any prior map: the map frame is '
                        'the LIO odom frame at the start and the node builds '
                        'a self map (relocalization:=small_gicp only; '
                        'excludes prior_map and map_bundle)'),
        DeclareLaunchArgument(
            'vision_targets', default_value='false',
            description='compose target_adapter + nav_cv_bridge '
                        '(super_lio|small_point_lio|replay|hardware_smoke '
                        'only); default false keeps modes untouched'),
        DeclareLaunchArgument(
            'mask_id_enabled', default_value='false',
            description='autoaim_tracker MaskID masking (sentry27 profile '
                        'perception fact); true requires profile-backed '
                        'color_map_file + yaml_file and fails closed '
                        'without them'),
        DeclareLaunchArgument(
            'color_map_file', default_value='',
            description='color-map image for MaskID masking (required when '
                        'mask_id_enabled:=true)'),
        DeclareLaunchArgument(
            'yaml_file', default_value='',
            description='color-map YAML for MaskID masking (required when '
                        'mask_id_enabled:=true)'),
        DeclareLaunchArgument(
            'decision', default_value='false',
            description='compose the decision layer (referee_adapter + '
                        'decision_node + tovision_adapter; bench_loopback|'
                        'hardware_smoke only); default false keeps decision '
                        'startup fail-closed'),
        DeclareLaunchArgument(
            'decision_xml',
            default_value=PathJoinSubstitution([
                FindPackageShare('bt'), 'config', 'xml', 'PatrolSpin.xml']),
            description='behavior tree for decision:=true; default PatrolSpin.xml '
                        '(practice, no referee). Match: .../RMUL_26_11_13.xml'),
        DeclareLaunchArgument(
            'nav2', default_value='false',
            description='compose the full nav2 stack (navigation_launch.py + '
                        'map_server + dog_map) on the bench_loopback/'
                        'hardware_smoke command chain; default false keeps '
                        'the stack fail-closed'),
        DeclareLaunchArgument(
            'lidar_driver', default_value='false',
            description='hardware_smoke only: launch the livox lidar driver '
                        'with /sensors/* remaps; default false keeps the '
                        'driver fail-closed'),
        DeclareLaunchArgument(
            'acados_lib_dir',
            default_value=os.path.join(
                os.environ.get('ACADOS_SOURCE_DIR', '/home/ben/acados'),
                'lib'),
            description='acados lib dir for hero_mpc_controller '
                        '(libhpipm/libacados), nav2 composition only'),
        DeclareLaunchArgument(
            'static_map_yaml',
            default_value=os.path.join(bringup_pkg, 'maps', 'RMUC.yaml'),
            description='nav2 only: 2D map yaml for map_server (costmap '
                        'static layer) and dog_map, in the prior_map frame '
                        '(scripts/pcd_to_nav_map.py builds one from prior.pcd)'),
        DeclareLaunchArgument(
            'use_static_layer', default_value='true',
            description='nav2 only: false = no 2D prior map; costmaps and '
                        'dog_map use live obstacles only (pair with '
                        'use_map_server:=false)'),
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
            'use_map_server', default_value='true',
            description='nav2 only: launch map_server for the static layer'),
        OpaqueFunction(function=validate_mode),
        GroupAction(actions=[
            SetEnvironmentVariable(
                'LD_LIBRARY_PATH', ld_library_path_without_vendor_libusb()),
            lio_include,
            small_gicp_reloc,
        ]),
        map_odom_identity,
        robot_state_publisher,
        vision_targets_include,
        decision_include,
        # acados first: the nav2 container/servers read LD_LIBRARY_PATH when
        # their process starts, so the append must precede the include.
        acados_lib_env,
        navigation_include,
        replay_source,
        test_command_source,
        bench_reference_source,
        smoke_test_command_source,
        smoke_bench_reference_source,
        fake_vel_transform,
        hardware_bridge,
        livox_lidar_driver,
        disabled_log,
    ])
