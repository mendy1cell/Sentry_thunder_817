import os
from typing import List

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import LoadComposableNodes, Node
from launch_ros.descriptions import ComposableNode, ParameterFile
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml

# The workspace carries its own BehaviorTree.CPP build (decision/BehaviorTree.CPP)
# which shadows the system library via LD_LIBRARY_PATH; nav2's BT node plugins
# are compiled against the system one and abort with SIGFPE inside
# BehaviorTreeFactory::registerFromPlugin when mixed. bt_navigator must resolve
# the system library first.
ROS_DISTRO_LIB = f"/opt/ros/{os.environ.get('ROS_DISTRO', 'jazzy')}/lib"


def generate_launch_description():
    # Get the launch directory
    bringup_dir = get_package_share_directory("hero2025_nav_bringup")

    namespace = LaunchConfiguration("namespace")
    use_sim_time = LaunchConfiguration("use_sim_time")
    autostart = LaunchConfiguration("autostart")
    params_file = LaunchConfiguration("params_file")
    world = LaunchConfiguration("world")
    map_yaml_path = LaunchConfiguration("map_yaml_path")
    # Real-car prior map, installed under share/.../maps (CMakeLists
    # INSTALL_TO_SHARE). Sim worlds override this via the world lookup below.
    rmuc_map_path = os.path.join(bringup_dir, "maps", "RMUC.yaml")
    use_map_server = LaunchConfiguration("use_map_server")
    use_composition = LaunchConfiguration("use_composition")
    container_name = LaunchConfiguration("container_name")
    container_name_full = (namespace, "/", container_name)
    use_respawn = LaunchConfiguration("use_respawn")
    log_level = LaunchConfiguration("log_level")

    lifecycle_nodes = [
        "controller_server",
        "smoother_server",
        "planner_server",
        "behavior_server",
        "bt_navigator",
        "waypoint_follower",
        "velocity_smoother",
    ]

    # map_server is a lifecycle node that only exists on the real-car nav2
    # path (use_map_server:=true). The sim path keeps it out of the lifecycle
    # manager's node_names too: nav2_params_sim.yaml has no usable map_server
    # block and an unconditional map_server would fail configure on an empty
    # yaml_filename. Built as a PythonExpression coerced to List[str] by
    # ParameterValue (yaml.safe_load), since launch has no conditional-list
    # primitive.
    lifecycle_node_names = ParameterValue(
        PythonExpression([
            repr(lifecycle_nodes),
            " + (['map_server'] if '", use_map_server, "' == 'true' else [])",
        ]),
        value_type=List[str],
    )

    # Create our own temporary YAML files that include substitutions
    param_substitutions = {"use_sim_time": use_sim_time, "autostart": autostart}

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites=param_substitutions,
            convert_types=True,
        ),
        allow_substs=True,
    )

    stdout_linebuf_envvar = SetEnvironmentVariable(
        "RCUTILS_LOGGING_BUFFERED_STREAM", "1"
    )

    colorized_output_envvar = SetEnvironmentVariable("RCUTILS_COLORIZED_OUTPUT", "1")

    declare_namespace_cmd = DeclareLaunchArgument(
        "namespace", default_value="", description="Top-level namespace"
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation (Gazebo) clock if true",
    )

    declare_params_file_cmd = DeclareLaunchArgument(
        "params_file",
        default_value=os.path.join(
            bringup_dir, "config", "nav2_params.yaml"
        ),
        description="Full path to the ROS2 parameters file to use for all launched nodes",
    )

    declare_autostart_cmd = DeclareLaunchArgument(
        "autostart",
        default_value="true",
        description="Automatically startup the nav2 stack",
    )

    declare_use_composition_cmd = DeclareLaunchArgument(
        "use_composition",
        default_value="False",
        description="Use composed bringup if True",
    )

    declare_container_name_cmd = DeclareLaunchArgument(
        "container_name",
        default_value="nav2_container",
        description="the name of container that nodes will load in if use composition",
    )

    declare_use_respawn_cmd = DeclareLaunchArgument(
        "use_respawn",
        default_value="False",
        description="Whether to respawn if a node crashes. Applied when composition is disabled.",
    )

    declare_log_level_cmd = DeclareLaunchArgument(
        "log_level", default_value="info", description="log level"
    )

    declare_world_cmd = DeclareLaunchArgument(
        "world",
        default_value="",
        description="Sim world name. Non-empty selects the per-world prior-map "
                    "lookup (sim); empty uses the fixed RMUC prior (real car).",
    )

    declare_map_yaml_path_cmd = DeclareLaunchArgument(
        "map_yaml_path",
        default_value=rmuc_map_path,
        description="Prior-map yaml for dog_map (real-car default: "
                    "maps/RMUC.yaml).",
    )

    declare_use_map_server_cmd = DeclareLaunchArgument(
        "use_map_server",
        default_value="false",
        description="Launch the nav2 map_server node (real-car prior map). "
                    "Must stay false in sim: the sim params variant carries "
                    "an empty map_server.yaml_filename that would make an "
                    "unconditional map_server fail to configure.",
    )

    resolved_map_yaml_path = PythonExpression([
        "'", rmuc_map_path, "' if '", world,
        "'.lower().startswith('rmuc') else ('' if '", world,
        "'.lower().startswith('rmul') else '", map_yaml_path, "')",
    ])

    dog_map_node = Node(
        namespace=namespace,
        package="dog_map",
        executable="dog_map_node",
        name="dog_map_node",
        output="screen",
        respawn=use_respawn,
        respawn_delay=2.0,
        arguments=["--ros-args", "--log-level", log_level],
        parameters=[
            configured_params,
            {"map_yaml_path": resolved_map_yaml_path},
        ],
    )
    load_nodes = GroupAction(
        condition=UnlessCondition(use_composition),
        actions=[
            Node(
                namespace=namespace,
                package="nav2_controller",
                executable="controller_server",
                name="controller_server",
                output="screen",
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=["--ros-args", "--log-level", log_level],
                remappings=[("cmd_vel", "cmd_vel_controller")],
            ),
            Node(
                namespace=namespace,
                package="nav2_smoother",
                executable="smoother_server",
                name="smoother_server",
                output="screen",
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=["--ros-args", "--log-level", log_level],
            ),
            Node(
                namespace=namespace,
                package="nav2_planner",
                executable="planner_server",
                name="planner_server",
                output="screen",
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=["--ros-args", "--log-level", log_level],
            ),
            Node(
                namespace=namespace,
                package="nav2_behaviors",
                executable="behavior_server",
                name="behavior_server",
                output="screen",
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=["--ros-args", "--log-level", log_level],
                remappings=[("cmd_vel", "cmd_vel_controller")]
            ),
            Node(
                namespace=namespace,
                package="nav2_bt_navigator",
                executable="bt_navigator",
                name="bt_navigator",
                output="screen",
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=["--ros-args", "--log-level", log_level],
                additional_env={
                    "LD_LIBRARY_PATH": ROS_DISTRO_LIB + ":" + os.environ.get("LD_LIBRARY_PATH", "")
                },
                # Inert cmd_vel remap removed: bt_navigator neither publishes nor
                # subscribes cmd_vel directly; only velocity_smoother targets
                # /control/nav_cmd_vel.
            ),
            Node(
                namespace=namespace,
                package="nav2_waypoint_follower",
                executable="waypoint_follower",
                name="waypoint_follower",
                output="screen",
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=["--ros-args", "--log-level", log_level],
            ),
            Node(
                namespace=namespace,
                package="nav2_velocity_smoother",
                executable="velocity_smoother",
                name="velocity_smoother",
                output="screen",
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=["--ros-args", "--log-level", log_level],
                remappings=[
                    ("cmd_vel", "cmd_vel_controller"),  # remap input
                    ("cmd_vel_smoothed", "/control/nav_cmd_vel"),  # remap output
                ],
            ),
            Node(
                namespace=namespace,
                package="nav2_map_server",
                executable="map_server",
                name="map_server",
                output="screen",
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[
                    configured_params,
                    {"yaml_filename": rmuc_map_path},
                ],
                arguments=["--ros-args", "--log-level", log_level],
                condition=IfCondition(use_map_server),
            ),
            Node(
                namespace=namespace,
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_navigation",
                output="screen",
                arguments=["--ros-args", "--log-level", log_level],
                parameters=[
                    {"use_sim_time": use_sim_time},
                    {"autostart": autostart},
                    {"node_names": lifecycle_node_names},
                ],
            ),
        ],
    )

    load_composable_nodes = LoadComposableNodes(
        condition=IfCondition(use_composition),
        target_container=container_name_full,
        composable_node_descriptions=[
            ComposableNode(
                namespace=namespace,
                package="nav2_controller",
                plugin="nav2_controller::ControllerServer",
                name="controller_server",
                parameters=[configured_params],
                remappings=[("cmd_vel", "cmd_vel_controller")],
            ),
            ComposableNode(
                namespace=namespace,
                package="nav2_smoother",
                plugin="nav2_smoother::SmootherServer",
                name="smoother_server",
                parameters=[configured_params],
            ),
            ComposableNode(
                namespace=namespace,
                package="nav2_planner",
                plugin="nav2_planner::PlannerServer",
                name="planner_server",
                parameters=[configured_params],
            ),
            ComposableNode(
                namespace=namespace,
                package="nav2_behaviors",
                plugin="behavior_server::BehaviorServer",
                name="behavior_server",
                parameters=[configured_params],
                remappings=[
                    ("cmd_vel", "cmd_vel_controller"),  # remap output via smoother
                ],
            ),
            ComposableNode(
                namespace=namespace,
                package="nav2_bt_navigator",
                plugin="nav2_bt_navigator::BtNavigator",
                name="bt_navigator",
                parameters=[configured_params],
            ),
            ComposableNode(
                namespace=namespace,
                package="nav2_waypoint_follower",
                plugin="nav2_waypoint_follower::WaypointFollower",
                name="waypoint_follower",
                parameters=[configured_params],
            ),
            ComposableNode(
                namespace=namespace,
                package="nav2_velocity_smoother",
                plugin="nav2_velocity_smoother::VelocitySmoother",
                name="velocity_smoother",
                parameters=[configured_params],
                remappings=[
                    ("cmd_vel", "cmd_vel_controller"),  # remap input
                    ("cmd_vel_smoothed", "/control/nav_cmd_vel"),  # remap output
                ],
            ),
            ComposableNode(
                namespace=namespace,
                package="nav2_lifecycle_manager",
                plugin="nav2_lifecycle_manager::LifecycleManager",
                name="lifecycle_manager_navigation",
                parameters=[
                    {
                        "use_sim_time": use_sim_time,
                        "autostart": autostart,
                        "node_names": lifecycle_node_names,
                    }
                ],
            ),
        ],
    )

    # map_server is composable too, but conditions only attach to a whole
    # LoadComposableNodes action (not to a single ComposableNode), so it is
    # loaded separately and only when both switches are on.
    load_map_server_composable = LoadComposableNodes(
        condition=IfCondition(
            PythonExpression([
                "'", use_composition, "'.lower() == 'true' and '",
                use_map_server, "'.lower() == 'true'",
            ])
        ),
        target_container=container_name_full,
        composable_node_descriptions=[
            ComposableNode(
                namespace=namespace,
                package="nav2_map_server",
                plugin="nav2_map_server::MapServer",
                name="map_server",
                parameters=[
                    configured_params,
                    {"yaml_filename": rmuc_map_path},
                ],
            ),
        ],
    )

    # Create the launch description and populate
    ld = LaunchDescription()

    # Set environment variables
    ld.add_action(stdout_linebuf_envvar)
    ld.add_action(colorized_output_envvar)

    # Declare the launch options
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_use_composition_cmd)
    ld.add_action(declare_container_name_cmd)
    ld.add_action(declare_use_respawn_cmd)
    ld.add_action(declare_log_level_cmd)
    ld.add_action(declare_world_cmd)
    ld.add_action(declare_map_yaml_path_cmd)
    ld.add_action(declare_use_map_server_cmd)
    ld.add_action(dog_map_node)
    # Add the actions to launch all of the navigation nodes
    ld.add_action(load_nodes)
    ld.add_action(load_composable_nodes)
    ld.add_action(load_map_server_composable)

    return ld
