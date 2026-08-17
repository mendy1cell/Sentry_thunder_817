import ast
from pathlib import Path


SIMULATION_PACKAGE = Path(__file__).resolve().parents[1]
SOURCE_ROOT = SIMULATION_PACKAGE.parents[1]


def source_text(relative_path: str) -> str:
    return (SOURCE_ROOT / relative_path).read_text(encoding="utf-8")


def test_bringup_sim_preserves_public_arguments() -> None:
    launch_source = source_text("rm_nav_bringup/launch/bringup_sim.launch.py")
    launch_tree = ast.parse(launch_source)
    declared_arguments = {
        node.args[0].value
        for node in ast.walk(launch_tree)
        if isinstance(node, ast.Call)
        and isinstance(node.func, ast.Name)
        and node.func.id == "DeclareLaunchArgument"
        and node.args
        and isinstance(node.args[0], ast.Constant)
        and isinstance(node.args[0].value, str)
    }

    assert {
        "use_sim_time",
        "lio",
        "lio_rviz",
        "nav_rviz",
        "pb2025_mode",
        "world",
        "mode",
        "localization",
        "enable_scpp",
    } <= declared_arguments


def test_active_simulation_sources_exclude_gazebo_classic() -> None:
    active_sources = {
        "rm_nav_bringup/launch/bringup_sim.launch.py",
        "rm_nav_bringup/launch/sensors_sim.launch.py",
        "rm_simulation/pb_rm_simulation/launch/rm_simulation.launch.py",
        "rm_simulation/pb_rm_simulation/urdf/simulation_waking_robot.xacro",
    }
    classic_markers = (
        "gazebo_ros",
        "gzserver",
        "gzclient",
        "spawn_entity.py",
        "libgazebo_",
    )

    references = {
        relative_path: tuple(
            marker for marker in classic_markers if marker in source_text(relative_path)
        )
        for relative_path in active_sources
        if any(marker in source_text(relative_path) for marker in classic_markers)
    }

    assert not references, f"Gazebo Classic references remain: {references}"


def test_simulation_contract_preserves_topics_types_and_frames() -> None:
    sensor_source = source_text("rm_nav_bringup/launch/sensors_sim.launch.py")
    bringup_source = source_text("rm_nav_bringup/launch/bringup_sim.launch.py")
    lio_source = source_text("rm_nav_bringup/launch/super_lio_bringup_sim.launch.py")
    nav2_source = source_text("rm_nav_bringup/launch/nav2_sim.launch.py")
    mapper_source = source_text(
        "rm_nav_bringup/config/simulation/mapper_params_online_async_sim.yaml"
    )
    motion_source = source_text("rm_nav_bringup/launch/motion_sim.launch.py")
    gazebo_sim_source = source_text(
        "rm_simulation/gz_livox_simulation/launch/gz_simulation.launch.py"
    )
    livox_system_source = source_text(
        "rm_simulation/gz_livox_simulation/src/livox_raycast_system.cpp"
    )

    assert "gz_livox_simulation" in sensor_source
    assert "gz_simulation.launch.py" in sensor_source
    assert "robot_state_publisher" in sensor_source
    assert "sentry_robot_sim.xacro" in bringup_source
    assert "ros_gz_bridge" in gazebo_sim_source
    assert "parameter_bridge" in gazebo_sim_source
    assert "/livox/imu@sensor_msgs/msg/Imu[gz.msgs.IMU" in gazebo_sim_source
    assert "/livox/lidar" in lio_source
    assert "/livox/imu" in lio_source
    assert "/lio/odom" in lio_source
    assert "livox_ros_driver2::msg::CustomMsg" in livox_system_source
    assert "livox_frame" in livox_system_source
    assert "/Odometry" in motion_source
    assert "remappings=[('odometry', '/Odometry')]" in lio_source
    assert "/cmd_vel_chassis" in motion_source
    assert "base_footprint" in motion_source


def test_super_lio_mapping_recorder_is_opt_in() -> None:
    # Given: the Super-LIO simulation launch source.
    launch_tree = ast.parse(
        source_text("rm_nav_bringup/launch/super_lio_bringup_sim.launch.py")
    )

    # When: launch arguments and ROS nodes are inspected structurally.
    declared_arguments = {
        node.args[0].value: ast.literal_eval(keyword.value)
        for node in ast.walk(launch_tree)
        if isinstance(node, ast.Call)
        and isinstance(node.func, ast.Name)
        and node.func.id == "DeclareLaunchArgument"
        and node.args
        and isinstance(node.args[0], ast.Constant)
        and isinstance(node.args[0].value, str)
        for keyword in node.keywords
        if keyword.arg == "default_value"
    }
    recorder_nodes = [
        node
        for node in ast.walk(launch_tree)
        if isinstance(node, ast.Call)
        and isinstance(node.func, ast.Name)
        and node.func.id == "Node"
        and any(
            keyword.arg == "package"
            and isinstance(keyword.value, ast.Constant)
            and keyword.value.value == "scpp_candidate"
            for keyword in node.keywords
        )
    ]

    # Then: recording is disabled by default and all machine-consumed wiring is present.
    assert declared_arguments["record_scpp_data"].lower() == "false"
    assert declared_arguments["scpp_data_dir"] == "scpp_database"
    assert len(recorder_nodes) == 1
    recorder_source = ast.unparse(recorder_nodes[0])
    assert "IfCondition(record_scpp_data)" in recorder_source
    assert "executable='scpp_mapping_recorder_node'" in recorder_source
    assert "'cloud_topic': '/livox/lidar/pointcloud'" in recorder_source
    assert "'odom_topic': '/Odometry'" in recorder_source
    assert "'output_dir': scpp_data_dir" in recorder_source
    assert "'use_sim_time': use_sim_time" in recorder_source


def test_simulation_gz_uses_dartsim_engine() -> None:
    """Gazebo launch must use DART, not Bullet Featherstone or ODE."""
    launch_source = source_text(
        "rm_simulation/gz_livox_simulation/launch/gz_simulation.launch.py"
    )
    assert "gz-physics-dartsim-plugin" in launch_source
    assert "bullet-featherstone" not in launch_source
    assert "gz-physics-bullet" not in launch_source


def test_simulation_nav2_uses_jazzy_navfn_plugin_type() -> None:
    # Given: the Nav2 parameters selected by simulation bringup.
    nav2_source = source_text(
        "rm_nav_bringup/config/simulation/nav2_params_sim.yaml"
    )

    # When: the configured planner plugin type is inspected.
    declared_type = 'plugin: "nav2_navfn_planner::NavfnPlanner"'
    obsolete_type = 'plugin: "nav2_navfn_planner/NavfnPlanner"'

    # Then: pluginlib receives the type declared by Nav2 on Jazzy.
    assert declared_type in nav2_source
    assert obsolete_type not in nav2_source


def test_simulation_nav2_bt_navigator_omits_plugin_lib_names() -> None:
    """Jazzy auto-registers built-in BT plugins; an explicit empty list causes bt_navigator to abort."""
    import yaml

    nav2_path = (
        SOURCE_ROOT / "rm_nav_bringup/config/simulation/nav2_params_sim.yaml"
    )
    data = yaml.safe_load(nav2_path.read_text(encoding="utf-8"))
    bt_params = data["bt_navigator"]["ros__parameters"]
    assert "plugin_lib_names" not in bt_params, (
        "plugin_lib_names must be absent so Jazzy auto-registration is used; "
        f"got {bt_params['plugin_lib_names']!r}"
    )


def test_simulation_nav2_uses_jazzy_behavior_plugin_types() -> None:
    # Given: the Nav2 parameters selected by simulation bringup.
    nav2_source = source_text(
        "rm_nav_bringup/config/simulation/nav2_params_sim.yaml"
    )

    # When: the stock behavior plugin types are inspected.
    jazzy_types = [
        'plugin: "nav2_behaviors::Spin"',
        'plugin: "nav2_behaviors::DriveOnHeading"',
        'plugin: "nav2_behaviors::Wait"',
        'plugin: "nav2_behaviors::AssistedTeleop"',
    ]
    obsolete_slash_types = [
        'plugin: "nav2_behaviors/Spin"',
        'plugin: "nav2_behaviors/DriveOnHeading"',
        'plugin: "nav2_behaviors/Wait"',
        'plugin: "nav2_behaviors/AssistedTeleop"',
    ]

    # Then: pluginlib receives the C++ namespaced class names declared by Nav2 on Jazzy.
    for jazzy_type in jazzy_types:
        assert jazzy_type in nav2_source, f"Missing Jazzy type: {jazzy_type}"
    for obsolete_type in obsolete_slash_types:
        assert obsolete_type not in nav2_source, f"Obsolete slash type still present: {obsolete_type}"
    # And: the stale angle-bracket template form is rejected.
    assert "DriveOnHeading<>" not in nav2_source, "Angle-bracket template form DriveOnHeading<> is stale; use DriveOnHeading"

    # And: the custom pb_nav2_behaviors/BackUpFreeSpace entry is preserved.
    assert 'plugin: "pb_nav2_behaviors/BackUpFreeSpace"' in nav2_source


def test_livox_raycast_uses_world_pose_on_dedicated_query_entity() -> None:
    # Given: the Gazebo Sim Livox system source.
    livox_source = source_text(
        "rm_simulation/gz_livox_simulation/src/livox_raycast_system.cpp"
    )

    # When: the ECS raycast query lifecycle is inspected.
    compact_source = " ".join(livox_source.split())
    query_pose = (
        "ecm.CreateComponent( raycast_entity_, "
        "gz::sim::components::Pose(gz::sim::worldPose(entity_, ecm)))"
    )
    query_raycast = (
        "ecm.CreateComponent(raycast_entity_, "
        "gz::sim::components::RaycastData())"
    )
    refreshed_pose = (
        "pose->Data() = gz::sim::worldPose(entity_, ecm);"
    )

    # Then: physics sees Pose and RaycastData together without changing the sensor pose.
    assert "raycast_entity_ = ecm.CreateEntity();" in compact_source
    assert query_pose in compact_source
    assert query_raycast in compact_source
    assert refreshed_pose in compact_source
    assert compact_source.count(
        "Component<gz::sim::components::RaycastData>(raycast_entity_)"
    ) == 2
    assert "components::RaycastData>(entity_)" not in compact_source
    assert "components::Pose>(entity_)" not in livox_source
