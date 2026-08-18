from pathlib import Path
from xml.etree import ElementTree


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
MODEL_PATH = PACKAGE_ROOT / "models" / "sentry_robot" / "model.sdf"
WORLD_PATH = PACKAGE_ROOT / "worlds" / "empty_livox.sdf"
LAUNCH_PATH = PACKAGE_ROOT / "launch" / "gz_simulation.launch.py"
RMUC_WORLD_PATH = (
    PACKAGE_ROOT.parent / "pb_rm_simulation" / "worlds" / "RMUC2024.sdf"
)


def test_sentry_model_preserves_frames_and_extrinsics() -> None:
    # Given: the native Gazebo Sim robot description.
    root = ElementTree.parse(MODEL_PATH).getroot()
    model = root.find("model")

    # When: links and fixed-joint poses are read from the SDF structure.
    links = {link.attrib["name"] for link in model.findall("link")}
    joint_poses = {
        joint.attrib["name"]: joint.findtext("pose")
        for joint in model.findall("joint")
    }

    # Then: navigation and sensor frame contracts match the measured mounting.
    assert {"base_footprint", "base_link", "imu_link", "livox_frame"} <= links
    assert joint_poses["base_footprint_to_base_link"] == "0 0 0.10 0 0 0"
    assert joint_poses["imu_joint"] == "0.12 0 0.125 0 0 0"
    assert joint_poses["livox_joint"] == "0.12 0 0.175 0 0 0"


def test_sentry_model_uses_native_gazebo_plugins_without_odom_or_tf() -> None:
    # Given: the native Gazebo Sim robot description.
    root = ElementTree.parse(MODEL_PATH).getroot()
    model = root.find("model")

    # When: plugin and sensor configuration is inspected structurally.
    controller = model.find("plugin[@name='gz_livox_simulation::HolonomicPoseSystem']")
    imu = model.find("link[@name='imu_link']/sensor[@type='imu']")
    livox = model.find("link[@name='livox_frame']/sensor[@type='custom']/plugin")
    model_xml = ElementTree.tostring(model, encoding="unicode")

    # Then: only command, IMU, and Livox contracts are configured.
    assert controller is not None
    assert controller.findtext("topic") == "/cmd_vel_chassis"
    assert imu is not None
    assert imu.findtext("topic") == "/livox/imu"
    assert imu.findtext("gz_frame_id") == "imu_link"
    assert livox is not None
    assert livox.findtext("frame_id") == "livox_frame"
    assert livox.findtext("topic") == "/livox/lidar"
    assert all(marker not in model_xml for marker in ("gazebo_ros", "libgazebo_", "Odometry", "<tf"))


def test_empty_world_spawns_sentry_at_preserved_pose() -> None:
    # Given: the package's executable Gazebo Sim world.
    root = ElementTree.parse(WORLD_PATH).getroot()
    world = root.find("world")

    # When: the sentry model include is selected.
    includes = {
        include.findtext("uri"): include.findtext("pose")
        for include in world.findall("include")
    }

    # Then: the default RMUC spawn pose remains unchanged.
    assert includes["model://sentry_robot"] == "6.35 7.6 0.2 0 0 0"


def test_launch_selects_raycast_capable_physics() -> None:
    # Given: the Gazebo Sim launch description and RMUC world.
    launch_source = LAUNCH_PATH.read_text(encoding="utf-8")
    rmuc_world = ElementTree.parse(RMUC_WORLD_PATH).getroot().find("world")

    # When: Gazebo server arguments and DART collision settings are inspected.
    physics_argument = "--physics-engine gz-physics-dartsim-plugin"
    collision_detector = rmuc_world.findtext(
        "physics/dart/collision_detector"
    )

    # Then: the backend exposes ray intersections through Bullet collision queries.
    assert physics_argument in launch_source
    assert collision_detector == "bullet"
