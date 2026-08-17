import os
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import Shutdown, TimerAction
from launch.substitutions import Command
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    bringup_share = get_package_share_directory("rm_vision_bringup")
    launch_params = yaml.safe_load(
        open(os.path.join(bringup_share, "config", "launch_params.yaml"))
    )
    node_params = yaml.safe_load(
        open(os.path.join(bringup_share, "config", "node_params.yaml"))
    )

    camera_params = dict(node_params["/camera_node"]["ros__parameters"])
    tracker_params = dict(node_params["/armor_tracker"]["ros__parameters"])
    serial_params = dict(node_params["/serial_driver"]["ros__parameters"])

    detector_type = launch_params.get("detector_type", "opencv")
    detector_key = "/armor_detector_openvino" if detector_type == "openvino" else "/armor_detector"
    detector_params = dict(node_params[detector_key]["ros__parameters"])

    dual_camera = launch_params.get("dual_camera", True)

    front_camera_serial = launch_params.get("front_camera_serial", "")
    rear_camera_serial = launch_params.get("rear_camera_serial", "")

    def get_camera_params(namespace):
        params = dict(camera_params)
        namespace_camera_key = f"/{namespace}_camera_node"
        namespace_camera_params = node_params.get(namespace_camera_key, {}).get("ros__parameters", {})
        params.update(namespace_camera_params)
        return params

    def make_detector_remappings(namespace):
        namespaced_prefix = f"/{namespace}/detector"
        return [
            ("/image_raw", f"/{namespace}/image_raw"),
            ("/camera_info", f"/{namespace}/camera_info"),
            # Remap both absolute and relative detector topics so opencv/openvino nodes
            # can coexist without cross-camera topic collisions.
            ("/detector/armors", f"{namespaced_prefix}/armors"),
            ("detector/armors", f"{namespaced_prefix}/armors"),
            ("/detector/marker", f"{namespaced_prefix}/marker"),
            ("detector/marker", f"{namespaced_prefix}/marker"),
            ("/detector/debug_lights", f"{namespaced_prefix}/debug_lights"),
            ("detector/debug_lights", f"{namespaced_prefix}/debug_lights"),
            ("/detector/debug_armors", f"{namespaced_prefix}/debug_armors"),
            ("detector/debug_armors", f"{namespaced_prefix}/debug_armors"),
            ("/detector/binary_img", f"{namespaced_prefix}/binary_img"),
            ("detector/binary_img", f"{namespaced_prefix}/binary_img"),
            ("/detector/number_img", f"{namespaced_prefix}/number_img"),
            ("detector/number_img", f"{namespaced_prefix}/number_img"),
            ("/detector/result_img", f"{namespaced_prefix}/result_img"),
            ("detector/result_img", f"{namespaced_prefix}/result_img"),
            ("/detector/debug_img", f"{namespaced_prefix}/debug_img"),
            ("detector/debug_img", f"{namespaced_prefix}/debug_img"),
        ]

    def make_camera_detector_container(namespace, device_index, frame_id, camera_serial=""):
        if launch_params["camera"] not in ("hik", "hik_camera"):
            raise ValueError("Dual camera bringup currently supports hik_camera only")

        camera_node = ComposableNode(
            package="hik_camera",
            plugin="hik_camera::HikCameraNode",
            name="camera_node",
            namespace=namespace,
            parameters=[get_camera_params(namespace), {
                "device_index": device_index,
                "frame_id": frame_id,
                "camera_serial": camera_serial,
            }],
            extra_arguments=[{"use_intra_process_comms": True}],
        )

        if detector_type == "opencv":
            detector_node = ComposableNode(
                package="armor_detector",
                plugin="rm_auto_aim::ArmorDetectorNode",
                name="armor_detector",
                namespace=namespace,
                parameters=[detector_params],
                remappings=make_detector_remappings(namespace),
                extra_arguments=[{"use_intra_process_comms": True}],
            )
            log_level_name = "armor_detector"
        elif detector_type == "openvino":
            detector_node = ComposableNode(
                package="armor_detector_openvino",
                plugin="rm_auto_aim::ArmorDetectorOpenvinoNode",
                name="armor_detector_openvino",
                namespace=namespace,
                parameters=[detector_params],
                remappings=make_detector_remappings(namespace),
                extra_arguments=[{"use_intra_process_comms": True}],
            )
            log_level_name = "armor_detector_openvino"
        else:
            raise ValueError(f"Unsupported detector type: {detector_type}")

        return ComposableNodeContainer(
            name=f"{namespace}_camera_detector_container",
            namespace="",
            package="rclcpp_components",
            executable="component_container",
            composable_node_descriptions=[camera_node, detector_node],
            output="both",
            emulate_tty=True,
            ros_arguments=["--ros-args", "--log-level",
                           f"{log_level_name}:={launch_params['detector_log_level']}"],
            on_exit=Shutdown(),
        )

    robot_description = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{
            "robot_description": Command([
                "xacro ",
                os.path.join(
                    get_package_share_directory("rm_gimbal_description"),
                    "urdf",
                    "rm_gimbal.urdf.xacro",
                ),
                " xyz:=", launch_params["odom2camera"]["xyz"],
                " rpy:=", launch_params["odom2camera"]["rpy"],
            ]),
            "publish_frequency": 1000.0,
        }],
    )

    front_container = make_camera_detector_container(
        "front", 0, "camera_optical_frame", front_camera_serial
    )
    launch_list = [robot_description, front_container]

    if dual_camera:
        rear_container = make_camera_detector_container(
            "rear", 1, "rear_camera_optical_frame", rear_camera_serial
        )
        launch_list.append(rear_container)

    serial_driver_node = Node(
        package="rm_serial_driver",
        executable="rm_serial_driver_node",
        name="serial_driver",
        output="both",
        emulate_tty=True,
        parameters=[serial_params],
        on_exit=Shutdown(),
        ros_arguments=["--ros-args", "--log-level",
                       f"serial_driver:={launch_params['serial_log_level']}"],
    )

    front_tracker_node = Node(
        package="armor_tracker",
        executable="armor_tracker_node",
        namespace="front",
        name="armor_tracker",
        output="both",
        emulate_tty=True,
        parameters=[tracker_params],
        remappings=[
            ("/detector/armors", "/front/detector/armors"),
            ("/tracker/target", "/front/tracker/target"),
        ],
        ros_arguments=["--ros-args", "--log-level",
                       f"armor_tracker:={launch_params['tracker_log_level']}"],
    )

    launch_list.extend([
        TimerAction(period=1.5, actions=[serial_driver_node]),
        TimerAction(period=2.0, actions=[front_tracker_node]),
    ])

    return LaunchDescription(launch_list)
