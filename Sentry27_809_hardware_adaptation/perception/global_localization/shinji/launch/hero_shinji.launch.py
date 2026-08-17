"""HERO normalized shinji (global localization) launch.

Requires an explicit prior global map directory containing
globalmap_origin.pcd / globalmap_filtered.pcd / globalmap_features.pcd.
The template config's runtime paths are substituted into a deterministic
runtime config file; the node itself fails closed on an empty map.
"""

import json
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

REQUIRED_MAPS = (
    "globalmap_origin.pcd",
    "globalmap_filtered.pcd",
    "globalmap_features.pcd",
)
RUNTIME_CONFIG = os.path.join(
    tempfile.gettempdir(), "sentry27_shinji",
    f"runtime_config_{os.getpid()}.json")
TRUTHY_PUBLISH_TF = ("true", "1")


def _coerce_publish_tf(value: str) -> bool:
    """Normalize a launch argument string to a bool.

    Only 'true' and '1' (case-insensitive) are truthy; every other value
    ('false', 'False', '0', 'yes', '') is falsy. modes_launch.py emits the
    Python literals 'True'/'False' for relocalization:=shinji/auto, so the
    comparison must be case-insensitive.
    """
    return value.strip().lower() in TRUTHY_PUBLISH_TF


def _substitute_placeholders(value, placeholders):
    if isinstance(value, dict):
        return {key: _substitute_placeholders(item, placeholders)
                for key, item in value.items()}
    if isinstance(value, list):
        return [_substitute_placeholders(item, placeholders)
                for item in value]
    if isinstance(value, str):
        result = value
        for token, replacement in placeholders.items():
            result = result.replace(token, replacement)
        return result
    return value


def _render_runtime_config(globalmap_directory, publish_tf, teaser_enabled,
                           pkg_share_dir, runtime_dir):
    template_path = os.path.join(pkg_share_dir, 'config', 'hero_normalized.json')
    with open(template_path) as stream:
        config = json.load(stream)
    ros = config.get('ros')
    if not isinstance(ros, dict) or 'publish_map2odom_tf' not in ros:
        raise RuntimeError(
            "template config missing 'ros.publish_map2odom_tf'; refusing to silently no-op the publish_tf coercion")
    ros['publish_map2odom_tf'] = _coerce_publish_tf(publish_tf)
    config['teaser']['enable'] = _coerce_publish_tf(teaser_enabled)
    return _substitute_placeholders(config, {
        '__GLOBALMAP_DIRECTORY__': globalmap_directory,
        '__RUNTIME_DIR__': runtime_dir,
    })


def validate_and_configure(context, *args, **kwargs):
    globalmap_directory = LaunchConfiguration('globalmap_directory').perform(context)
    publish_tf = LaunchConfiguration('publish_tf').perform(context)
    teaser_enabled = LaunchConfiguration('teaser_enabled').perform(context)
    if not globalmap_directory:
        raise RuntimeError(
            "globalmap_directory is required for shinji global localization")
    if not os.path.isdir(globalmap_directory):
        raise RuntimeError(f"globalmap_directory does not exist: {globalmap_directory}")
    missing = [name for name in REQUIRED_MAPS
               if not os.path.isfile(os.path.join(globalmap_directory, name))]
    if missing:
        raise RuntimeError(
            f"globalmap_directory missing required maps {missing}: "
            f"{globalmap_directory}")
    pkg = get_package_share_directory('shinji')
    runtime_dir = os.path.dirname(RUNTIME_CONFIG)
    os.makedirs(runtime_dir, exist_ok=True)
    config = _render_runtime_config(
        globalmap_directory, publish_tf, teaser_enabled, pkg, runtime_dir)
    with open(RUNTIME_CONFIG, "w") as stream:
        json.dump(config, stream, indent=2, ensure_ascii=False)
    return []


def generate_launch_description():
    globalmap_directory = LaunchConfiguration('globalmap_directory')
    use_sim_time = LaunchConfiguration('use_sim_time')

    node = Node(
        package='shinji',
        executable='shinji_node_exe',
        name='shinji',
        output='screen',
        parameters=[{'config_file': RUNTIME_CONFIG,
                     'use_sim_time': use_sim_time}],
        remappings=[('/shinji/query', '/localization/relocalize')],
    )

    return LaunchDescription([
        DeclareLaunchArgument('globalmap_directory', default_value='',
                              description='Directory with the 3 prior PCD maps'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('publish_tf', default_value='true',
                              description='broadcast map->odom TF directly; '
                                           'false in auto mode where small_gicp '
                                           'alone owns the TF'),
        DeclareLaunchArgument('teaser_enabled', default_value='true'),
        OpaqueFunction(function=validate_and_configure),
        node,
    ])
