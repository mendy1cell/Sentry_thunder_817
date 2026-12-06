#!/usr/bin/env python3
"""Show the prior map in RViz and turn mouse clicks into waypoint lines for the behaviour tree.

No robot, no lidar and no navigation stack are needed: this only reads the prior PCD and publishes it, in the
`map` frame, as two latched clouds: /pick/map_floor and /pick/map_walls. Every point picked with RViz's "Publish Point" tool (topic
/clicked_point) is printed as

    #1  x= 1.23  y=-4.56
    <ForceSuccess><Nav x="1.23" y="-4.56"/></ForceSuccess>

and the whole list is printed again when you press Ctrl-C.

    python3 scripts/pick_waypoints.py [--map ~/maps/current/prior.pcd]
    rviz2 -d scripts/pick_waypoints.rviz        # second terminal; pick with the "Publish Point" tool

The PCD is the leveled prior map, so its frame is the map frame the navigation goal is sent in: the origin is the
pose of the car when the map was recorded and +x its heading. Click on open floor, at least ~0.8 m from walls.
Read-only with respect to the map files.
"""
from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

MAP_FRAME = "map"
WALL_Z = (0.25, 1.5)   # walls and objects that matter for a car, m above the floor
FLOOR_Z = 0.08         # |z| below this is floor
FLOOR_VOXEL = 0.10     # floor is drawn coarser than walls to keep the cloud light
WALL_VOXEL = 0.05


def load_pcd_xyz(path: Path) -> np.ndarray:
    """x, y, z of a binary PCD with float32 x y z fields (what prepare_map writes)."""
    with path.open("rb") as handle:
        header: dict[str, str] = {}
        while True:
            line = handle.readline().decode("ascii", "replace").strip()
            if not line:
                raise ValueError(f"{path}: truncated PCD header")
            key, _, value = line.partition(" ")
            header[key] = value
            if key == "DATA":
                break
        if header["DATA"] != "binary":
            raise ValueError(f"{path}: only binary PCD is supported, got DATA {header['DATA']}")
        names = header["FIELDS"].split()
        sizes = [int(s) for s in header["SIZE"].split()]
        kinds = header["TYPE"].split()
        kind_map = {"F": "f", "U": "u", "I": "i"}
        dtype = np.dtype([(n, f"{kind_map[k]}{s}") for n, s, k in zip(names, sizes, kinds)])
        count = int(header["POINTS"])
        data = np.frombuffer(handle.read(count * dtype.itemsize), dtype=dtype)
    if not {"x", "y", "z"} <= set(names):
        raise ValueError(f"{path}: needs x y z fields, has {names}")
    points = np.stack([data["x"], data["y"], data["z"]], axis=1).astype(np.float32)
    return points[np.isfinite(points).all(axis=1)]


def voxel_downsample(points: np.ndarray, voxel: float) -> np.ndarray:
    if points.size == 0:
        return points
    keys = np.floor(points[:, :2] / voxel).astype(np.int64)
    _, first = np.unique(keys, axis=0, return_index=True)
    return points[np.sort(first)]


def build_display_clouds(points: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """(floor, walls). Floor is drawn coarser than walls to keep the clouds light."""
    walls = points[(points[:, 2] > WALL_Z[0]) & (points[:, 2] < WALL_Z[1])]
    floor = points[np.abs(points[:, 2]) < FLOOR_Z]
    floor = voxel_downsample(floor, FLOOR_VOXEL)
    walls = voxel_downsample(walls, WALL_VOXEL)
    return floor.astype(np.float32), walls.astype(np.float32)


class WaypointPicker(Node):
    def __init__(self, floor: np.ndarray, walls: np.ndarray, decimals: int) -> None:
        super().__init__("pick_waypoints")
        self._decimals = decimals
        self._picked: list[tuple[float, float]] = []
        latched = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        header = PointStamped().header
        header.frame_id = MAP_FRAME
        header.stamp = self.get_clock().now().to_msg()
        self._floor_pub = self.create_publisher(PointCloud2, "/pick/map_floor", latched)
        self._walls_pub = self.create_publisher(PointCloud2, "/pick/map_walls", latched)
        self._floor_pub.publish(point_cloud2.create_cloud_xyz32(header, floor))
        self._walls_pub.publish(point_cloud2.create_cloud_xyz32(header, walls))
        self.create_subscription(PointStamped, "/clicked_point", self._on_click, 10)
        self.get_logger().info(
            f"published {len(floor)} floor + {len(walls)} wall points on /pick/map_floor and "
            f"/pick/map_walls (frame '{MAP_FRAME}', latched)"
        )

    def _on_click(self, msg: PointStamped) -> None:
        if msg.header.frame_id != MAP_FRAME:
            self.get_logger().warn(
                f"ignored a click in frame '{msg.header.frame_id}': set RViz Fixed Frame to '{MAP_FRAME}'"
            )
            return
        x, y = float(msg.point.x), float(msg.point.y)
        if not (math.isfinite(x) and math.isfinite(y)):
            self.get_logger().warn("ignored a click with a non-finite position")
            return
        self._picked.append((x, y))
        n = len(self._picked)
        fmt = f"{{:.{self._decimals}f}}"
        print(f"#{n}  x={fmt.format(x):>7}  y={fmt.format(y):>7}")
        print(f'<ForceSuccess><Nav x="{fmt.format(x)}" y="{fmt.format(y)}"/></ForceSuccess>', flush=True)

    def summary(self) -> str:
        fmt = f"{{:.{self._decimals}f}}"
        lines = [
            f'<ForceSuccess><Nav x="{fmt.format(x)}" y="{fmt.format(y)}"/></ForceSuccess>'
            for x, y in self._picked
        ]
        return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--map", default="~/maps/current/prior.pcd", help="prior map PCD (default %(default)s)")
    parser.add_argument("--decimals", type=int, default=2, help="digits after the point in the printed coordinates")
    args = parser.parse_args()

    path = Path(args.map).expanduser()
    if not path.is_file():
        print(f"pick_waypoints: map not found: {path}", file=sys.stderr)
        return 2
    try:
        floor, walls = build_display_clouds(load_pcd_xyz(path))
    except (ValueError, KeyError, OSError) as error:
        print(f"pick_waypoints: cannot read {path}: {error}", file=sys.stderr)
        return 2
    if len(floor) + len(walls) == 0:
        print(f"pick_waypoints: no walls or floor found in {path}", file=sys.stderr)
        return 2

    rclpy.init()
    node = WaypointPicker(floor, walls, args.decimals)
    print(f"map: {path}  ({len(floor)} floor + {len(walls)} wall points shown)")
    print("In RViz pick the 'Publish Point' tool and click on open floor. Ctrl-C prints the whole list.\n", flush=True)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        summary = node.summary()
        if summary:
            print("\n===== picked points, in click order =====")
            print(summary)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
