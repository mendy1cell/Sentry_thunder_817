"""Navigation run visualisation: bag -> RunData -> self-contained HTML report.

Layers (only ``extract`` needs ROS 2):
  model       pure dataclasses + derived metrics + log-line parsing
  map_layers  pure pgm/yaml occupancy map and PCD top-down loaders
  charts      pure SVG chart builders (scales, decimation, panels)
  render      pure RunData -> HTML string
  extract     rosbag2 -> RunData (imports rosbag2_py/rclpy lazily)
"""

from __future__ import annotations

__version__ = "1.0.0"
