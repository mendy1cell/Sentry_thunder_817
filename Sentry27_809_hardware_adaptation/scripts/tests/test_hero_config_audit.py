"""HERO configuration audit: active configs must use normalized localization
topics and carry no legacy Odin paths, absolute asset paths, or hardcoded
sensor IPs. Inactive legacy configs are recorded and must not silently enter
the active set."""

from __future__ import annotations

import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
ACTIVE_CONFIGS = (
    REPO / "planning" / "hero2025_nav_bringup" / "config" / "nav2_params.yaml",
    REPO / "planning" / "dog_map" / "config" / "cfg.yaml",
)
INACTIVE_LEGACY = (
    "perception/hero_lidar_scan/config/params.yaml",
    "perception/lidar_merge/config/cfg.yaml",
)
FORBIDDEN_PATTERNS = (
    "/odin1/",
    "odometry_highfreq",
    "/home/",
    "/root/",
    "192.168.",
)
REQUIRED_NORMALIZED = {
    ACTIVE_CONFIGS[0]: ("/localization/odometry", "/localization/cloud_registered"),
    ACTIVE_CONFIGS[1]: ("/localization/odometry", "/localization/cloud_registered"),
}


class HeroConfigAuditTests(unittest.TestCase):
    def test_active_configs_free_of_legacy_patterns(self) -> None:
        for config in ACTIVE_CONFIGS:
            text = config.read_text()
            for pattern in FORBIDDEN_PATTERNS:
                self.assertNotIn(
                    pattern, text, f"{config.name} contains forbidden '{pattern}'"
                )

    def test_active_configs_use_normalized_topics(self) -> None:
        for config, topics in REQUIRED_NORMALIZED.items():
            text = config.read_text()
            for topic in topics:
                self.assertIn(topic, text, f"{config.name} missing {topic}")

    def test_legacy_configs_remain_out_of_active_set(self) -> None:
        active = {p.relative_to(REPO).as_posix() for p in ACTIVE_CONFIGS}
        for legacy in INACTIVE_LEGACY:
            self.assertNotIn(legacy, active)

    def test_legacy_configs_exist_and_are_recorded(self) -> None:
        for legacy in INACTIVE_LEGACY:
            self.assertTrue((REPO / legacy).is_file(), f"recorded legacy {legacy} missing")

    def test_costmap_frames_are_normalized(self) -> None:
        text = ACTIVE_CONFIGS[0].read_text()
        self.assertIn("global_frame: map", text)
        self.assertNotIn("global_frame: odom", text)

    def test_no_duplicate_lidar_merge_blocks(self) -> None:
        merge_dir = REPO / "perception" / "lidar_merge" / "config"
        files = sorted(p.name for p in merge_dir.glob("cfg*.yaml"))
        self.assertEqual(files, ["cfg.yaml"])

    def test_navigation_output_lands_on_normalized_topic(self) -> None:
        launch = (
            REPO / "planning" / "hero2025_nav_bringup" / "launch" / "navigation_launch.py"
        ).read_text()
        self.assertIn("/control/nav_cmd_vel", launch)
        self.assertNotIn("cmd_vel_nav2_result", launch)


if __name__ == "__main__":
    unittest.main()
