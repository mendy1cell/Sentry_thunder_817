"""Contract tests for the small_gicp_relocalization normalization."""

from __future__ import annotations

import json
import unittest
from pathlib import Path

from scripts.validate_relocalization_imports import IMPORT_ROOT, errors, load_manifest
from scripts.ws_paths import repo_root

PKG = IMPORT_ROOT
SMOKE_SCRIPT = repo_root() / "scripts" / "smoke_relocalization.py"
CORE = PKG / "src" / "small_gicp_relocalization.cpp"
MATH_FILES = (
    "src/ground_constraint.cpp",
    "src/prior_map_transform.cpp",
    "src/seed_input.cpp",
    "include/small_gicp_relocalization/ground_constraint.hpp",
    "include/small_gicp_relocalization/prior_map_transform.hpp",
    "test/test_ground_constraint.cpp",
    "test/test_prior_map_transform.cpp",
)
HERO_CONFIG = PKG / "config" / "hero_normalized.yaml"
HERO_LAUNCH = PKG / "launch" / "hero_small_gicp.launch.py"
SUPERVISOR = (
    PKG.parent / "relocalization_supervisor" / "src" / "relocalization_supervisor.cpp"
)


class SmallGicpNormalizationTests(unittest.TestCase):
    def test_normalized_config_contract(self) -> None:
        config = HERO_CONFIG.read_text()
        for needle in (
            "input_cloud_topic: /localization/cloud_registered",
            "map_frame: map",
            "odom_frame: odom",
            "robot_base_frame: base_link",
            "seed_topic: /localization/map_to_odom_seed",
            "min_registration_inliers: 100",
            "constrain_to_ground: true",
        ):
            self.assertIn(needle, config)

    def test_hero_launch_fail_closed_without_prior(self) -> None:
        launch = HERO_LAUNCH.read_text()
        self.assertIn("prior_map is required", launch)
        self.assertIn("OpaqueFunction", launch)
        self.assertIn("RuntimeError", launch)
        self.assertIn("hero_normalized.yaml", launch)

    def test_prior_map_empty_rejected_in_source(self) -> None:
        source = CORE.read_text()
        self.assertIn("prior_pcd_file is empty", source)
        self.assertIn("throw std::invalid_argument", source)

    def test_registration_math_untouched(self) -> None:
        manifest = load_manifest()
        adaptation = set(manifest.get("adaptation", {}))
        for name in MATH_FILES:
            self.assertNotIn(name, adaptation, f"math file adapted: {name}")

    def test_cloud_subscription_qos_accepts_best_effort(self) -> None:
        source = CORE.read_text()
        self.assertIn("rclcpp::SensorDataQoS()", source)
        self.assertNotIn("input_cloud_topic_, 10,", source)

    def test_seed_gated_skip_reports_rejection(self) -> None:
        source = CORE.read_text()
        self.assertIn("Skipping GICP until an initial seed is available", source)
        self.assertIn("publish_status(false);", source)

    def test_supervisor_queries_shinji_before_publishing_seed(self) -> None:
        source = SUPERVISOR.read_text()
        self.assertIn('"/localization/relocalize"', source)
        self.assertIn("latest_result_.has_value()", source)
        self.assertIn("seed_pub_->publish(*latest_result_)", source)
        self.assertNotIn('"/shinji/query"', source)

    def test_auto_smoke_uses_production_teaser_features(self) -> None:
        smoke = SMOKE_SCRIPT.read_text()
        self.assertIn("shinji_fpfh_fixture", smoke)
        self.assertNotIn("shinji_teaser_enabled:=false", smoke)

    def test_auto_smoke_arms_all_ordered_topic_observers(self) -> None:
        smoke = SMOKE_SCRIPT.read_text()
        self.assertIn("def await_topics_in_order", smoke)
        self.assertIn("/localization/map_to_odom_seed", smoke)
        self.assertIn("rclpy.create_node", smoke)
        self.assertIn("query.call_async(Empty.Request())", smoke)
        self.assertIn("SMOKE_RELOCALIZATION_ROS_ENV", smoke)

    def test_no_fetchcontent_network_build(self) -> None:
        cmake = (PKG / "CMakeLists.txt").read_text()
        self.assertNotIn("fetchcontent_declare", cmake)
        self.assertNotIn("fetchcontent_makeavailable", cmake)
        self.assertNotIn("GIT_REPOSITORY", cmake)
        self.assertIn("thirdparty/small_gicp", cmake)


class SmallGicpMutationTests(unittest.TestCase):
    def test_math_adaptation_rejected(self) -> None:
        manifest = json.loads((PKG / "import_manifest.json").read_text())
        manifest.setdefault("adaptation", {})["src/ground_constraint.cpp"] = "0" * 64
        problems = errors(manifest)
        self.assertTrue(
            any("adaptation digest mismatch" in p for p in problems)
        )


if __name__ == "__main__":
    unittest.main()
