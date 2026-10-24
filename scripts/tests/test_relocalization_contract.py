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
# src/seed_input.cpp is seed handling, not registration math; the relocalization
# redesign (docs/CHANGELOG.md, Phase 0/1) changes how seeds are stored.
MATH_FILES = (
    "src/ground_constraint.cpp",
    "src/prior_map_transform.cpp",
    "include/small_gicp_relocalization/ground_constraint.hpp",
    "include/small_gicp_relocalization/prior_map_transform.hpp",
    "test/test_ground_constraint.cpp",
    "test/test_prior_map_transform.cpp",
)
HERO_CONFIG = PKG / "config" / "hero_normalized.yaml"
HERO_LAUNCH = PKG / "launch" / "hero_small_gicp.launch.py"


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
        # The one exception: self_map:=true (no prior map at all) excludes a prior.
        self.assertIn("DeclareLaunchArgument('self_map', default_value='false'", launch)
        self.assertIn("'self_map.enabled': self_map", launch)
        self.assertIn("self_map:=true builds its own map and excludes a prior map", launch)
        self.assertLess(
            launch.index("if self_map == 'true':"),
            launch.index("prior_map is required for small_gicp relocalization"),
        )

    def test_prior_map_empty_rejected_in_source(self) -> None:
        source = CORE.read_text()
        self.assertIn("prior_pcd_file is empty", source)
        self.assertIn("throw std::invalid_argument", source)
        # ... and a self map excludes any prior map, in the node and its config.
        self.assertIn("self_map.enabled excludes a prior map", source)
        config = HERO_CONFIG.read_text()
        self.assertIn("self_map:\n      enabled: false", config)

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

    def test_smoke_covers_only_none_and_small_gicp(self) -> None:
        smoke = SMOKE_SCRIPT.read_text()
        self.assertIn("none | small_gicp", smoke)
        self.assertIn('run_case("small_gicp"', smoke)
        for removed in ("shinji", "auto", "supervisor"):
            self.assertNotIn(removed, smoke.lower())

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
