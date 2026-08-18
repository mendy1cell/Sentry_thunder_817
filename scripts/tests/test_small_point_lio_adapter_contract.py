"""Contract tests for the Small Point LIO normalized backend adaptation."""

from __future__ import annotations

import json
import unittest
from pathlib import Path

from scripts.validate_small_point_lio_imports import IMPORT_ROOT, errors, load_manifest

SUPER = IMPORT_ROOT
CORE = SUPER / "src" / "lm" / "small_point_lio.cpp"
HERO_CONFIG = SUPER / "config" / "hero_normalized.yaml"
HERO_LAUNCH = SUPER / "launch" / "hero_small_point_lio.launch.py"
MATH_FILES = (
    "src/lm/eskf.h",
    "src/lm/estimator.cpp",
    "src/lm/estimator.h",
    "src/lm/small_point_lio.hpp",
    "src/lm/small_oct_vox.hpp",
    "src/lm/small_ivox.h",
    "src/lm/so3_math.h",
    "src/lm/common.hpp",
    "src/lm/lidar_adapter/base_lidar.h",
    "src/lm/lidar_adapter/livox_pointcloud2.h",
)


class SmallPointLioNormalizationTests(unittest.TestCase):
    def test_source_uses_world_frame_parameter(self) -> None:
        source = CORE.read_text()
        self.assertIn('config.declare<std::string>("world_frame"', source)
        self.assertIn("odom_msg.header.frame_id = params_.world_frame;", source)
        self.assertIn("tf_msg.header.frame_id = params_.world_frame;", source)
        self.assertIn("msg.header.frame_id = params_.world_frame;", source)

    def test_normalized_services_in_source(self) -> None:
        source = CORE.read_text()
        self.assertIn('"/localization/save_map"', source)
        self.assertIn('"/localization/reset"', source)
        self.assertNotIn('"map_save"', source)

    def test_reset_serializes_on_input_thread_and_mapping_snapshots(self) -> None:
        source = CORE.read_text()
        self.assertIn("InputEvent::Type::Reset", source)
        self.assertIn("input_deque_.push(std::move(event));", source)
        self.assertIn("std::shared_ptr<utils::PCDMapping> pcd_mapping", source)
        self.assertIn("std::mutex pcd_mapping_mutex_", source)
        self.assertIn("time_current_ = -1.0", source)
        self.assertNotIn("std::unique_ptr<utils::PCDMapping> pcd_mapping", source)

    def test_normalized_config_contract(self) -> None:
        config = HERO_CONFIG.read_text()
        for needle in (
            "lidar_topic: /sensors/lidar",
            "imu_topic: /sensors/imu",
            "lidar_type: livox_pointcloud2",
            "lidar_frame: lidar_link",
            "base_frame: base_link",
            "world_frame: map",
            "odometry_topic: /localization/odometry",
            "cloud_topic: /localization/cloud_registered",
            "odometry_depth: 10",
            "cloud_depth: 1",
            "publish_odom_path: false",
            "publish_marker: false",
            "acc_norm: 1.0",
            "extrinsic_T: [-0.011, -0.02329, 0.04412]",
        ):
            self.assertIn(needle, config)

    def test_hero_launch_contract(self) -> None:
        launch = HERO_LAUNCH.read_text()
        self.assertIn("hero_normalized.yaml", launch)
        self.assertIn("EqualsSubstitution(backend, 'enabled')", launch)
        self.assertIn("EqualsSubstitution(backend, 'disabled')", launch)
        self.assertIn("LaunchConfiguration('save_pcd'", launch)
        self.assertIn("'small_point_lio.save_pcd': save_pcd", launch)
        self.assertIn("LaunchConfiguration('lidar_type'", launch)
        self.assertIn("'small_point_lio.lidar_type': lidar_type", launch)
        self.assertNotIn("static_transform_publisher", launch)

    def test_estimator_math_untouched_by_adaptation(self) -> None:
        manifest = load_manifest()
        adaptation = set(manifest.get("adaptation", {}))
        for name in MATH_FILES:
            self.assertNotIn(name, adaptation, f"math file adapted: {name}")

    def test_qos_parameterized_in_source(self) -> None:
        source = CORE.read_text()
        self.assertIn("params_.odometry_depth", source)
        self.assertIn("params_.cloud_depth", source)
        self.assertIn(".reliable()", source)
        self.assertIn(".best_effort()", source)


class SmallPointLioNormalizationMutationTests(unittest.TestCase):
    def setUp(self) -> None:
        import shutil
        import tempfile

        self._temporary = tempfile.TemporaryDirectory()
        self.mirror = Path(self._temporary.name) / "small_point_lio"
        shutil.copytree(SUPER, self.mirror)

    def tearDown(self) -> None:
        self._temporary.cleanup()

    def _errors(self, mutate) -> list[str]:
        mutate(self.mirror)
        manifest = json.loads((self.mirror / "import_manifest.json").read_text())
        return errors(manifest, self.mirror)

    def test_hardcoded_odom_frame_injection_rejected(self) -> None:
        def mutate(root: Path) -> None:
            core = root / "src" / "lm" / "small_point_lio.cpp"
            core.write_text(
                core.read_text().replace(
                    "odom_msg.header.frame_id = params_.world_frame;",
                    'odom_msg.header.frame_id = "odom";',
                )
            )

        problems = self._errors(mutate)
        self.assertTrue(any("adaptation digest mismatch" in p for p in problems))

    def test_math_file_adaptation_rejected(self) -> None:
        def mutate(root: Path) -> None:
            manifest = json.loads((root / "import_manifest.json").read_text())
            manifest.setdefault("adaptation", {})["src/lm/estimator.cpp"] = "0" * 64
            (root / "import_manifest.json").write_text(json.dumps(manifest))

        problems = self._errors(mutate)
        self.assertTrue(any("adaptation digest mismatch" in p for p in problems))


if __name__ == "__main__":
    unittest.main()
