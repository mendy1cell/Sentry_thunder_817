"""Contract tests for the Super-LIO normalized backend adaptation."""

from __future__ import annotations

import ast
import json
import re
import unittest
from pathlib import Path

from scripts.validate_lio_imports import IMPORT_ROOT, load_manifest

REPO = Path(__file__).resolve().parents[2]
SUPER_LIO = IMPORT_ROOT / "super_lio"
NORMALIZED_TOPICS = ("/sensors/lidar", "/sensors/imu")
OUTPUT_REMAPS = {
    "/lio/odom": "/localization/odometry",
    "/lio/cloud_world": "/localization/cloud_registered",
}
MATH_FILES = (
    "src/lio/super_lio.cpp",
    "src/lio/super_lio_reloc.cpp",
    "src/lio/ESKF.cpp",
    "src/lio/params.cpp",
    "include/lio/super_lio.h",
    "include/lio/super_lio_reloc.h",
    "include/lio/ESKF.h",
    "include/lio/params.h",
    "include/common/ds.h",
    "include/common/timer.h",
)


class SuperLioLaunchContractTests(unittest.TestCase):
    def test_launch_remaps_normalized_outputs(self) -> None:
        source = (SUPER_LIO / "launch" / "hero_super_lio.launch.py").read_text()
        for upstream, normalized in OUTPUT_REMAPS.items():
            self.assertIn(upstream, source)
            self.assertIn(normalized, source)

    def test_normalized_config_frames_and_tf(self) -> None:
        config = (SUPER_LIO / "config" / "hero_normalized.yaml").read_text()
        self.assertIn('lio.ros.world_frame: "map"', config)
        self.assertIn('lio.ros.imu_frame: "base_link"', config)
        self.assertIn("lio.ros.publish_tf: true", config)
        self.assertIn('lio.ros.lidar_topic: "/sensors/lidar"', config)
        self.assertIn('lio.ros.imu_topic: "/sensors/imu"', config)

    def test_backend_flag_gates_node(self) -> None:
        launch = (SUPER_LIO / "launch" / "hero_super_lio.launch.py").read_text()
        tree = ast.parse(launch)
        conditions = []
        for node in ast.walk(tree):
            if isinstance(node, ast.Call) and isinstance(node.func, ast.Name):
                if node.func.id == "IfCondition":
                    conditions.append(ast.unparse(node))
        self.assertTrue(any("enabled" in c for c in conditions))
        self.assertTrue(any("disabled" in c for c in conditions))

    def test_cloud_publisher_qos_matches_contract(self) -> None:
        wrapper = (SUPER_LIO / "src" / "ros" / "ROSWrapper.cpp").read_text()
        self.assertIn('"/lio/cloud_world", rclcpp::QoS(1).best_effort()', wrapper)
        self.assertNotIn('"/lio/cloud_world", 10)', wrapper)

    def test_services_exist_in_source(self) -> None:
        wrapper = (SUPER_LIO / "src" / "ros" / "ROSWrapper.cpp").read_text()
        self.assertIn("/localization/save_map", wrapper)
        self.assertIn("/localization/reset", wrapper)

    def test_livox_absent_fails_closed(self) -> None:
        wrapper = (SUPER_LIO / "src" / "ros" / "ROSWrapper.cpp").read_text()
        self.assertIn("livox input path not compiled", wrapper)
        self.assertIn("#ifdef SENTRY_LIVOX_DRIVER", wrapper)
        cmake = (SUPER_LIO / "CMakeLists.txt").read_text()
        self.assertIn("option(SENTRY_LIVOX_DRIVER", cmake)


class SuperLioMathUntouchedTests(unittest.TestCase):
    def test_estimator_math_files_match_import_manifest(self) -> None:
        manifest = load_manifest()
        original = {entry["path"]: entry["sha256"] for entry in manifest["files"]}
        adaptation = set(manifest.get("adaptation", {}))
        for name in MATH_FILES:
            qualified = f"super_lio/{name}"
            self.assertNotIn(qualified, adaptation, f"math file adapted: {qualified}")
            self.assertIn(qualified, original)
            digest = __import__("hashlib").sha256(
                (IMPORT_ROOT / qualified).read_bytes()
            ).hexdigest()
            self.assertEqual(digest, original[qualified], qualified)


class SuperLioManifestMutationTests(unittest.TestCase):
    def _manifest_with_adapted(self, extra_adapted: str) -> dict:
        manifest = json.loads(
            (IMPORT_ROOT / "import_manifest.json").read_text()
        )
        manifest["adaptation"][extra_adapted] = "0" * 64
        return manifest

    def test_math_file_cannot_be_adapted(self) -> None:
        from scripts.validate_lio_imports import errors

        manifest = self._manifest_with_adapted("super_lio/src/lio/ESKF.cpp")
        problems = errors(manifest)
        self.assertTrue(
            any("ESKF.cpp" in p and "mismatch" in p for p in problems)
        )

    def test_adaptation_digest_mutation_rejected(self) -> None:
        from scripts.validate_lio_imports import errors

        manifest = json.loads(
            (IMPORT_ROOT / "import_manifest.json").read_text()
        )
        first = next(iter(manifest["adaptation"]))
        manifest["adaptation"][first] = "0" * 64
        problems = errors(manifest)
        self.assertTrue(any("adaptation digest mismatch" in p for p in problems))


if __name__ == "__main__":
    unittest.main()
