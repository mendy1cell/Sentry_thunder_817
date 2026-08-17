"""Contract tests for the Small Point LIO extraction."""

from __future__ import annotations

import json
import shutil
import tempfile
import unittest
from pathlib import Path

from scripts.validate_small_point_lio_imports import (
    IMPORT_ROOT,
    errors,
    load_manifest,
)


class SmallPointLioExtractionBasicsTests(unittest.TestCase):
    def test_portable_validation_passes(self) -> None:
        manifest = load_manifest()
        self.assertEqual(errors(manifest), [])

    def test_math_sources_unchanged(self) -> None:
        manifest = load_manifest()
        adaptation = set(manifest.get("adaptation", {}))
        for name in (
            "src/lm/estimator.cpp",
            "src/lm/estimator.h",
            "src/lm/eskf.h",
            "src/lm/small_point_lio.hpp",
            "src/lm/small_oct_vox.hpp",
            "src/lm/small_ivox.h",
            "src/lm/so3_math.h",
            "src/lm/common.hpp",
        ):
            self.assertNotIn(name, adaptation)
            self.assertIn(name, {e["path"] for e in manifest["files"]})

    def test_no_rose_scope_or_forbidden_deps(self) -> None:
        source = "\n".join(
            p.read_text(errors="ignore")
            for p in (IMPORT_ROOT / "src").rglob("*")
            if p.is_file()
        ) + (IMPORT_ROOT / "CMakeLists.txt").read_text() + (
            IMPORT_ROOT / "package.xml"
        ).read_text()
        for token in ("small_gicp", "OsqpEigen", "osqp", "opencv2", "cv::"):
            self.assertNotIn(token, source)

    def test_pcd_output_is_runtime_directory(self) -> None:
        header = (IMPORT_ROOT / "src" / "param_deliver.h.in").read_text()
        self.assertIn("SENTRY27_LIO_OUTPUT_DIR", header)
        self.assertNotIn("@CMAKE_CURRENT_SOURCE_DIR@", header)
        core = (IMPORT_ROOT / "src" / "lm" / "small_point_lio.cpp").read_text()
        self.assertNotIn("CMAKE_CURRENT_SOURCE_DIR", core)

    def test_launch_has_no_identity_static_tf(self) -> None:
        launch = (IMPORT_ROOT / "launch" / "mid360_lm.launch.py").read_text()
        self.assertNotIn("static_transform_publisher", launch)


class SmallPointLioMutationTests(unittest.TestCase):
    def setUp(self) -> None:
        self._temporary = tempfile.TemporaryDirectory()
        self.mirror = Path(self._temporary.name) / "small_point_lio"
        shutil.copytree(IMPORT_ROOT, self.mirror)

    def tearDown(self) -> None:
        self._temporary.cleanup()

    def _errors(self, mutate) -> list[str]:
        mutate(self.mirror)
        manifest = json.loads((self.mirror / "import_manifest.json").read_text())
        return errors(manifest, self.mirror)

    def test_math_digest_mutation_rejected(self) -> None:
        problems = self._errors(
            lambda root: (root / "src" / "lm" / "eskf.h").write_text(
                (root / "src" / "lm" / "eskf.h").read_text() + "\n"
            )
        )
        self.assertTrue(any("digest mismatch" in p for p in problems))

    def test_rose_planner_injection_rejected(self) -> None:
        problems = self._errors(
            lambda root: (root / "src" / "planner").mkdir()
            or (root / "src" / "planner" / "planner.cpp").write_text("x")
        )
        self.assertTrue(
            any(
                "forbidden Rose-scope file" in p or "not in manifest" in p
                for p in problems
            )
        )

    def test_forbidden_dependency_injection_rejected(self) -> None:
        problems = self._errors(
            lambda root: (root / "src" / "lm" / "extra.cpp").write_text(
                "#include <small_gicp/points/point_cloud.hpp>\n"
            )
        )
        self.assertTrue(
            any("forbidden token" in p or "not in manifest" in p for p in problems)
        )

    def test_adaptation_of_math_rejected(self) -> None:
        def mutate(root: Path) -> None:
            manifest = json.loads((root / "import_manifest.json").read_text())
            manifest["adaptation"]["src/lm/estimator.cpp"] = "0" * 64
            (root / "import_manifest.json").write_text(json.dumps(manifest))

        problems = self._errors(mutate)
        self.assertTrue(any("adaptation digest mismatch" in p for p in problems))


if __name__ == "__main__":
    unittest.main()
