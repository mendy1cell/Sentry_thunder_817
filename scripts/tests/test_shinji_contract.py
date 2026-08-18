"""Contract tests for the shinji global localization normalization."""

from __future__ import annotations

import importlib.util
import json
import tempfile
import unittest
from pathlib import Path
from typing import Any
from unittest import mock

from scripts.validate_shinji_imports import IMPORT_ROOT, errors, load_manifest

PKG = IMPORT_ROOT
MATH_FILES = (
    "src/shinji/matching_cost_evaluater.cpp",
    "src/shinji/static_point_extractor.cpp",
    "src/shinji/utility.cpp",
    "include/shinji/matching_cost_evaluater.hpp",
    "include/shinji/static_point_extractor.hpp",
    "include/shinji/voxelset.hpp",
    "include/shinji/utility.hpp",
)
HERO_CONFIG = PKG / "config" / "hero_normalized.json"
HERO_LAUNCH = PKG / "launch" / "hero_shinji.launch.py"


class ShinjiNormalizationTests(unittest.TestCase):
    def test_normalized_config_contract(self) -> None:
        config = json.loads(HERO_CONFIG.read_text())
        ros = config["ros"]
        self.assertEqual(ros["cloud_topic"], "/localization/cloud_registered")
        self.assertEqual(ros["globalmap_frame"], "map")
        self.assertEqual(ros["lidar_odom_frame"], "odom")
        self.assertEqual(ros["lidar_base_frame"], "base_link")
        self.assertTrue(ros["publish_map2odom_tf"])
        self.assertEqual(config["cropbox"]["cloud_frame"], "base_link")
        self.assertNotIn("/share/", json.dumps(config))

    def test_hero_launch_requires_map_directory(self) -> None:
        launch = HERO_LAUNCH.read_text()
        self.assertIn("globalmap_directory is required", launch)
        self.assertIn("missing required maps", launch)
        self.assertIn("OpaqueFunction", launch)

    def test_hero_launch_remaps_service(self) -> None:
        launch = HERO_LAUNCH.read_text()
        self.assertIn("'/shinji/query'", launch)
        self.assertIn("'/localization/relocalize'", launch)

    def test_fail_closed_source_guards(self) -> None:
        server = (PKG / "src" / "shinji" / "globalmap_server.cpp").read_text()
        core = (PKG / "src" / "shinji" / "shinji.cpp").read_text()
        self.assertIn("refusing to start without a prior map", server)
        self.assertIn("refusing to start (check globalmap_directory)", core)

    def test_alignment_math_untouched(self) -> None:
        manifest = load_manifest()
        adaptation = set(manifest.get("adaptation", {}))
        for name in MATH_FILES:
            self.assertNotIn(name, adaptation, f"math file adapted: {name}")

    def test_install_relative_rpath(self) -> None:
        cmake = (PKG / "CMakeLists.txt").read_text()
        self.assertIn('INSTALL_RPATH "$ORIGIN"', cmake)
        self.assertIn("libteaser*.so*", cmake)
        self.assertIn("libpmc.so*", cmake)


class ShinjiMutationTests(unittest.TestCase):
    def test_math_adaptation_rejected(self) -> None:
        manifest = json.loads((PKG / "import_manifest.json").read_text())
        manifest.setdefault("adaptation", {})[
            "src/shinji/matching_cost_evaluater.cpp"] = "0" * 64
        problems = errors(manifest)
        self.assertTrue(
            any("adaptation digest mismatch" in p for p in problems)
        )

    def test_stray_artifact_rejected(self) -> None:
        import shutil
        import tempfile

        with tempfile.TemporaryDirectory() as temporary:
            mirror = Path(temporary) / "shinji"
            shutil.copytree(
                PKG, mirror,
                ignore=shutil.ignore_patterns(
                    "SOURCE.md", "build", "teaserpp"),
            )
            (mirror / "log").mkdir()
            (mirror / "log" / "stray.txt").write_text("x")
            manifest = json.loads((mirror / "import_manifest.json").read_text())
            problems = errors(manifest, mirror)
            self.assertTrue(any("not in manifest" in p for p in problems))


class _FakeLaunchConfiguration:
    """Minimal stand-in for launch.substitutions.LaunchConfiguration.

    Mirrors the real ``perform`` contract: read the named value from
    ``context.launch_configurations``, falling back to the default. The launch
    file only ever calls ``LaunchConfiguration('globalmap_directory')`` /
    ``LaunchConfiguration('publish_tf')`` and their ``.perform(context)``, so
    this keeps the test independent of the ROS ``launch`` package (the suite
    runs under ``PYTHONPATH=.``, which drops the ROS site-packages path).
    """

    def __init__(self, name, default=None):
        self._name = name
        self._default = default

    def perform(self, context):
        if self._name in context.launch_configurations:
            return context.launch_configurations[self._name]
        if self._default is not None:
            return self._default
        raise KeyError(f"launch configuration {self._name!r} is not set")


class _FakeContext:
    def __init__(self, **configs):
        self.launch_configurations = dict(configs)


class ShinjiPublishTfCoercionTests(unittest.TestCase):
    """Render the hero launch and assert publish_map2odom_tf coercion.

    modes_launch.py passes ``publish_tf`` as a PythonExpression producing the
    Python literals ``'True'``/``'False'`` (capital T/F), so a case-sensitive
    ``publish_tf == 'true'`` comparison silently coerces relocalization:=shinji
    to ``false``. These tests drive the real ``validate_and_configure`` body
    (json.loads + coercion + missing-key raise) with a monkeypatched
    ``get_package_share_directory`` and assert on the generated runtime config
    FILE content, not on absence of exceptions.
    """

    @staticmethod
    def _load_launch_module():
        import sys
        import types

        def fake_module(name, **attrs):
            module = types.ModuleType(name)
            module.__dict__.update(attrs)
            return module

        fake_launch = fake_module("launch", LaunchDescription=object)
        fake_actions = fake_module(
            "launch.actions", DeclareLaunchArgument=object,
            OpaqueFunction=object)
        fake_substitutions = fake_module(
            "launch.substitutions", LaunchConfiguration=_FakeLaunchConfiguration)
        fake_launch_ros = fake_module("launch_ros")
        fake_ros_actions = fake_module("launch_ros.actions", Node=object)
        fake_ament = fake_module("ament_index_python")
        fake_ament_packages = fake_module(
            "ament_index_python.packages",
            get_package_share_directory=lambda _pkg: None)
        fake_ament.__dict__["packages"] = fake_ament_packages
        fake_launch_ros.__dict__["actions"] = fake_ros_actions
        stubs = {
            "launch": fake_launch,
            "launch.actions": fake_actions,
            "launch.substitutions": fake_substitutions,
            "launch_ros": fake_launch_ros,
            "launch_ros.actions": fake_ros_actions,
            "ament_index_python": fake_ament,
            "ament_index_python.packages": fake_ament_packages,
        }
        with mock.patch.dict(sys.modules, stubs):
            spec = importlib.util.spec_from_file_location(
                "hero_shinji_launch", str(HERO_LAUNCH))
            assert spec is not None and spec.loader is not None
            module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)
        return module

    def _render(self, publish_tf: str, *, pkg_dir: str | Path = PKG,
                expect_error: type[BaseException] | None = None) -> dict[str, Any] | None:
        module = self._load_launch_module()
        with tempfile.TemporaryDirectory(prefix="shinji_t2_map_") as map_dir:
            for name in ("globalmap_origin.pcd", "globalmap_filtered.pcd",
                         "globalmap_features.pcd"):
                Path(map_dir, name).write_text("")
            context = _FakeContext(globalmap_directory=map_dir,
                                    publish_tf=publish_tf,
                                    teaser_enabled="true")
            with mock.patch.object(module, "get_package_share_directory",
                                   return_value=str(pkg_dir)):
                if expect_error is not None:
                    with self.assertRaises(expect_error):
                        module.validate_and_configure(context)
                    return None
                module.validate_and_configure(context)
                return json.loads(Path(module.RUNTIME_CONFIG).read_text())

    def test_shinji_mode_coerces_publish_tf_true(self) -> None:
        # relocalization:=shinji -> modes_launch emits 'True'
        runtime = self._render("True")
        assert runtime is not None
        self.assertIs(runtime["ros"]["publish_map2odom_tf"], True)

    def test_auto_mode_coerces_publish_tf_false(self) -> None:
        # relocalization:=auto -> modes_launch emits 'False'
        runtime = self._render("False")
        assert runtime is not None
        self.assertIs(runtime["ros"]["publish_map2odom_tf"], False)

    def test_publish_tf_normalization_is_deterministic(self) -> None:
        for truthy in ("True", "true", "TRUE", "1"):
            runtime = self._render(truthy)
            assert runtime is not None
            self.assertIs(
                runtime["ros"]["publish_map2odom_tf"], True, truthy)
        for falsy in ("False", "false", "FALSE", "0", "yes", ""):
            runtime = self._render(falsy)
            assert runtime is not None
            self.assertIs(
                runtime["ros"]["publish_map2odom_tf"], False, falsy)

    def test_missing_template_key_raises(self) -> None:
        # stale_state guard: a template without the key must fail loudly,
        # never silently no-op the coercion back to the template default.
        with tempfile.TemporaryDirectory(prefix="shinji_t2_missing_") as pkg_dir:
            config_dir = Path(pkg_dir) / "config"
            config_dir.mkdir()
            template = json.loads(HERO_CONFIG.read_text())
            del template["ros"]["publish_map2odom_tf"]
            (config_dir / "hero_normalized.json").write_text(
                json.dumps(template))
            self._render("true", pkg_dir=pkg_dir, expect_error=RuntimeError)


if __name__ == "__main__":
    unittest.main()
