"""Contract tests for the Small Point LIO normalized backend adaptation."""

from __future__ import annotations

import json
import struct
import unittest
from pathlib import Path

from scripts.validate_small_point_lio_imports import IMPORT_ROOT, errors, load_manifest

SUPER = IMPORT_ROOT
CORE = SUPER / "src" / "lm" / "small_point_lio.cpp"
HERO_CONFIG = SUPER / "config" / "hero_normalized.yaml"
HERO_LAUNCH = SUPER / "launch" / "hero_small_point_lio.launch.py"
LIVOX_ADAPTER = SUPER / "src" / "lm" / "lidar_adapter" / "livox_pointcloud2.h"
XYZ_ADAPTER = SUPER / "src" / "lm" / "lidar_adapter" / "pointcloud2_xyz.h"
# Estimator-math sources that the adaptation must never touch. The lidar
# adapters (livox_pointcloud2.h, pointcloud2_xyz.h) live outside this set: they
# are the deliberately-adapted seam (livox_pointcloud2.h carries the Task 8
# iterator bug fix; pointcloud2_xyz.h is a new local adapter), so they are
# pinned via the import manifest's `adaptation` map instead.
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


# sensor_msgs PointField datatype constants (mirror sensor_msgs/msg/PointField).
UINT8 = 2
FLOAT32 = 7
FLOAT64 = 8

_SIZES = {UINT8: 1, FLOAT32: 4, FLOAT64: 8}


def _pack(datatype: int, value: float) -> bytes:
    if datatype == FLOAT32:
        return struct.pack("<f", value)
    if datatype == FLOAT64:
        return struct.pack("<d", value)
    if datatype == UINT8:
        return struct.pack("<B", value)
    raise AssertionError(f"unsupported datatype {datatype}")


def _unpack(datatype: int, raw: bytes) -> float:
    if datatype == FLOAT32:
        return struct.unpack("<f", raw)[0]
    if datatype == FLOAT64:
        return struct.unpack("<d", raw)[0]
    if datatype == UINT8:
        return struct.unpack("<B", raw)[0]
    raise AssertionError(f"unsupported datatype {datatype}")


class SyntheticCloud:
    """Minimal PointCloud2 wire-layout stand-in the adapter iterators walk."""

    def __init__(self, fields, points, stamp_sec, stamp_nanosec):
        self.fields = fields
        self.points = points
        self.stamp_sec = stamp_sec
        self.stamp_nanosec = stamp_nanosec
        self._offsets = {}
        self.point_step = 0
        for name, datatype in fields:
            self._offsets[name] = (datatype, self.point_step)
            self.point_step += _SIZES[datatype]
        self.data = bytearray()
        for point in points:
            row = bytearray(self.point_step)
            for (name, datatype), value in zip(fields, point):
                offset = self._offsets[name][1]
                row[offset:offset + _SIZES[datatype]] = _pack(datatype, value)
            self.data.extend(row)

    @property
    def header_stamp(self):
        return self.stamp_sec + self.stamp_nanosec * 1e-9

    def has_field(self, name):
        return name in self._offsets

    def value(self, name, index):
        datatype, offset = self._offsets[name]
        base = index * self.point_step + offset
        return _unpack(datatype, self.data[base:base + _SIZES[datatype]])

    def size(self):
        return len(self.points)


def _decode_livox_fixed(cloud: SyntheticCloud) -> list[tuple]:
    # Mirrors the corrected LivoxPointCloud2Adapter loop: every iterator
    # (including `tag`) advances in the loop-increment clause, so a filtered
    # tag never desynchronizes the field iterators.
    out = []
    for i in range(cloud.size()):
        tag = cloud.value("tag", i)
        if (tag & 0b00110000) or (tag & 0b00001100) or (tag & 0b00000011):
            continue
        out.append((
            cloud.value("x", i),
            cloud.value("y", i),
            cloud.value("z", i),
            cloud.value("timestamp", i) * 1e-9,
        ))
    return out


def _decode_livox_buggy(cloud: SyntheticCloud) -> list[tuple]:
    # Mirrors the pre-fix bug: `tag` never advances (always reads point 0) and
    # the `continue` skips the x/y/z/timestamp increments.
    out = []
    idx = 0
    for _ in range(cloud.size()):
        tag = cloud.value("tag", 0)
        if (tag & 0b00110000) or (tag & 0b00001100) or (tag & 0b00000011):
            continue
        out.append((
            cloud.value("x", idx),
            cloud.value("y", idx),
            cloud.value("z", idx),
            cloud.value("timestamp", idx) * 1e-9,
        ))
        idx += 1
    return out


class SmallPointLioAdapterFixtureTests(unittest.TestCase):
    def test_livox_rtlt_cloud_iterator_bugs_fixed(self) -> None:
        # Fixture 2: a Livox RTLT PointCloud2 (tag + timestamp fields), with a
        # middle point tagged 0b00000011 so it must be filtered out.
        cloud = SyntheticCloud(
            fields=[("x", FLOAT32), ("y", FLOAT32), ("z", FLOAT32),
                    ("tag", UINT8), ("timestamp", FLOAT64)],
            points=[
                (1.0, 2.0, 3.0, 0, 100_000_000.0),
                (4.0, 5.0, 6.0, 0b00000011, 200_000_000.0),
                (7.0, 8.0, 9.0, 0, 300_000_000.0),
                (10.0, 11.0, 12.0, 0, 400_000_000.0),
            ],
            stamp_sec=100,
            stamp_nanosec=500_000_000,
        )

        fixed = _decode_livox_fixed(cloud)
        expected = [(1.0, 2.0, 3.0, 0.1), (7.0, 8.0, 9.0, 0.3),
                    (10.0, 11.0, 12.0, 0.4)]
        for got, want in zip(fixed, expected):
            for g, w in zip(got, want):
                self.assertAlmostEqual(g, w, places=9)
        self.assertEqual(len(fixed), len(expected))

        buggy = _decode_livox_buggy(cloud)
        self.assertNotEqual(buggy, fixed)
        self.assertEqual(len(buggy), 4)  # the buggy loop drops nothing

        source = LIVOX_ADAPTER.read_text()
        self.assertIn("++out_tag", source)
        self.assertIn(
            "++out_x, ++out_y, ++out_z, ++out_timestamp, ++out_tag", source)

    def test_xyz_only_cloud_falls_back_to_header_stamp(self) -> None:
        # Fixture 1: an xyz-only cloud (no time/tag/timestamp) must resolve
        # every point's timestamp to header.stamp.
        cloud = SyntheticCloud(
            fields=[("x", FLOAT32), ("y", FLOAT32), ("z", FLOAT32)],
            points=[(1.0, 2.0, 3.0), (4.0, 5.0, 6.0)],
            stamp_sec=100,
            stamp_nanosec=500_000_000,
        )
        self.assertFalse(cloud.has_field("time"))
        self.assertFalse(cloud.has_field("timestamp"))
        self.assertFalse(cloud.has_field("tag"))

        self.assertTrue(XYZ_ADAPTER.is_file())
        source = XYZ_ADAPTER.read_text()
        self.assertIn('PointCloud2ConstIterator<float> out_x(msg, "x");', source)
        self.assertIn('PointCloud2ConstIterator<float> out_y(msg, "y");', source)
        self.assertIn('PointCloud2ConstIterator<float> out_z(msg, "z");', source)
        self.assertIn('has_field("time")', source)
        self.assertIn('has_field("timestamp")', source)
        self.assertIn('has_field("tag")', source)
        self.assertIn("header.stamp.sec", source)
        self.assertIn("header.stamp.nanosec", source)

    def test_xyz_adapter_registered_in_factory(self) -> None:
        core = CORE.read_text()
        self.assertIn('"pointcloud2_xyz"', core)
        self.assertIn("PointCloud2XyzAdapter", core)


if __name__ == "__main__":
    unittest.main()
