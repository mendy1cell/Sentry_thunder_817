// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#include <unistd.h>

#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <random>
#include <sstream>
#include <string>

#include <gtest/gtest.h>

#include "small_gicp_relocalization/map_bundle.hpp"

namespace small_gicp_relocalization
{
namespace
{

namespace fs = std::filesystem;

// Unique temp directory removed on destruction.
class TempDir
{
public:
  TempDir()
  {
    static std::atomic<int> counter{0};
    path_ = fs::temp_directory_path() /
      ("map_bundle_test_" + std::to_string(::getpid()) + "_" +
      std::to_string(counter++));
    fs::remove_all(path_);
    fs::create_directories(path_);
  }
  ~TempDir()
  {
    std::error_code ec;
    fs::remove_all(path_, ec);
  }
  TempDir(const TempDir &) = delete;
  TempDir & operator=(const TempDir &) = delete;
  const fs::path & path() const {return path_;}

private:
  fs::path path_;
};

std::string readAll(const fs::path & p)
{
  std::ifstream in(p, std::ios::binary);
  return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
}

void writeAll(const fs::path & p, const std::string & content)
{
  std::ofstream out(p, std::ios::binary | std::ios::trunc);
  out << content;
}

void replaceInFile(const fs::path & p, const std::string & from, const std::string & to)
{
  std::string content = readAll(p);
  const auto pos = content.find(from);
  ASSERT_NE(pos, std::string::npos) << from;
  content.replace(pos, from.size(), to);
  writeAll(p, content);
}

// Replaces the whole "key: ..." line by `replacement` (empty removes it).
void replaceYamlLine(const fs::path & p, const std::string & key, const std::string & replacement)
{
  std::istringstream in(readAll(p));
  std::string out;
  std::string line;
  bool found = false;
  while (std::getline(in, line)) {
    if (line.rfind(key + ":", 0) == 0) {
      found = true;
      if (!replacement.empty()) {
        out += replacement + "\n";
      }
    } else {
      out += line + "\n";
    }
  }
  ASSERT_TRUE(found) << key;
  writeAll(p, out);
}

MapBundle makeBundle(const fs::path & map_pcd)
{
  MapBundle b;
  b.params.num_rings = 6;
  b.params.num_sectors = 12;
  b.params.max_radius = 33.3333333333333;
  b.params.min_height = 0.17;
  b.params.max_height = 2.9;
  b.params.search_ratio = 0.125;
  b.params.ring_blur = 0.3;
  b.ground_z = -0.6612345678901234;
  b.sensor_height = 0.66;
  b.augment_count = 3;
  b.augment_offset = 2.0;
  std::mt19937 rng(42);
  std::uniform_real_distribution<float> val(0.0F, 3.0F);
  std::bernoulli_distribution occupied(0.4);
  for (int i = 0; i < 5; ++i) {
    Keyframe kf;
    kf.id = 10 + 3 * i;
    kf.xy = Eigen::Vector2d(1.0 / 3.0 + i, -2.0 * std::sqrt(2.0) * i);
    for (int a = 0; a < b.augment_count; ++a) {
      Descriptor d = Descriptor::Zero(b.params.num_rings, b.params.num_sectors);
      for (Eigen::Index k = 0; k < d.size(); ++k) {
        if (occupied(rng)) {
          d.data()[k] = val(rng);
        }
      }
      kf.descriptors.push_back(d);
    }
    b.keyframes.push_back(kf);
  }
  b.map_pcd_path = map_pcd.string();
  return b;
}

class MapBundleTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    map_pcd_ = src_.path() / "source_map.pcd";
    writeAll(map_pcd_, "# fake pcd\n");
    bundle_ = makeBundle(map_pcd_);
    dir_ = out_.path() / "bundle";
    saveMapBundle(bundle_, dir_.string());
  }

  void expectLoadFails(const std::string & substring)
  {
    try {
      loadMapBundle(dir_.string());
      FAIL() << "expected a runtime_error containing '" << substring << "'";
    } catch (const std::runtime_error & e) {
      EXPECT_NE(std::string(e.what()).find(substring), std::string::npos) << e.what();
    }
  }

  TempDir src_;
  TempDir out_;
  fs::path map_pcd_;
  fs::path dir_;
  MapBundle bundle_;
};

TEST_F(MapBundleTest, RoundTripIsExact)
{
  const MapBundle loaded = loadMapBundle(dir_.string());
  EXPECT_EQ(loaded.params.num_rings, bundle_.params.num_rings);
  EXPECT_EQ(loaded.params.num_sectors, bundle_.params.num_sectors);
  EXPECT_EQ(loaded.params.max_radius, bundle_.params.max_radius);
  EXPECT_EQ(loaded.params.min_height, bundle_.params.min_height);
  EXPECT_EQ(loaded.params.max_height, bundle_.params.max_height);
  EXPECT_EQ(loaded.params.search_ratio, bundle_.params.search_ratio);
  EXPECT_EQ(loaded.params.ring_blur, bundle_.params.ring_blur);
  EXPECT_EQ(loaded.ground_z, bundle_.ground_z);
  EXPECT_EQ(loaded.sensor_height, bundle_.sensor_height);
  EXPECT_EQ(loaded.augment_count, bundle_.augment_count);
  EXPECT_EQ(loaded.augment_offset, bundle_.augment_offset);
  ASSERT_EQ(loaded.keyframes.size(), bundle_.keyframes.size());
  for (std::size_t i = 0; i < loaded.keyframes.size(); ++i) {
    EXPECT_EQ(loaded.keyframes[i].id, bundle_.keyframes[i].id);
    EXPECT_EQ(loaded.keyframes[i].xy.x(), bundle_.keyframes[i].xy.x());
    EXPECT_EQ(loaded.keyframes[i].xy.y(), bundle_.keyframes[i].xy.y());
    ASSERT_EQ(loaded.keyframes[i].descriptors.size(), bundle_.keyframes[i].descriptors.size());
    for (std::size_t a = 0; a < loaded.keyframes[i].descriptors.size(); ++a) {
      EXPECT_TRUE(loaded.keyframes[i].descriptors[a] == bundle_.keyframes[i].descriptors[a]);
    }
  }
  EXPECT_EQ(fs::path(loaded.map_pcd_path), dir_ / kMapPcdName);
  EXPECT_EQ(readAll(loaded.map_pcd_path), "# fake pcd\n");
}

TEST_F(MapBundleTest, SaveIsIdempotentAndKeepsMapInPlace)
{
  MapBundle again = loadMapBundle(dir_.string());
  // map_pcd_path already points at <dir>/map.pcd: saving must not fail.
  EXPECT_NO_THROW(saveMapBundle(again, dir_.string()));
  EXPECT_EQ(readAll(dir_ / kMapPcdName), "# fake pcd\n");
}

TEST_F(MapBundleTest, KeyframesTxtAcceptsThreeOrFourColumns)
{
  writeAll(dir_ / kKeyframesName,
    "# comment\n10 0.5 1.5\n\n13 2 3 -0.66\n16 4 5\n19 6 7\n22 8 9 0\n");
  const MapBundle loaded = loadMapBundle(dir_.string());
  ASSERT_EQ(loaded.keyframes.size(), 5U);
  EXPECT_EQ(loaded.keyframes[0].xy, Eigen::Vector2d(0.5, 1.5));
  EXPECT_EQ(loaded.keyframes[1].id, 13);
}

TEST_F(MapBundleTest, MissingFilesAreRejected)
{
  for (const char * name : {kBundleYamlName, kKeyframesName, kDescriptorsName, kMapPcdName}) {
    const fs::path file = dir_ / name;
    const std::string content = readAll(file);
    fs::remove(file);
    expectLoadFails(name);
    writeAll(file, content);
  }
  EXPECT_NO_THROW(loadMapBundle(dir_.string()));
  EXPECT_THROW(loadMapBundle((out_.path() / "nope").string()), std::runtime_error);
}

TEST_F(MapBundleTest, VersionMismatchIsRejected)
{
  replaceInFile(dir_ / kBundleYamlName, "version: 1", "version: 2");
  expectLoadFails("unsupported version 2");
}

TEST_F(MapBundleTest, BinaryHeaderProblemsAreRejected)
{
  const std::string good = readAll(dir_ / kDescriptorsName);

  std::string bad = good;
  bad[0] = 'X';
  writeAll(dir_ / kDescriptorsName, bad);
  expectLoadFails("magic");

  bad = good;
  const std::uint32_t version = 7;
  std::memcpy(&bad[4], &version, sizeof(version));
  writeAll(dir_ / kDescriptorsName, bad);
  expectLoadFails("version");

  bad = good;
  const std::uint32_t rings = 7;
  std::memcpy(&bad[8], &rings, sizeof(rings));
  writeAll(dir_ / kDescriptorsName, bad);
  expectLoadFails("disagrees");

  writeAll(dir_ / kDescriptorsName, good.substr(0, 10));
  expectLoadFails("truncated");
}

TEST_F(MapBundleTest, WrongBinarySizeIsRejected)
{
  const std::string good = readAll(dir_ / kDescriptorsName);
  writeAll(dir_ / kDescriptorsName, good.substr(0, good.size() - 4));
  expectLoadFails("bytes, expected");
  writeAll(dir_ / kDescriptorsName, good + std::string(4, '\0'));
  expectLoadFails("bytes, expected");
}

TEST_F(MapBundleTest, NonFiniteAndNegativeDescriptorValuesAreRejected)
{
  std::string data = readAll(dir_ / kDescriptorsName);
  const std::size_t offset = 24 + 5 * sizeof(float);
  const float nan_value = std::nanf("");
  std::string bad = data;
  std::memcpy(&bad[offset], &nan_value, sizeof(float));
  writeAll(dir_ / kDescriptorsName, bad);
  expectLoadFails("non-finite or negative");

  const float negative = -1.0F;
  bad = data;
  std::memcpy(&bad[offset], &negative, sizeof(float));
  writeAll(dir_ / kDescriptorsName, bad);
  expectLoadFails("non-finite or negative");
}

TEST_F(MapBundleTest, YamlProblemsAreRejected)
{
  const std::string yaml = readAll(dir_ / kBundleYamlName);

  writeAll(dir_ / kBundleYamlName, yaml + "surprise: 1\n");
  expectLoadFails("unknown key 'surprise'");

  writeAll(dir_ / kBundleYamlName, yaml + "ground_z: 1.0\n");
  expectLoadFails("duplicate key 'ground_z'");

  writeAll(dir_ / kBundleYamlName, yaml);
  replaceYamlLine(dir_ / kBundleYamlName, "sensor_height", "");
  expectLoadFails("missing key 'sensor_height'");

  writeAll(dir_ / kBundleYamlName, yaml);
  replaceYamlLine(dir_ / kBundleYamlName, "ground_z", "ground_z: nan");
  expectLoadFails("ground_z");

  writeAll(dir_ / kBundleYamlName, yaml);
  replaceInFile(dir_ / kBundleYamlName, "keyframe_count: 5", "keyframe_count: five");
  expectLoadFails("keyframe_count");

  writeAll(dir_ / kBundleYamlName, yaml);
  replaceInFile(dir_ / kBundleYamlName, "keyframe_count: 5", "keyframe_count: 6");
  expectLoadFails("keyframes.txt has 5 keyframes");

  writeAll(dir_ / kBundleYamlName, yaml);
  replaceInFile(dir_ / kBundleYamlName, "augment_count: 3", "augment_count: 0");
  expectLoadFails("augment_count");

  writeAll(dir_ / kBundleYamlName, yaml);
  replaceYamlLine(dir_ / kBundleYamlName, "max_height", "max_height: 0.1");
  expectLoadFails("max_height");

  writeAll(dir_ / kBundleYamlName, "not a yaml line\n");
  expectLoadFails("expected 'key: value'");

  writeAll(dir_ / kBundleYamlName, yaml);
  EXPECT_NO_THROW(loadMapBundle(dir_.string()));
}

TEST_F(MapBundleTest, KeyframeFileProblemsAreRejected)
{
  const std::string good = readAll(dir_ / kKeyframesName);

  writeAll(dir_ / kKeyframesName, "10 0 0 0\n13 1\n16 2 2 0\n19 3 3 0\n22 4 4 0\n");
  expectLoadFails("expected 'id x y [z]'");

  writeAll(dir_ / kKeyframesName, "10 0 0 0\n13 1 1 0\n16 inf 2 0\n19 3 3 0\n22 4 4 0\n");
  expectLoadFails("finite");

  writeAll(dir_ / kKeyframesName, "10 0 0 0\n10 1 1 0\n16 2 2 0\n19 3 3 0\n22 4 4 0\n");
  expectLoadFails("duplicate keyframe id 10");

  writeAll(dir_ / kKeyframesName, "10 0 0 0\n13 1 1 0\n16 2 2 0\n19 3 3 0\n");
  expectLoadFails("keyframes.txt has 4 keyframes");

  writeAll(dir_ / kKeyframesName, good);
  EXPECT_NO_THROW(loadMapBundle(dir_.string()));
}

TEST_F(MapBundleTest, SaveRejectsInconsistentBundles)
{
  TempDir other;
  MapBundle b = bundle_;
  b.keyframes.clear();
  EXPECT_THROW(saveMapBundle(b, (other.path() / "a").string()), std::runtime_error);

  b = bundle_;
  b.keyframes[2].descriptors.pop_back();
  EXPECT_THROW(saveMapBundle(b, (other.path() / "b").string()), std::runtime_error);

  b = bundle_;
  b.keyframes[1].descriptors[0] = Descriptor::Zero(3, 3);
  EXPECT_THROW(saveMapBundle(b, (other.path() / "c").string()), std::runtime_error);

  b = bundle_;
  b.keyframes[0].descriptors[1](0, 0) = std::nanf("");
  EXPECT_THROW(saveMapBundle(b, (other.path() / "d").string()), std::runtime_error);

  b = bundle_;
  b.keyframes[3].id = b.keyframes[0].id;
  EXPECT_THROW(saveMapBundle(b, (other.path() / "e").string()), std::runtime_error);

  b = bundle_;
  b.ground_z = std::nan("");
  EXPECT_THROW(saveMapBundle(b, (other.path() / "f").string()), std::runtime_error);

  b = bundle_;
  b.map_pcd_path = (other.path() / "does_not_exist.pcd").string();
  EXPECT_THROW(saveMapBundle(b, (other.path() / "g").string()), std::runtime_error);
}

TEST(MapBundleOffsets, PatternAndRange)
{
  EXPECT_EQ(augmentOffset(0, 2.0), Eigen::Vector2d(0.0, 0.0));
  EXPECT_EQ(augmentOffset(1, 2.0), Eigen::Vector2d(2.0, 0.0));
  EXPECT_EQ(augmentOffset(2, 2.0), Eigen::Vector2d(-2.0, 0.0));
  EXPECT_EQ(augmentOffset(3, 2.0), Eigen::Vector2d(0.0, 2.0));
  EXPECT_EQ(augmentOffset(4, 2.0), Eigen::Vector2d(0.0, -2.0));
  EXPECT_THROW(augmentOffset(-1, 1.0), std::invalid_argument);
  EXPECT_THROW(augmentOffset(kMaxAugmentCount, 1.0), std::invalid_argument);
}

}  // namespace
}  // namespace small_gicp_relocalization
