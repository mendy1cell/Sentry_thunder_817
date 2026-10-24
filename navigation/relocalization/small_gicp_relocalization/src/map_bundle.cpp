// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#include "small_gicp_relocalization/map_bundle.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>

namespace small_gicp_relocalization
{

namespace fs = std::filesystem;

namespace
{

constexpr std::array<char, 4> kMagic{{'S', 'C', 'D', 'B'}};
constexpr std::size_t kHeaderBytes = 4 + 5 * sizeof(std::uint32_t);

static_assert(sizeof(float) == 4, "descriptors.bin stores 32 bit floats");

[[noreturn]] void fail(const std::string & message)
{
  throw std::runtime_error("map bundle: " + message);
}

bool isLittleEndian()
{
  const std::uint32_t one = 1;
  unsigned char byte = 0;
  std::memcpy(&byte, &one, 1);
  return byte == 1;
}

std::string formatDouble(double v)
{
  std::ostringstream os;
  os << std::setprecision(std::numeric_limits<double>::max_digits10) << v;
  return os.str();
}

double parseDouble(const std::string & key, const std::string & text)
{
  errno = 0;
  char * end = nullptr;
  const double v = std::strtod(text.c_str(), &end);
  if (text.empty() || end == text.c_str() || *end != '\0' || errno == ERANGE ||
    !std::isfinite(v))
  {
    fail("'" + key + "' is not a finite number: '" + text + "'");
  }
  return v;
}

long long parseInt(const std::string & key, const std::string & text)
{
  errno = 0;
  char * end = nullptr;
  const long long v = std::strtoll(text.c_str(), &end, 10);
  if (text.empty() || end == text.c_str() || *end != '\0' || errno == ERANGE) {
    fail("'" + key + "' is not an integer: '" + text + "'");
  }
  return v;
}

std::string trim(const std::string & s)
{
  const auto b = s.find_first_not_of(" \t\r\n");
  if (b == std::string::npos) {
    return "";
  }
  const auto e = s.find_last_not_of(" \t\r\n");
  return s.substr(b, e - b + 1);
}

std::map<std::string, std::string> readYaml(const fs::path & path)
{
  std::ifstream in(path);
  if (!in) {
    fail("cannot open " + path.string());
  }
  std::map<std::string, std::string> kv;
  std::string line;
  int line_no = 0;
  while (std::getline(in, line)) {
    ++line_no;
    const std::string t = trim(line);
    if (t.empty() || t[0] == '#') {
      continue;
    }
    const auto colon = t.find(':');
    if (colon == std::string::npos) {
      fail("bundle.yaml line " + std::to_string(line_no) + ": expected 'key: value'");
    }
    const std::string key = trim(t.substr(0, colon));
    const std::string value = trim(t.substr(colon + 1));
    if (key.empty() || value.empty()) {
      fail("bundle.yaml line " + std::to_string(line_no) + ": empty key or value");
    }
    if (!kv.emplace(key, value).second) {
      fail("bundle.yaml: duplicate key '" + key + "'");
    }
  }
  return kv;
}

}  // namespace

Eigen::Vector2d augmentOffset(int index, double distance)
{
  static const std::array<std::array<int, 2>, kMaxAugmentCount> kPattern{{
    {{0, 0}}, {{1, 0}}, {{-1, 0}}, {{0, 1}}, {{0, -1}}, {{1, 1}}, {{-1, -1}}, {{1, -1}},
    {{-1, 1}}}};
  if (index < 0 || index >= kMaxAugmentCount) {
    throw std::invalid_argument("augment index out of range");
  }
  const auto & p = kPattern[static_cast<std::size_t>(index)];
  return Eigen::Vector2d(p[0] * distance, p[1] * distance);
}

void validateMapBundle(const MapBundle & b)
{
  try {
    validateScanContextParams(b.params);
  } catch (const std::invalid_argument & e) {
    fail(e.what());
  }
  if (!std::isfinite(b.ground_z) || !std::isfinite(b.sensor_height)) {
    fail("ground_z / sensor_height must be finite");
  }
  if (!std::isfinite(b.augment_offset) || b.augment_offset < 0.0) {
    fail("augment_offset must be finite and >= 0");
  }
  if (b.augment_count < 1 || b.augment_count > kMaxAugmentCount) {
    fail("augment_count must be in [1, " + std::to_string(kMaxAugmentCount) + "]");
  }
  if (b.keyframes.empty()) {
    fail("bundle has no keyframes");
  }
  std::set<int> ids;
  for (const auto & kf : b.keyframes) {
    if (kf.id < 0) {
      fail("keyframe id must be >= 0");
    }
    if (!ids.insert(kf.id).second) {
      fail("duplicate keyframe id " + std::to_string(kf.id));
    }
    if (!kf.xy.allFinite()) {
      fail("keyframe " + std::to_string(kf.id) + " has a non-finite position");
    }
    if (static_cast<int>(kf.descriptors.size()) != b.augment_count) {
      fail("keyframe " + std::to_string(kf.id) + " has " + std::to_string(kf.descriptors.size()) +
        " descriptors, expected augment_count=" + std::to_string(b.augment_count));
    }
    for (const auto & d : kf.descriptors) {
      if (d.rows() != b.params.num_rings || d.cols() != b.params.num_sectors) {
        fail("keyframe " + std::to_string(kf.id) + " has a descriptor of the wrong size");
      }
      if (!d.allFinite() || (d.array() < 0.0F).any()) {
        fail("keyframe " + std::to_string(kf.id) + " has non-finite or negative descriptor values");
      }
    }
  }
}

void saveMapBundle(const MapBundle & bundle, const std::string & dir)
{
  validateMapBundle(bundle);
  if (!isLittleEndian()) {
    fail("descriptors.bin is little-endian, this host is not");
  }
  const fs::path root(dir);
  std::error_code ec;
  fs::create_directories(root, ec);
  if (ec) {
    fail("cannot create directory " + root.string() + ": " + ec.message());
  }

  {
    std::ofstream out(root / kBundleYamlName, std::ios::trunc);
    if (!out) {
      fail("cannot write " + (root / kBundleYamlName).string());
    }
    const ScanContextParams & p = bundle.params;
    out << "# Scan Context map bundle, see small_gicp_relocalization README\n"
        << "version: " << kMapBundleVersion << "\n"
        << "num_rings: " << p.num_rings << "\n"
        << "num_sectors: " << p.num_sectors << "\n"
        << "max_radius: " << formatDouble(p.max_radius) << "\n"
        << "min_height: " << formatDouble(p.min_height) << "\n"
        << "max_height: " << formatDouble(p.max_height) << "\n"
        << "search_ratio: " << formatDouble(p.search_ratio) << "\n"
        << "ring_blur: " << formatDouble(p.ring_blur) << "\n"
        << "ground_z: " << formatDouble(bundle.ground_z) << "\n"
        << "sensor_height: " << formatDouble(bundle.sensor_height) << "\n"
        << "keyframe_count: " << bundle.keyframes.size() << "\n"
        << "augment_count: " << bundle.augment_count << "\n"
        << "augment_offset: " << formatDouble(bundle.augment_offset) << "\n";
    out.flush();
    if (!out) {
      fail("write error on " + (root / kBundleYamlName).string());
    }
  }

  {
    std::ofstream out(root / kKeyframesName, std::ios::trunc);
    if (!out) {
      fail("cannot write " + (root / kKeyframesName).string());
    }
    out << "# id x y z (map frame; z = ground height)\n";
    for (const auto & kf : bundle.keyframes) {
      out << kf.id << " " << formatDouble(kf.xy.x()) << " " << formatDouble(kf.xy.y()) << " " <<
        formatDouble(bundle.ground_z) << "\n";
    }
    out.flush();
    if (!out) {
      fail("write error on " + (root / kKeyframesName).string());
    }
  }

  {
    std::ofstream out(root / kDescriptorsName, std::ios::binary | std::ios::trunc);
    if (!out) {
      fail("cannot write " + (root / kDescriptorsName).string());
    }
    out.write(kMagic.data(), static_cast<std::streamsize>(kMagic.size()));
    const std::array<std::uint32_t, 5> header{{
      static_cast<std::uint32_t>(kMapBundleVersion),
      static_cast<std::uint32_t>(bundle.params.num_rings),
      static_cast<std::uint32_t>(bundle.params.num_sectors),
      static_cast<std::uint32_t>(bundle.keyframes.size()),
      static_cast<std::uint32_t>(bundle.augment_count)}};
    out.write(reinterpret_cast<const char *>(header.data()), sizeof(header));
    for (const auto & kf : bundle.keyframes) {
      for (const auto & d : kf.descriptors) {
        // Descriptor is a dense column-major MatrixXf.
        out.write(
          reinterpret_cast<const char *>(d.data()),
          static_cast<std::streamsize>(d.size() * sizeof(float)));
      }
    }
    out.flush();
    if (!out) {
      fail("write error on " + (root / kDescriptorsName).string());
    }
  }

  if (!bundle.map_pcd_path.empty()) {
    const fs::path target = root / kMapPcdName;
    const fs::path source(bundle.map_pcd_path);
    if (!fs::exists(source)) {
      fail("map_pcd_path does not exist: " + source.string());
    }
    if (!fs::exists(target) || !fs::equivalent(source, target)) {
      fs::copy_file(source, target, fs::copy_options::overwrite_existing, ec);
      if (ec) {
        fail("cannot copy map.pcd: " + ec.message());
      }
    }
  }
}

MapBundle loadMapBundle(const std::string & dir)
{
  const fs::path root(dir);
  if (!fs::is_directory(root)) {
    fail("not a directory: " + root.string());
  }
  for (const char * name : {kBundleYamlName, kKeyframesName, kDescriptorsName, kMapPcdName}) {
    if (!fs::is_regular_file(root / name)) {
      fail("missing file " + (root / name).string());
    }
  }
  if (!isLittleEndian()) {
    fail("descriptors.bin is little-endian, this host is not");
  }

  auto kv = readYaml(root / kBundleYamlName);
  auto take = [&kv](const std::string & key) {
      const auto it = kv.find(key);
      if (it == kv.end()) {
        fail("bundle.yaml: missing key '" + key + "'");
      }
      std::string value = it->second;
      kv.erase(it);
      return value;
    };

  const long long version = parseInt("version", take("version"));
  if (version != kMapBundleVersion) {
    fail("unsupported version " + std::to_string(version) + " (expected " +
      std::to_string(kMapBundleVersion) + ")");
  }
  MapBundle b;
  const long long rings = parseInt("num_rings", take("num_rings"));
  const long long sectors = parseInt("num_sectors", take("num_sectors"));
  if (rings < 1 || rings > 1024 || sectors < 2 || sectors > 4096) {
    fail("bundle.yaml: num_rings / num_sectors out of range");
  }
  b.params.num_rings = static_cast<int>(rings);
  b.params.num_sectors = static_cast<int>(sectors);
  b.params.max_radius = parseDouble("max_radius", take("max_radius"));
  b.params.min_height = parseDouble("min_height", take("min_height"));
  b.params.max_height = parseDouble("max_height", take("max_height"));
  b.params.search_ratio = parseDouble("search_ratio", take("search_ratio"));
  b.params.ring_blur = parseDouble("ring_blur", take("ring_blur"));
  b.ground_z = parseDouble("ground_z", take("ground_z"));
  b.sensor_height = parseDouble("sensor_height", take("sensor_height"));
  const long long keyframe_count = parseInt("keyframe_count", take("keyframe_count"));
  const long long augment_count = parseInt("augment_count", take("augment_count"));
  b.augment_offset = parseDouble("augment_offset", take("augment_offset"));
  if (!kv.empty()) {
    fail("bundle.yaml: unknown key '" + kv.begin()->first + "'");
  }
  if (keyframe_count < 1 || keyframe_count > 10000000) {
    fail("bundle.yaml: keyframe_count out of range");
  }
  if (augment_count < 1 || augment_count > kMaxAugmentCount) {
    fail("bundle.yaml: augment_count out of range");
  }
  b.augment_count = static_cast<int>(augment_count);

  // keyframes.txt
  std::vector<Keyframe> keyframes;
  {
    std::ifstream in(root / kKeyframesName);
    if (!in) {
      fail("cannot open " + (root / kKeyframesName).string());
    }
    std::string line;
    int line_no = 0;
    while (std::getline(in, line)) {
      ++line_no;
      const std::string t = trim(line);
      if (t.empty() || t[0] == '#') {
        continue;
      }
      std::istringstream ls(t);
      std::vector<std::string> tokens;
      std::string token;
      while (ls >> token) {
        tokens.push_back(token);
      }
      if (tokens.size() != 3U && tokens.size() != 4U) {
        fail("keyframes.txt line " + std::to_string(line_no) + ": expected 'id x y [z]'");
      }
      Keyframe kf;
      const long long id = parseInt("keyframe id", tokens[0]);
      if (id < 0 || id > std::numeric_limits<int>::max()) {
        fail("keyframes.txt line " + std::to_string(line_no) + ": bad id");
      }
      kf.id = static_cast<int>(id);
      kf.xy.x() = parseDouble("keyframe x", tokens[1]);
      kf.xy.y() = parseDouble("keyframe y", tokens[2]);
      if (tokens.size() == 4U) {
        parseDouble("keyframe z", tokens[3]);
      }
      keyframes.push_back(std::move(kf));
    }
  }
  if (static_cast<long long>(keyframes.size()) != keyframe_count) {
    fail("keyframes.txt has " + std::to_string(keyframes.size()) +
      " keyframes, bundle.yaml says " + std::to_string(keyframe_count));
  }

  // descriptors.bin
  {
    const fs::path path = root / kDescriptorsName;
    const std::uintmax_t size = fs::file_size(path);
    const std::uintmax_t floats = static_cast<std::uintmax_t>(rings) *
      static_cast<std::uintmax_t>(sectors) * static_cast<std::uintmax_t>(keyframe_count) *
      static_cast<std::uintmax_t>(augment_count);
    const std::uintmax_t expected = kHeaderBytes + floats * sizeof(float);
    if (size < kHeaderBytes) {
      fail("descriptors.bin is truncated (header)");
    }
    std::ifstream in(path, std::ios::binary);
    if (!in) {
      fail("cannot open " + path.string());
    }
    std::array<char, 4> magic{};
    in.read(magic.data(), static_cast<std::streamsize>(magic.size()));
    std::array<std::uint32_t, 5> header{};
    in.read(reinterpret_cast<char *>(header.data()), sizeof(header));
    if (!in || magic != kMagic) {
      fail("descriptors.bin has a bad magic number");
    }
    if (header[0] != static_cast<std::uint32_t>(kMapBundleVersion)) {
      fail("descriptors.bin version " + std::to_string(header[0]) + " is not supported");
    }
    if (header[1] != rings || header[2] != sectors || header[3] != keyframe_count ||
      header[4] != augment_count)
    {
      fail("descriptors.bin header disagrees with bundle.yaml");
    }
    if (size != expected) {
      fail("descriptors.bin has " + std::to_string(size) + " bytes, expected " +
        std::to_string(expected));
    }
    for (auto & kf : keyframes) {
      kf.descriptors.reserve(static_cast<std::size_t>(augment_count));
      for (long long a = 0; a < augment_count; ++a) {
        Descriptor d(b.params.num_rings, b.params.num_sectors);
        in.read(
          reinterpret_cast<char *>(d.data()),
          static_cast<std::streamsize>(d.size() * sizeof(float)));
        if (!in) {
          fail("descriptors.bin read error");
        }
        kf.descriptors.push_back(std::move(d));
      }
    }
  }

  b.keyframes = std::move(keyframes);
  b.map_pcd_path = (root / kMapPcdName).string();
  validateMapBundle(b);
  return b;
}

}  // namespace small_gicp_relocalization
