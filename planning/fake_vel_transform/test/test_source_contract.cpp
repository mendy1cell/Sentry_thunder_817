// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

namespace {

std::string read_text(const std::filesystem::path &path) {
  std::ifstream input(path);
  return {std::istreambuf_iterator<char>(input),
          std::istreambuf_iterator<char>()};
}

std::size_t occurrences(const std::string &text, const std::string &needle) {
  std::size_t count = 0U;
  std::size_t position = 0U;
  while ((position = text.find(needle, position)) != std::string::npos) {
    ++count;
    position += needle.size();
  }
  return count;
}

TEST(SourceContract, PreservesProvenanceAndForbidsOwnershipConflicts) {
  // Given: all package source text, provenance, and the Todo 4 control
  // contract.
  const std::filesystem::path package(FAKE_VEL_PACKAGE_SOURCE_PATH);
  std::string production;
  for (const auto &root : {package / "include", package / "src"}) {
    if (!std::filesystem::exists(root)) {
      continue;
    }
    for (const auto &entry :
         std::filesystem::recursive_directory_iterator(root)) {
      if (entry.is_regular_file()) {
        production += read_text(entry.path());
      }
    }
  }
  const auto source = read_text(package / "SOURCE.md");
  const auto cmake = read_text(package / "CMakeLists.txt");
  const auto manifest = read_text(package / "package.xml");
  const auto public_node = read_text(
      package / "include" / "fake_vel_transform" / "fake_vel_transform.hpp");
  const auto launch =
      read_text(package / "launch" / "fake_vel_transform.launch.py");
  const auto control = read_text(FAKE_VEL_CONTROL_CONTRACT_PATH);

  // When/Then: the immutable source identity and sole-owner contracts are
  // exact.
  EXPECT_NE(source.find("f7997ba6f686869810d1fec0e13cf92ede226f88"),
            std::string::npos);
  EXPECT_NE(
      source.find(
          "8ac977958f17714c7a425fab3d2f02450a4e0d851e1a5728387932283092c73f"),
      std::string::npos);
  EXPECT_NE(control.find("chassis_command_publishers: [fake_vel_transform]"),
            std::string::npos);
  EXPECT_NE(control.find("chassis_command_subscribers: [hardware_bridge]"),
            std::string::npos);
  EXPECT_NE(control.find("mcu_writers: [hardware_bridge]"), std::string::npos);
  EXPECT_EQ(occurrences(production, "create_publisher<"), 1U);
  EXPECT_NE(production.find("kInputTopic[] = \"/control/nav_cmd_vel\""),
            std::string::npos);
  EXPECT_NE(production.find("kOutputTopic[] = \"/control/chassis_cmd_vel\""),
            std::string::npos);
  EXPECT_EQ(production.find("declare_parameter<std::string>(\"input_topic"),
            std::string::npos);
  EXPECT_EQ(production.find("declare_parameter<std::string>(\"output_topic"),
            std::string::npos);
  EXPECT_NE(production.find("SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK"),
            std::string::npos);
  EXPECT_NE(production.find("address.sun_path[0] = '\\0'"), std::string::npos);
  EXPECT_EQ(production.find("/tmp/fake_vel_transform"), std::string::npos);
  EXPECT_EQ(production.find("flock("), std::string::npos);
  EXPECT_EQ(production.find("lock_path"), std::string::npos);
  EXPECT_EQ(public_node.find("TestLockName"), std::string::npos);
  EXPECT_EQ(public_node.find("TestHooks"), std::string::npos);
  EXPECT_EQ(public_node.find("test_lock"), std::string::npos);
  EXPECT_EQ(production.find("acquire_for_test"), std::string::npos);
  EXPECT_EQ(cmake.find("sentry_hardware_bridge"), std::string::npos);
  EXPECT_EQ(manifest.find("sentry_hardware_bridge"), std::string::npos);
  EXPECT_NE(
      launch.find("IfCondition(NotEqualsSubstitution(mode, \"disabled\"))"),
      std::string::npos);
  EXPECT_NE(launch.find("\"use_sim_time\": False"), std::string::npos);

  for (const auto forbidden :
       {"TransformBroadcaster", "tf2_ros", "sentry_hardware_bridge_transport",
        "/dev/", "base_link_fake", "base_footprint_fake", "serial::",
        "open_posix_serial", "direct_mcu", "Rose", "rose_planner"}) {
    EXPECT_EQ(production.find(forbidden), std::string::npos) << forbidden;
  }
}

TEST(SourceContract, RecordsExactImportHashesAndTask22Scope) {
  // Given: the package-local structured provenance manifest.
  const std::filesystem::path package(FAKE_VEL_PACKAGE_SOURCE_PATH);
  const auto imports =
      YAML::LoadFile((package / "SOURCE_IMPORTS.json").string());
  const std::map<std::string, std::string> expected{
      {"CMakeLists.txt",
       "a52cba293f0a5bd2d9c6b08a54e67123be84a3cc9b94a611ebddd30b556f0cac"},
      {"package.xml",
       "4754fd95c0e14cb43da5fe032a6a9f47b491db47a3d694780d46cc76fdd90910"},
      {"include/fake_vel_transform/fake_vel_transform.hpp",
       "7acb32993b2005d125e7385d8ff71bde57ea94f0bb2e40946768d146dbe67ec3"},
      {"src/fake_vel_transform.cpp",
       "8ac977958f17714c7a425fab3d2f02450a4e0d851e1a5728387932283092c73f"},
      {"launch/fake_vel_transform.launch.py",
       "9c49daf9784033629314a5ca4f48db4ed629e242d2a08a37f44b9bca52923fe4"},
      {"README.md",
       "0929ab855d6f12b8bd60b949cf2cfe8a8fb9c03a0088153187a5e5e567cbf6e0"},
  };

  // When: each import record is parsed as structured data.
  std::size_t task22_entries = 0U;
  std::map<std::string, std::string> actual;
  for (const auto &entry : imports["imports"]) {
    const auto path = entry["path"].as<std::string>();
    actual.emplace(path, entry["sha256"].as<std::string>());
    if (entry["task22_manifest_entry"].as<bool>()) {
      ++task22_entries;
      EXPECT_EQ(path, "src/fake_vel_transform.cpp");
    }
  }

  // Then: all six hashes are exact and only the legacy source is Task22-pinned.
  EXPECT_EQ(imports["authoritative_commit"].as<std::string>(),
            "f7997ba6f686869810d1fec0e13cf92ede226f88");
  EXPECT_EQ(actual, expected);
  EXPECT_EQ(task22_entries, 1U);
}

} // namespace
