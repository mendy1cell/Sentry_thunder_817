// Copyright 2026 Jinbo Liu
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Structural check of the nav BT XMLs: every node ID must be registered (stock
// nav2 plugin libs + this package's libs) and the XML must be well formed.
// Nodes are NOT instantiated, so no ROS graph is needed.

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <unordered_map>

#include "ament_index_cpp/get_package_prefix.hpp"
#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/xml_parsing.h"

namespace
{

std::string readFile(const std::string & path)
{
  std::ifstream f(path);
  std::stringstream ss;
  ss << f.rdbuf();
  return ss.str();
}

std::unordered_map<std::string, BT::NodeType> nodeTypes(const BT::BehaviorTreeFactory & f)
{
  std::unordered_map<std::string, BT::NodeType> out;
  for (const auto & [id, m] : f.manifests()) {
    out[id] = m.type;
  }
  return out;
}

BT::BehaviorTreeFactory makeFactory()
{
  BT::BehaviorTreeFactory factory;
  const std::string nav2_lib = ament_index_cpp::get_package_prefix("nav2_behavior_tree") + "/lib";
  for (const auto & e : std::filesystem::directory_iterator(nav2_lib)) {
    const std::string name = e.path().filename().string();
    if (
      name.rfind("libnav2_", 0) == 0 && (name.find("_bt_node.so") != std::string::npos ||
                                         name == "libnav2_path_expiring_timer_condition.so")) {
      try {
        factory.registerFromPlugin(e.path().string());
      } catch (const std::exception & ex) {
        std::cerr << "skip " << name << ": " << ex.what() << std::endl;
      }
    }
  }
  for (const char * lib :
       {PB_BT_LIB_STUCK, PB_BT_LIB_PATH_VALID, PB_BT_LIB_SNAP, PB_BT_LIB_TRAJ_GOOD}) {
    factory.registerFromPlugin(lib);
  }
  return factory;
}

TEST(BtTreeLoads, NavigateToPoseTreeVerifies)
{
  auto factory = makeFactory();
  const std::string xml = readFile(PB_BT_XML_DIR "/navigate_to_pose_w_replanning_and_recovery.xml");
  ASSERT_FALSE(xml.empty());
  EXPECT_NO_THROW(BT::VerifyXML(xml, nodeTypes(factory)));
  EXPECT_NO_THROW(factory.registerBehaviorTreeFromText(xml));
}

TEST(BtTreeLoads, NavigateThroughPosesTreeVerifies)
{
  auto factory = makeFactory();
  const std::string xml =
    readFile(PB_BT_XML_DIR "/navigate_through_poses_w_replanning_and_recovery.xml");
  ASSERT_FALSE(xml.empty());
  EXPECT_NO_THROW(BT::VerifyXML(xml, nodeTypes(factory)));
}

TEST(BtTreeLoads, NewNodesRegisteredWithExpectedPorts)
{
  auto factory = makeFactory();
  const auto & m = factory.manifests();
  ASSERT_TRUE(m.count("IsPathValidDebounced"));
  ASSERT_TRUE(m.count("SnapGoalOnce"));
  EXPECT_TRUE(m.at("IsPathValidDebounced").ports.count("consecutive_failures"));
  EXPECT_TRUE(m.at("SnapGoalOnce").ports.count("enabled"));
  EXPECT_TRUE(m.at("SnapGoalOnce").ports.count("costmap_service"));
  EXPECT_TRUE(m.at("SnapGoalOnce").ports.count("service_timeout"));
  ASSERT_TRUE(m.count("IsTrajectoryStillGood"));
  for (const char * port :
       {"global_path", "check_horizon", "max_age", "min_remaining", "lethal_cost", "enabled"}) {
    EXPECT_TRUE(m.at("IsTrajectoryStillGood").ports.count(port)) << port;
  }
}

}  // namespace
