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

#ifndef PB_NAV2_PLUGINS__BT_NODES__COSTMAP_CONVERSION_HPP_
#define PB_NAV2_PLUGINS__BT_NODES__COSTMAP_CONVERSION_HPP_

#include "nav2_msgs/msg/costmap.hpp"
#include "pb_nav2_plugins/bt_nodes/goal_snap_logic.hpp"

namespace pb_nav2_plugins
{

/// nav2_msgs/Costmap (data uint8 0..255, row-major, metadata) -> CostGrid.
inline CostGrid costmapMsgToGrid(const nav2_msgs::msg::Costmap & msg)
{
  CostGrid grid;
  grid.origin_x = msg.metadata.origin.position.x;
  grid.origin_y = msg.metadata.origin.position.y;
  grid.resolution = msg.metadata.resolution;
  grid.size_x = msg.metadata.size_x;
  grid.size_y = msg.metadata.size_y;
  grid.data = msg.data;
  return grid;
}

}  // namespace pb_nav2_plugins

#endif  // PB_NAV2_PLUGINS__BT_NODES__COSTMAP_CONVERSION_HPP_
