// Copyright 2025 Lihan Chen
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

#ifndef FAKE_VEL_TRANSFORM__FAKE_VEL_TRANSFORM_HPP_
#define FAKE_VEL_TRANSFORM__FAKE_VEL_TRANSFORM_HPP_

#include <memory>

#include <rclcpp/rclcpp.hpp>

namespace fake_vel_transform {

class FakeVelTransformNode : public rclcpp::Node {
public:
  explicit FakeVelTransformNode(
      const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
  ~FakeVelTransformNode() override;

private:
  class Impl;
  void initialize();
  std::unique_ptr<Impl> impl_;
};

} // namespace fake_vel_transform

#endif
