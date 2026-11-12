// Copyright 2022 Chen Jun
//
// ROS-free replacements for the auto_aim_interfaces message types used by the
// ported armor_tracker, plus the angles-package helpers the tracker relies on.
//
// Sources (semantic parity):
//   - auto_aim_interfaces/msg/Armor.msg / Armors.msg
//     (rm_vision_ws/src/rm_auto_aim/auto_aim_interfaces/msg/)
//   - angles/angles.h shortest_angular_distance / normalize_angle
//
// The rm_vision Armor message fields consumed by tracker.cpp are: number
// (string id), type ("small"/"large"), pose (position + orientation) and
// distance_to_image_center. Pose lives in the ODOM frame after the
// camera->odom transform (see tracker_manager/armor_solver.hpp); the armor
// orientation x-axis is the armor NORMAL (PnP 3D points define x=forward,
// y=up, z=right — orientationToYaw() relies on exactly this convention).

#pragma once

#include <cmath>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "time/time.hpp"

#include "common/math.hpp"

namespace rm_auto_aim
{

// angles-package parity: normalize to (-pi, pi].
inline double normalize_angle(double angle)
{
  return common::normalizeAnglePi(angle);
}

// angles-package parity: shortest signed rotation from `from` to `to`.
inline double shortest_angular_distance(double from, double to)
{
  return normalize_angle(to - from);
}

// auto_aim_interfaces/msg/Armor parity (odom frame pose).
struct Armor
{
  std::string number;                            // "guard","1".."5","outpost","base","base_big"
  std::string type;                              // "small" / "large"
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};
  double distance_to_image_center{0.0};
};

// auto_aim_interfaces/msg/Armors parity (one detection frame, odom frame).
struct Armors
{
  timetool::Timestamp timestamp{};
  std::vector<Armor> armors;
};

}  // namespace rm_auto_aim
