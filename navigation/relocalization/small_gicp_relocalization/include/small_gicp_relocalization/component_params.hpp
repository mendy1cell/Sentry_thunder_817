// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#ifndef SMALL_GICP_RELOCALIZATION__COMPONENT_PARAMS_HPP_
#define SMALL_GICP_RELOCALIZATION__COMPONENT_PARAMS_HPP_

#include "rclcpp/rclcpp.hpp"
#include "small_gicp_relocalization/global_reloc.hpp"
#include "small_gicp_relocalization/lio_health.hpp"
#include "small_gicp_relocalization/localization_state_machine.hpp"
#include "small_gicp_relocalization/map_odom_estimator.hpp"
#include "small_gicp_relocalization/observability.hpp"
#include "small_gicp_relocalization/self_map.hpp"

namespace small_gicp_relocalization
{

// Each function declares the ROS parameters of one component under its prefix
// (observability., estimator., state_machine., lio_health.) with the defaults
// of the component's params struct, reads them back and validates them.
// Throws std::invalid_argument for non-finite or out-of-range values.
ObservabilityParams declareObservabilityParams(rclcpp::Node & node);
MapOdomEstimatorParams declareEstimatorParams(rclcpp::Node & node);
LocalizationStateMachineParams declareStateMachineParams(rclcpp::Node & node);
LioHealthParams declareLioHealthParams(rclcpp::Node & node);
// `self_map.*` parameters: the mode switch, the SelfMapBuilder parameters and
// the node's use of the map.
struct SelfMapNodeParams
{
  // Self map mode: no prior map, the map frame is the LIO odom frame at the start.
  bool enabled{false};
  // Builder parameters. height_offset / ground_z / sensor_height keep their
  // defaults here; the node sets ground_z to map_ground_z.
  SelfMapParams builder;
  // The registration target and the bundle are rebuilt at most this often [s],
  // and only when the builder changed.
  double refresh_period_s{3.0};
  // Global searches are possible once the installed map has this many keyframes.
  int min_keyframes_for_search{3};
};

// Declares the `self_map.*` parameters and validates them (std::invalid_argument).
SelfMapNodeParams declareSelfMapParams(rclcpp::Node & node);
// Declares the `global_reloc.*` parameters (including the SearchParams top_k,
// distance_threshold and yaw_gate_sigmas) and validates them.
GlobalRelocParams declareGlobalRelocParams(rclcpp::Node & node);

}  // namespace small_gicp_relocalization

#endif  // SMALL_GICP_RELOCALIZATION__COMPONENT_PARAMS_HPP_
