// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#include "small_gicp_relocalization/component_params.hpp"

#include <cmath>
#include <stdexcept>
#include <string>

namespace small_gicp_relocalization
{

namespace
{

double declareDouble(rclcpp::Node & node, const std::string & name, double default_value)
{
  node.declare_parameter(name, default_value);
  return node.get_parameter(name).as_double();
}

int declareInt(rclcpp::Node & node, const std::string & name, int default_value)
{
  node.declare_parameter(name, default_value);
  return static_cast<int>(node.get_parameter(name).as_int());
}

void requirePositive(const std::string & name, double value)
{
  if (!std::isfinite(value) || value <= 0.0) {
    throw std::invalid_argument("parameter " + name + " must be finite and > 0");
  }
}

void requireNonNegative(const std::string & name, double value)
{
  if (!std::isfinite(value) || value < 0.0) {
    throw std::invalid_argument("parameter " + name + " must be finite and >= 0");
  }
}

void requireAtLeastOne(const std::string & name, int value)
{
  if (value < 1) {
    throw std::invalid_argument("parameter " + name + " must be >= 1");
  }
}

}  // namespace

ObservabilityParams declareObservabilityParams(rclcpp::Node & node)
{
  const ObservabilityParams defaults;
  ObservabilityParams p;
  p.information_scale = declareDouble(node, "observability.information_scale",
      defaults.information_scale);
  p.min_sigma_xy = declareDouble(node, "observability.min_sigma_xy", defaults.min_sigma_xy);
  p.min_sigma_yaw = declareDouble(node, "observability.min_sigma_yaw", defaults.min_sigma_yaw);
  p.max_sigma_xy = declareDouble(node, "observability.max_sigma_xy", defaults.max_sigma_xy);
  p.max_sigma_yaw = declareDouble(node, "observability.max_sigma_yaw", defaults.max_sigma_yaw);
  p.translation_information_threshold = declareDouble(
    node, "observability.translation_information_threshold",
    defaults.translation_information_threshold);
  p.yaw_information_threshold = declareDouble(
    node, "observability.yaw_information_threshold", defaults.yaw_information_threshold);
  p.restrict_dof_weight = declareDouble(node, "observability.restrict_dof_weight",
      defaults.restrict_dof_weight);

  requirePositive("observability.information_scale", p.information_scale);
  requirePositive("observability.min_sigma_xy", p.min_sigma_xy);
  requirePositive("observability.min_sigma_yaw", p.min_sigma_yaw);
  requirePositive("observability.max_sigma_xy", p.max_sigma_xy);
  requirePositive("observability.max_sigma_yaw", p.max_sigma_yaw);
  requirePositive(
    "observability.translation_information_threshold", p.translation_information_threshold);
  requirePositive("observability.yaw_information_threshold", p.yaw_information_threshold);
  requireNonNegative("observability.restrict_dof_weight", p.restrict_dof_weight);
  return p;
}

MapOdomEstimatorParams declareEstimatorParams(rclcpp::Node & node)
{
  const MapOdomEstimatorParams defaults;
  MapOdomEstimatorParams p;
  p.q_xy_per_m = declareDouble(node, "estimator.q_xy_per_m", defaults.q_xy_per_m);
  p.q_xy_per_s = declareDouble(node, "estimator.q_xy_per_s", defaults.q_xy_per_s);
  p.q_yaw_per_rad = declareDouble(node, "estimator.q_yaw_per_rad", defaults.q_yaw_per_rad);
  p.q_yaw_per_m = declareDouble(node, "estimator.q_yaw_per_m", defaults.q_yaw_per_m);
  p.q_yaw_per_s = declareDouble(node, "estimator.q_yaw_per_s", defaults.q_yaw_per_s);
  p.nis_tail_probability = declareDouble(
    node, "estimator.nis_tail_probability", defaults.nis_tail_probability);
  p.max_correction_translation_m = declareDouble(
    node, "estimator.max_correction_translation_m", defaults.max_correction_translation_m);
  p.max_correction_yaw_rad = declareDouble(
    node, "estimator.max_correction_yaw_rad", defaults.max_correction_yaw_rad);

  requireNonNegative("estimator.q_xy_per_m", p.q_xy_per_m);
  requireNonNegative("estimator.q_xy_per_s", p.q_xy_per_s);
  requireNonNegative("estimator.q_yaw_per_rad", p.q_yaw_per_rad);
  requireNonNegative("estimator.q_yaw_per_m", p.q_yaw_per_m);
  requireNonNegative("estimator.q_yaw_per_s", p.q_yaw_per_s);
  if (!(p.nis_tail_probability > 0.0 && p.nis_tail_probability < 1.0)) {
    throw std::invalid_argument("parameter estimator.nis_tail_probability must be in (0, 1)");
  }
  requirePositive("estimator.max_correction_translation_m", p.max_correction_translation_m);
  requirePositive("estimator.max_correction_yaw_rad", p.max_correction_yaw_rad);
  return p;
}

LocalizationStateMachineParams declareStateMachineParams(rclcpp::Node & node)
{
  const LocalizationStateMachineParams defaults;
  LocalizationStateMachineParams p;
  p.conflicts_before_suspect = declareInt(
    node, "state_machine.conflicts_before_suspect", defaults.conflicts_before_suspect);
  p.suspect_failures_before_lost = declareInt(
    node, "state_machine.suspect_failures_before_lost", defaults.suspect_failures_before_lost);
  requireAtLeastOne("state_machine.conflicts_before_suspect", p.conflicts_before_suspect);
  requireAtLeastOne(
    "state_machine.suspect_failures_before_lost", p.suspect_failures_before_lost);
  return p;
}

LioHealthParams declareLioHealthParams(rclcpp::Node & node)
{
  const LioHealthParams defaults;
  LioHealthParams p;
  p.max_linear_speed = declareDouble(node, "lio_health.max_linear_speed",
      defaults.max_linear_speed);
  p.max_yaw_rate = declareDouble(node, "lio_health.max_yaw_rate", defaults.max_yaw_rate);
  p.velocity_window_s = declareDouble(node, "lio_health.velocity_window_s",
      defaults.velocity_window_s);
  p.velocity_min_span_s = declareDouble(
    node, "lio_health.velocity_min_span_s", defaults.velocity_min_span_s);
  p.velocity_confirm_samples = declareInt(
    node, "lio_health.velocity_confirm_samples", defaults.velocity_confirm_samples);
  p.restart_origin_radius = declareDouble(
    node, "lio_health.restart_origin_radius", defaults.restart_origin_radius);
  p.restart_min_prev_distance = declareDouble(
    node, "lio_health.restart_min_prev_distance", defaults.restart_min_prev_distance);
  p.time_backwards_tolerance_s = declareDouble(
    node, "lio_health.time_backwards_tolerance_s", defaults.time_backwards_tolerance_s);
  p.identity_epsilon = declareDouble(node, "lio_health.identity_epsilon",
      defaults.identity_epsilon);
  p.identity_reset_min_prev = declareDouble(
    node, "lio_health.identity_reset_min_prev", defaults.identity_reset_min_prev);
  p.stale_timeout_s = declareDouble(node, "lio_health.stale_timeout_s", defaults.stale_timeout_s);

  requirePositive("lio_health.max_linear_speed", p.max_linear_speed);
  requirePositive("lio_health.max_yaw_rate", p.max_yaw_rate);
  requirePositive("lio_health.velocity_window_s", p.velocity_window_s);
  requirePositive("lio_health.velocity_min_span_s", p.velocity_min_span_s);
  requireAtLeastOne("lio_health.velocity_confirm_samples", p.velocity_confirm_samples);
  requirePositive("lio_health.restart_origin_radius", p.restart_origin_radius);
  requireNonNegative("lio_health.restart_min_prev_distance", p.restart_min_prev_distance);
  requireNonNegative("lio_health.time_backwards_tolerance_s", p.time_backwards_tolerance_s);
  requireNonNegative("lio_health.identity_epsilon", p.identity_epsilon);
  requireNonNegative("lio_health.identity_reset_min_prev", p.identity_reset_min_prev);
  requirePositive("lio_health.stale_timeout_s", p.stale_timeout_s);
  return p;
}

GlobalRelocParams declareGlobalRelocParams(rclcpp::Node & node)
{
  const GlobalRelocParams defaults;
  GlobalRelocParams p;
  p.query_accumulation_s = declareDouble(
    node, "global_reloc.query_accumulation_s", defaults.query_accumulation_s);
  p.query_voxel_size = declareDouble(
    node, "global_reloc.query_voxel_size", defaults.query_voxel_size);
  p.min_query_points = declareInt(
    node, "global_reloc.min_query_points", defaults.min_query_points);
  p.retry_period_s = declareDouble(node, "global_reloc.retry_period_s", defaults.retry_period_s);
  p.init_timeout_s = declareDouble(node, "global_reloc.init_timeout_s", defaults.init_timeout_s);
  p.spawn_prior_radius = declareDouble(
    node, "global_reloc.spawn_prior_radius", defaults.spawn_prior_radius);
  p.spawn_prior_yaw_sigma = declareDouble(
    node, "global_reloc.spawn_prior_yaw_sigma", defaults.spawn_prior_yaw_sigma);
  p.suspect_radius = declareDouble(node, "global_reloc.suspect_radius", defaults.suspect_radius);
  p.suspect_yaw_sigma = declareDouble(
    node, "global_reloc.suspect_yaw_sigma", defaults.suspect_yaw_sigma);
  p.suspect_global_fallback_candidates = declareInt(
    node, "global_reloc.suspect_global_fallback_candidates",
    defaults.suspect_global_fallback_candidates);
  p.lost_radius = declareDouble(node, "global_reloc.lost_radius", defaults.lost_radius);
  p.lost_unrestricted_after_s = declareDouble(
    node, "global_reloc.lost_unrestricted_after_s", defaults.lost_unrestricted_after_s);
  p.search.top_k = declareInt(node, "global_reloc.top_k", defaults.search.top_k);
  p.search.distance_threshold = declareDouble(
    node, "global_reloc.distance_threshold", defaults.search.distance_threshold);
  p.search.yaw_gate_sigmas = declareDouble(
    node, "global_reloc.yaw_gate_sigmas", defaults.search.yaw_gate_sigmas);
  p.candidate_nms_radius = declareDouble(
    node, "global_reloc.candidate_nms_radius", defaults.candidate_nms_radius);
  p.min_inlier_ratio = declareDouble(
    node, "global_reloc.min_inlier_ratio", defaults.min_inlier_ratio);
  p.sweep_count = declareInt(node, "global_reloc.sweep_count", defaults.sweep_count);
  p.max_hypotheses = declareInt(node, "global_reloc.max_hypotheses", defaults.max_hypotheses);
  p.max_time_s = declareDouble(node, "global_reloc.max_time_s", defaults.max_time_s);
  p.early_accept_mean_error = declareDouble(
    node, "global_reloc.early_accept_mean_error", defaults.early_accept_mean_error);
  p.max_accept_mean_error = declareDouble(
    node, "global_reloc.max_accept_mean_error", defaults.max_accept_mean_error);
  p.ambiguity_ratio = declareDouble(
    node, "global_reloc.ambiguity_ratio", defaults.ambiguity_ratio);
  p.num_threads = declareInt(node, "global_reloc.num_threads", defaults.num_threads);

  requirePositive("global_reloc.query_accumulation_s", p.query_accumulation_s);
  requirePositive("global_reloc.query_voxel_size", p.query_voxel_size);
  requireAtLeastOne("global_reloc.min_query_points", p.min_query_points);
  requirePositive("global_reloc.retry_period_s", p.retry_period_s);
  requireNonNegative("global_reloc.init_timeout_s", p.init_timeout_s);
  requirePositive("global_reloc.spawn_prior_radius", p.spawn_prior_radius);
  requirePositive("global_reloc.spawn_prior_yaw_sigma", p.spawn_prior_yaw_sigma);
  requirePositive("global_reloc.suspect_radius", p.suspect_radius);
  requirePositive("global_reloc.suspect_yaw_sigma", p.suspect_yaw_sigma);
  requireNonNegative(
    "global_reloc.suspect_global_fallback_candidates",
    static_cast<double>(p.suspect_global_fallback_candidates));
  requirePositive("global_reloc.lost_radius", p.lost_radius);
  requireNonNegative("global_reloc.lost_unrestricted_after_s", p.lost_unrestricted_after_s);
  requireAtLeastOne("global_reloc.top_k", p.search.top_k);
  requirePositive("global_reloc.distance_threshold", p.search.distance_threshold);
  if (!std::isfinite(p.search.yaw_gate_sigmas)) {
    throw std::invalid_argument("parameter global_reloc.yaw_gate_sigmas must be finite");
  }
  requireNonNegative("global_reloc.candidate_nms_radius", p.candidate_nms_radius);
  if (!std::isfinite(p.min_inlier_ratio) || p.min_inlier_ratio < 0.0 || p.min_inlier_ratio > 1.0) {
    throw std::invalid_argument("parameter global_reloc.min_inlier_ratio must be in [0, 1]");
  }
  requireNonNegative("global_reloc.sweep_count", static_cast<double>(p.sweep_count));
  requireAtLeastOne("global_reloc.max_hypotheses", p.max_hypotheses);
  requirePositive("global_reloc.max_time_s", p.max_time_s);
  if (!std::isfinite(p.early_accept_mean_error)) {
    throw std::invalid_argument("parameter global_reloc.early_accept_mean_error must be finite");
  }
  requirePositive("global_reloc.max_accept_mean_error", p.max_accept_mean_error);
  if (!std::isfinite(p.ambiguity_ratio) || p.ambiguity_ratio < 1.0) {
    throw std::invalid_argument("parameter global_reloc.ambiguity_ratio must be finite and >= 1");
  }
  requireAtLeastOne("global_reloc.num_threads", p.num_threads);
  return p;
}

SelfMapNodeParams declareSelfMapParams(rclcpp::Node & node)
{
  const SelfMapNodeParams defaults;
  SelfMapNodeParams p;
  node.declare_parameter("self_map.enabled", defaults.enabled);
  p.enabled = node.get_parameter("self_map.enabled").as_bool();
  p.refresh_period_s = declareDouble(
    node, "self_map.refresh_period_s", defaults.refresh_period_s);
  p.min_keyframes_for_search = declareInt(
    node, "self_map.min_keyframes_for_search", defaults.min_keyframes_for_search);

  SelfMapParams & b = p.builder;
  const SelfMapParams & d = defaults.builder;
  b.keyframe_distance_m = declareDouble(
    node, "self_map.keyframe_distance_m", d.keyframe_distance_m);
  b.keyframe_yaw_rad = declareDouble(node, "self_map.keyframe_yaw_rad", d.keyframe_yaw_rad);
  b.min_keyframe_points = declareInt(
    node, "self_map.min_keyframe_points", d.min_keyframe_points);
  b.max_keyframes = declareInt(node, "self_map.max_keyframes", d.max_keyframes);
  b.map_voxel_m = declareDouble(node, "self_map.map_voxel_m", d.map_voxel_m);
  b.max_map_points = declareInt(node, "self_map.max_map_points", d.max_map_points);
  b.query_voxel_m = declareDouble(node, "self_map.query_voxel_m", d.query_voxel_m);
  b.scan_context.num_rings = declareInt(
    node, "self_map.scan_context.num_rings", d.scan_context.num_rings);
  b.scan_context.num_sectors = declareInt(
    node, "self_map.scan_context.num_sectors", d.scan_context.num_sectors);
  b.scan_context.max_radius = declareDouble(
    node, "self_map.scan_context.max_radius", d.scan_context.max_radius);

  requirePositive("self_map.refresh_period_s", p.refresh_period_s);
  requireAtLeastOne("self_map.min_keyframes_for_search", p.min_keyframes_for_search);
  requirePositive("self_map.keyframe_distance_m", b.keyframe_distance_m);
  requirePositive("self_map.keyframe_yaw_rad", b.keyframe_yaw_rad);
  requireAtLeastOne("self_map.min_keyframe_points", b.min_keyframe_points);
  requireAtLeastOne("self_map.max_keyframes", b.max_keyframes);
  requirePositive("self_map.map_voxel_m", b.map_voxel_m);
  requireAtLeastOne("self_map.max_map_points", b.max_map_points);
  requirePositive("self_map.query_voxel_m", b.query_voxel_m);
  requireAtLeastOne("self_map.scan_context.num_rings", b.scan_context.num_rings);
  requireAtLeastOne("self_map.scan_context.num_sectors", b.scan_context.num_sectors);
  requirePositive("self_map.scan_context.max_radius", b.scan_context.max_radius);
  // Throws std::invalid_argument for whatever the checks above do not cover.
  validateSelfMapParams(b);
  if (p.min_keyframes_for_search > b.max_keyframes) {
    throw std::invalid_argument(
      "parameter self_map.min_keyframes_for_search must be <= self_map.max_keyframes");
  }
  return p;
}

}  // namespace small_gicp_relocalization
