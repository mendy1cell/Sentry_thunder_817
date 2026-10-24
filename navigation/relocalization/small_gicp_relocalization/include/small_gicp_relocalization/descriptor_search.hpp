// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#ifndef SMALL_GICP_RELOCALIZATION__DESCRIPTOR_SEARCH_HPP_
#define SMALL_GICP_RELOCALIZATION__DESCRIPTOR_SEARCH_HPP_

#include <optional>
#include <vector>

#include <Eigen/Core>

#include "small_gicp_relocalization/map_bundle.hpp"
#include "small_gicp_relocalization/scan_context.hpp"

namespace small_gicp_relocalization
{

// A position (and optionally heading) belief in the map frame. One type for
// every source: spawn point, operator /initialpose, last trusted pose, UWB.
struct PositionPrior
{
  Eigen::Vector2d xy{Eigen::Vector2d::Zero()};
  // Candidates farther than this from xy [m] are not considered.
  double radius{5.0};
  // Optional heading in the map frame [rad].
  std::optional<double> yaw;
  // 1-sigma of the heading [rad]; only used when `yaw` is set.
  double yaw_sigma{0.5};
};

enum class CandidateSource
{
  kGlobal,  // whole bundle
  kLocal,   // restricted by a PositionPrior
};

struct Candidate
{
  int keyframe_id{0};
  // Map-frame position of the matching descriptor: keyframe centre plus the
  // augmentation offset of the best augmented descriptor.
  Eigen::Vector2d xy{Eigen::Vector2d::Zero()};
  // Robot yaw in the map frame [rad] (see scan_context.hpp for the convention).
  double yaw_seed{0.0};
  // Scan Context distance in [0, 1], smaller is better.
  double distance{1.0};
  // Index of the best augmented descriptor of the keyframe (0 = centre).
  int augment_index{0};
  CandidateSource source{CandidateSource::kGlobal};
};

struct SearchParams
{
  int top_k{15};
  // Candidates with a larger distance are dropped.
  double distance_threshold{0.8};
  // With a PositionPrior that has a yaw: candidates whose yaw_seed differs from
  // prior.yaw by more than max(yaw_gate_sigmas * yaw_sigma, 2 sectors) are
  // dropped. <= 0 disables the yaw filter.
  double yaw_gate_sigmas{3.0};
};

// Brute force over all keyframes and their augmented descriptors (best
// augmented descriptor per keyframe, ties go to the lowest augment index).
// - `query` is the descriptor of the robot-frame scan (see scan_context.hpp).
// - With a prior, only descriptors whose position lies within prior.radius of
//   prior.xy are considered (and the yaw gate above is applied); candidates are
//   tagged kLocal, otherwise kGlobal.
// - Result: ascending distance, ties broken by keyframe_id, at most top_k,
//   all with distance <= distance_threshold. Deterministic.
// Throws std::invalid_argument if the query size does not match the bundle,
// top_k < 1 or the prior is invalid (non-finite xy, negative radius).
std::vector<Candidate> searchCandidates(
  const MapBundle & bundle, const Descriptor & query, const SearchParams & params,
  const std::optional<PositionPrior> & prior);

// Local first, global after: the prior-filtered results (up to top_k, tagged
// kLocal) followed by up to `global_fallback_candidates` of the best
// unrestricted candidates (tagged kGlobal) whose keyframe is not already in
// the list. Without a prior this is the plain global search (all kGlobal,
// top_k, no extra fallback entries).
std::vector<Candidate> searchLocalThenGlobal(
  const MapBundle & bundle, const Descriptor & query, const SearchParams & params,
  const std::optional<PositionPrior> & prior, int global_fallback_candidates = 5);

// Yaw hypotheses for registering a candidate: yaw_seed first (wrapped to
// [-pi, pi]), then the sweep angles wrap(k * 2*pi / sweep_count), k = 0..N-1,
// in that order, skipping sweep angles closer than a quarter sweep spacing to
// the seed (the seed already covers them). sweep_count <= 0 gives the seed
// only.
std::vector<double> yawHypotheses(const Candidate & candidate, int sweep_count = 6);

}  // namespace small_gicp_relocalization

#endif  // SMALL_GICP_RELOCALIZATION__DESCRIPTOR_SEARCH_HPP_
