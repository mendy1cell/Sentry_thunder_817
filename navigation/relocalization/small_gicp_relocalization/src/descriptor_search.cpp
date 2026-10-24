// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#include "small_gicp_relocalization/descriptor_search.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>

#include "small_gicp_relocalization/pose2.hpp"

namespace small_gicp_relocalization
{

namespace
{
constexpr double kTwoPi = 6.28318530717958647692;

// All candidates passing the filters, sorted, not truncated.
std::vector<Candidate> collect(
  const MapBundle & bundle, const Descriptor & query, const SearchParams & params,
  const std::optional<PositionPrior> & prior)
{
  if (params.top_k < 1) {
    throw std::invalid_argument("top_k must be >= 1");
  }
  if (query.rows() != bundle.params.num_rings || query.cols() != bundle.params.num_sectors) {
    throw std::invalid_argument("query descriptor size does not match the bundle");
  }
  if (prior && (!prior->xy.allFinite() || !(prior->radius >= 0.0) || !std::isfinite(prior->radius))) {
    throw std::invalid_argument("invalid position prior");
  }
  const bool use_yaw = prior && prior->yaw && std::isfinite(*prior->yaw) &&
    params.yaw_gate_sigmas > 0.0 && prior->yaw_sigma > 0.0;
  const double yaw_gate = use_yaw ?
    std::max(params.yaw_gate_sigmas * prior->yaw_sigma, 2.0 * sectorWidth(bundle.params.num_sectors)) :
    0.0;

  std::vector<Candidate> out;
  for (const auto & kf : bundle.keyframes) {
    Candidate best;
    bool have = false;
    for (std::size_t a = 0; a < kf.descriptors.size(); ++a) {
      // A bit-identical copy of the centre descriptor marks an augmented
      // position that was not free when the bundle was built: ignore it, its
      // position would be wrong.
      if (a > 0 && kf.descriptors[a] == kf.descriptors[0]) {
        continue;
      }
      const Eigen::Vector2d xy =
        kf.xy + augmentOffset(static_cast<int>(a), bundle.augment_offset);
      if (prior && (xy - prior->xy).norm() > prior->radius) {
        continue;
      }
      const DistanceResult r =
        scanContextDistance(
          query, kf.descriptors[a], bundle.params.search_ratio, bundle.params.ring_blur);
      if (!(r.distance <= params.distance_threshold)) {
        continue;
      }
      const double yaw = yawFromShift(r.shift, bundle.params.num_sectors);
      if (use_yaw && std::abs(wrapAngle(yaw - *prior->yaw)) > yaw_gate) {
        continue;
      }
      if (!have || r.distance < best.distance) {
        best.keyframe_id = kf.id;
        best.xy = xy;
        best.yaw_seed = yaw;
        best.distance = r.distance;
        best.augment_index = static_cast<int>(a);
        best.source = prior ? CandidateSource::kLocal : CandidateSource::kGlobal;
        have = true;
      }
    }
    if (have) {
      out.push_back(best);
    }
  }
  std::sort(out.begin(), out.end(), [](const Candidate & a, const Candidate & b) {
      if (a.distance != b.distance) {
        return a.distance < b.distance;
      }
      return a.keyframe_id < b.keyframe_id;
    });
  return out;
}

}  // namespace

std::vector<Candidate> searchCandidates(
  const MapBundle & bundle, const Descriptor & query, const SearchParams & params,
  const std::optional<PositionPrior> & prior)
{
  std::vector<Candidate> all = collect(bundle, query, params, prior);
  if (all.size() > static_cast<std::size_t>(params.top_k)) {
    all.resize(static_cast<std::size_t>(params.top_k));
  }
  return all;
}

std::vector<Candidate> searchLocalThenGlobal(
  const MapBundle & bundle, const Descriptor & query, const SearchParams & params,
  const std::optional<PositionPrior> & prior, int global_fallback_candidates)
{
  if (!prior) {
    return searchCandidates(bundle, query, params, std::nullopt);
  }
  std::vector<Candidate> result = searchCandidates(bundle, query, params, prior);
  if (global_fallback_candidates <= 0) {
    return result;
  }
  std::set<int> present;
  for (const auto & c : result) {
    present.insert(c.keyframe_id);
  }
  int added = 0;
  for (const auto & c : collect(bundle, query, params, std::nullopt)) {
    if (added >= global_fallback_candidates) {
      break;
    }
    if (present.count(c.keyframe_id) != 0U) {
      continue;
    }
    result.push_back(c);
    ++added;
  }
  return result;
}

std::vector<double> yawHypotheses(const Candidate & candidate, int sweep_count)
{
  const double seed = wrapAngle(candidate.yaw_seed);
  std::vector<double> out{seed};
  if (sweep_count <= 0) {
    return out;
  }
  const double spacing = kTwoPi / static_cast<double>(sweep_count);
  for (int k = 0; k < sweep_count; ++k) {
    const double angle = wrapAngle(static_cast<double>(k) * spacing);
    if (std::abs(wrapAngle(angle - seed)) < 0.25 * spacing) {
      continue;
    }
    out.push_back(angle);
  }
  return out;
}

}  // namespace small_gicp_relocalization
