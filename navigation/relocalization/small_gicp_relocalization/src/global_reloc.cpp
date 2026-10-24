// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#include "small_gicp_relocalization/global_reloc.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

#include "small_gicp_relocalization/bundle_builder.hpp"

namespace small_gicp_relocalization
{

const char * toString(VerificationVerdict verdict)
{
  switch (verdict) {
    case VerificationVerdict::kAccepted:
      return "accepted";
    case VerificationVerdict::kAmbiguous:
      return "ambiguous";
    case VerificationVerdict::kAboveMaxError:
      return "best mean error above the acceptance limit";
    case VerificationVerdict::kNoValidHypothesis:
      return "no valid hypothesis";
    case VerificationVerdict::kNoCandidates:
      return "no candidates";
    case VerificationVerdict::kAborted:
      return "aborted";
  }
  return "unknown";
}

std::vector<Candidate> suppressNearbyCandidates(
  const std::vector<Candidate> & sorted, double radius, std::size_t max_count)
{
  std::vector<Candidate> kept;
  for (const Candidate & candidate : sorted) {
    if (kept.size() >= max_count) {
      break;
    }
    bool suppressed = false;
    if (radius > 0.0) {
      for (const Candidate & other : kept) {
        if ((other.xy - candidate.xy).norm() <= radius) {
          suppressed = true;
          break;
        }
      }
    }
    if (!suppressed) {
      kept.push_back(candidate);
    }
  }
  return kept;
}

double baseHeightAboveGround(double map_ground_z, double bundle_ground_z)
{
  return map_ground_z - bundle_ground_z;
}

std::vector<Eigen::Vector3f> buildQueryPoints(
  const std::vector<Eigen::Vector3f> & points_odom, const Eigen::Isometry3d & odom_to_base,
  double max_radius, double voxel, double height_offset)
{
  const double yaw = yawOf(odom_to_base);
  const double cos_yaw = std::cos(yaw);
  const double sin_yaw = std::sin(yaw);
  const Eigen::Vector3d t = odom_to_base.translation();
  const double max_radius_sq = max_radius * max_radius;

  std::vector<Eigen::Vector3f> points;
  points.reserve(points_odom.size());
  for (const Eigen::Vector3f & p : points_odom) {
    const double dx = static_cast<double>(p.x()) - t.x();
    const double dy = static_cast<double>(p.y()) - t.y();
    if (!(dx * dx + dy * dy < max_radius_sq)) {  // also drops NaN
      continue;
    }
    // Rz(-yaw) * (dx, dy)
    points.emplace_back(
      static_cast<float>(cos_yaw * dx + sin_yaw * dy),
      static_cast<float>(-sin_yaw * dx + cos_yaw * dy),
      static_cast<float>(static_cast<double>(p.z()) - t.z() + height_offset));
  }
  if (voxel > 0.0) {
    return voxelDownsampleTop(points, voxel);
  }
  return points;
}

namespace
{

// Lower is better: mean error, then more inliers, then the earlier record.
bool better(const HypothesisRecord & a, int a_index, const HypothesisRecord & b, int b_index)
{
  if (a.outcome.mean_error != b.outcome.mean_error) {
    return a.outcome.mean_error < b.outcome.mean_error;
  }
  if (a.outcome.inliers != b.outcome.inliers) {
    return a.outcome.inliers > b.outcome.inliers;
  }
  return a_index < b_index;
}

bool usable(const HypothesisRecord & record)
{
  return record.outcome.acceptable && std::isfinite(record.outcome.mean_error);
}

// May rival the best: it explains the scan too.
bool rival(const HypothesisRecord & record)
{
  return (record.outcome.acceptable || record.outcome.plausible) &&
         std::isfinite(record.outcome.mean_error);
}

}  // namespace

bool poseWithinPrior(
  const Pose2 & pose, const PositionPrior & prior, double yaw_gate_sigmas, double min_yaw_gate)
{
  if (!std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.yaw)) {
    return false;
  }
  if (std::hypot(pose.x - prior.xy.x(), pose.y - prior.xy.y()) > prior.radius) {
    return false;
  }
  if (prior.yaw && std::isfinite(*prior.yaw) && yaw_gate_sigmas > 0.0 && prior.yaw_sigma > 0.0) {
    const double gate = std::max(yaw_gate_sigmas * prior.yaw_sigma, min_yaw_gate);
    if (std::abs(wrapAngle(pose.yaw - *prior.yaw)) > gate) {
      return false;
    }
  }
  return true;
}

LostSearchChoice chooseLostSearch(
  bool has_last_trusted, LostPhase phase, double time_in_lost_s, double unrestricted_after_s)
{
  if (!has_last_trusted) {
    return LostSearchChoice::kUnrestricted;
  }
  switch (phase) {
    case LostPhase::kNotTried:
    case LostPhase::kRestrictedAmbiguous:
      return LostSearchChoice::kRestricted;
    case LostPhase::kRestrictedFailed:
      return time_in_lost_s >= unrestricted_after_s ?
             LostSearchChoice::kUnrestricted : LostSearchChoice::kRestricted;
    case LostPhase::kUnrestricted:
      return LostSearchChoice::kUnrestricted;
  }
  return LostSearchChoice::kUnrestricted;
}

VerificationResult verifyCandidates(
  const std::vector<Candidate> & candidates, const VerificationParams & params,
  const HypothesisEvaluator & evaluator, const std::function<bool()> & should_abort)
{
  VerificationResult out;
  if (candidates.empty()) {
    out.verdict = VerificationVerdict::kNoCandidates;
    return out;
  }
  const auto start = std::chrono::steady_clock::now();
  const auto elapsed = [&start]() {
      return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    };

  bool aborted = false;
  bool exhausted = false;  // run or time limit hit
  int best = -1;

  const auto early_met = [&]() {
      if (best < 0) {
        return false;
      }
      const HypothesisOutcome & o = out.records[static_cast<std::size_t>(best)].outcome;
      return o.mean_error < params.early_accept_mean_error &&
             o.inliers >= params.early_accept_min_inliers;
    };

  // Returns false when the run could not be made (limit or abort).
  const auto run = [&](int candidate_index, double yaw) {
      if (should_abort && should_abort()) {
        aborted = true;
        return false;
      }
      if (out.runs() >= params.max_hypotheses) {
        out.hit_run_limit = true;
        exhausted = true;
        return false;
      }
      if (elapsed() >= params.max_time_s) {
        out.hit_time_limit = true;
        exhausted = true;
        return false;
      }
      HypothesisRecord record;
      record.candidate_index = candidate_index;
      record.yaw_guess = yaw;
      record.outcome = evaluator(candidates[static_cast<std::size_t>(candidate_index)], yaw);
      if (params.pose_prior && (record.outcome.plausible || record.outcome.acceptable) &&
        !poseWithinPrior(
          record.outcome.map_to_base, *params.pose_prior, params.pose_prior_yaw_gate_sigmas,
          params.pose_prior_min_yaw_gate))
      {
        record.outside_prior = true;
        record.outcome.plausible = false;
        record.outcome.acceptable = false;
      }
      out.records.push_back(record);
      const int index = out.runs() - 1;
      if (usable(record) &&
        (best < 0 || better(record, index, out.records[static_cast<std::size_t>(best)], best)))
      {
        best = index;
      }
      return true;
    };

  std::vector<std::vector<double>> hypotheses;
  hypotheses.reserve(candidates.size());
  for (const Candidate & candidate : candidates) {
    hypotheses.push_back(yawHypotheses(candidate, params.sweep_count));
  }

  // Pass 1: the descriptor yaw of every candidate.
  for (std::size_t i = 0; i < candidates.size() && !aborted && !exhausted; ++i) {
    run(static_cast<int>(i), hypotheses[i].front());
  }
  // Pass 2: the yaw sweep, unless a hypothesis is already good enough.
  if (!aborted && !exhausted) {
    if (early_met()) {
      out.early_exit = true;
    }
    for (std::size_t i = 0; i < candidates.size() && !aborted && !exhausted && !out.early_exit;
      ++i)
    {
      for (std::size_t k = 1; k < hypotheses[i].size(); ++k) {
        if (early_met()) {
          out.early_exit = true;
          break;
        }
        if (!run(static_cast<int>(i), hypotheses[i][k])) {
          break;
        }
      }
    }
  }
  out.elapsed_s = elapsed();

  if (aborted) {
    out.verdict = VerificationVerdict::kAborted;
    return out;
  }
  if (best < 0) {
    out.verdict = VerificationVerdict::kNoValidHypothesis;
    return out;
  }
  out.best_index = best;

  const HypothesisRecord & best_record = out.records[static_cast<std::size_t>(best)];
  if (!(best_record.outcome.mean_error <= params.max_accept_mean_error)) {
    out.verdict = VerificationVerdict::kAboveMaxError;
    return out;
  }
  int second = -1;
  for (int i = 0; i < out.runs(); ++i) {
    const HypothesisRecord & record = out.records[static_cast<std::size_t>(i)];
    if (i == best || !rival(record)) {
      continue;
    }
    const double distance = std::hypot(
      record.outcome.map_to_base.x - best_record.outcome.map_to_base.x,
      record.outcome.map_to_base.y - best_record.outcome.map_to_base.y);
    const double dyaw = std::abs(
      wrapAngle(record.outcome.map_to_base.yaw - best_record.outcome.map_to_base.yaw));
    if (!(distance > params.ambiguity_distance_m || dyaw > params.ambiguity_yaw_rad)) {
      continue;  // the same place
    }
    if (second < 0 || better(record, i, out.records[static_cast<std::size_t>(second)], second)) {
      second = i;
    }
  }
  if (second >= 0 &&
    out.records[static_cast<std::size_t>(second)].outcome.mean_error <=
    params.ambiguity_ratio * best_record.outcome.mean_error)
  {
    out.second_index = second;
    out.verdict = VerificationVerdict::kAmbiguous;
    return out;
  }
  out.verdict = VerificationVerdict::kAccepted;
  return out;
}

}  // namespace small_gicp_relocalization
