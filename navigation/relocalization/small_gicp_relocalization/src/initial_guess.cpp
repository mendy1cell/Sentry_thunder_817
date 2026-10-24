// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#include "small_gicp_relocalization/initial_guess.hpp"

namespace small_gicp_relocalization
{

InitialGuess selectInitialGuess(
  bool has_accepted_result, const Eigen::Isometry3d & accepted_result,
  const std::optional<Eigen::Isometry3d> & pending_seed,
  const Eigen::Isometry3d & init_pose, bool require_seed_for_initial_alignment)
{
  if (pending_seed) {
    return {*pending_seed, true, true, true};
  }
  if (has_accepted_result) {
    return {accepted_result, true, true, false};
  }
  return {init_pose, true, !require_seed_for_initial_alignment, false};
}

void PendingSeed::set(const Eigen::Isometry3d & pose)
{
  pose_ = pose;
  attempts_ = 0;
  ++generation_;
}

bool PendingSeed::recordAttempt(std::uint64_t generation, bool accepted, int max_attempts)
{
  if (!pose_ || generation != generation_) {
    return pose_.has_value();
  }
  ++attempts_;
  if (accepted || attempts_ >= max_attempts) {
    clear();
  }
  return pose_.has_value();
}

void PendingSeed::clear()
{
  pose_.reset();
  attempts_ = 0;
}

}  // namespace small_gicp_relocalization
