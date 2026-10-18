// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#ifndef SMALL_GICP_RELOCALIZATION__INITIAL_GUESS_HPP_
#define SMALL_GICP_RELOCALIZATION__INITIAL_GUESS_HPP_

#include <optional>

#include <Eigen/Geometry>

namespace small_gicp_relocalization
{

struct InitialGuess
{
  Eigen::Isometry3d guess;
  // Reject results that move map->odom farther than the planar correction
  // limits from `guess`.
  bool enforce_correction_limits;
  // false: no usable guess yet (seed required but none received).
  bool available;
};

// Chooses the registration initial guess. Priority: last accepted result,
// then a pending external seed (/initialpose or the seed topic), then the
// configured init_pose. Every source enforces the correction limits: an
// unbounded first alignment from a wrong init_pose would converge to a wrong
// pose and be accepted, which is worse than staying unaligned.
InitialGuess selectInitialGuess(
  bool has_accepted_result, const Eigen::Isometry3d & accepted_result,
  const std::optional<Eigen::Isometry3d> & pending_seed,
  const Eigen::Isometry3d & init_pose, bool require_seed_for_initial_alignment);

}  // namespace small_gicp_relocalization

#endif  // SMALL_GICP_RELOCALIZATION__INITIAL_GUESS_HPP_
