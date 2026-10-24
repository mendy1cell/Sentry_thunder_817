// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#ifndef SMALL_GICP_RELOCALIZATION__INITIAL_GUESS_HPP_
#define SMALL_GICP_RELOCALIZATION__INITIAL_GUESS_HPP_

#include <cstdint>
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
  // true: `guess` is the pending seed, so the attempt counts against the
  // seed's retry budget (see PendingSeed).
  bool from_seed = false;
};

// Chooses the registration initial guess. Priority: pending external seed
// (/initialpose, the seed topic or the spawn prior), then the last accepted
// result, then the configured init_pose. A seed is an explicit operator or
// supervisor statement about where the robot is, so it must win over the last
// accepted result, otherwise it would be ignored forever after the first
// success. Every source enforces the correction limits relative to the chosen
// guess (so a seed far from the old result is accepted when the registration
// lands near the seed): an unbounded first alignment from a wrong init_pose
// would converge to a wrong pose and be accepted, which is worse than staying
// unaligned.
InitialGuess selectInitialGuess(
  bool has_accepted_result, const Eigen::Isometry3d & accepted_result,
  const std::optional<Eigen::Isometry3d> & pending_seed,
  const Eigen::Isometry3d & init_pose, bool require_seed_for_initial_alignment);

// Holds the pending map->odom seed and its retry budget. A seed is consumed by
// a registration attempt that was actually run with it: dropped as soon as the
// attempt is accepted, or after `max_attempts` rejected attempts. Cycles that
// never reach GICP (no cloud, missing TF) do not count. Not thread-safe; the
// owner guards it.
class PendingSeed
{
public:
  // Stores a new seed; resets the attempt counter and bumps the generation.
  void set(const Eigen::Isometry3d & pose);

  const std::optional<Eigen::Isometry3d> & pose() const {return pose_;}
  bool pending() const {return pose_.has_value();}
  std::uint64_t generation() const {return generation_;}
  int attempts() const {return attempts_;}

  // Records the outcome of an attempt made with the seed of `generation`.
  // Ignored if a newer seed arrived meanwhile (it has its own full budget).
  // Returns true if the seed is still pending afterwards.
  bool recordAttempt(std::uint64_t generation, bool accepted, int max_attempts);

  void clear();

private:
  std::optional<Eigen::Isometry3d> pose_;
  std::uint64_t generation_{0};
  int attempts_{0};
};

}  // namespace small_gicp_relocalization

#endif  // SMALL_GICP_RELOCALIZATION__INITIAL_GUESS_HPP_
