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
  if (has_accepted_result) {
    return {accepted_result, true, true};
  }
  if (pending_seed) {
    return {*pending_seed, true, true};
  }
  return {init_pose, true, !require_seed_for_initial_alignment};
}

}  // namespace small_gicp_relocalization
