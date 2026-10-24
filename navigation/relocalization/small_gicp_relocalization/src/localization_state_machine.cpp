// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#include "small_gicp_relocalization/localization_state_machine.hpp"

#include <algorithm>

namespace small_gicp_relocalization
{

const char * toString(LocalizationState state)
{
  switch (state) {
    case LocalizationState::INITIALIZING:
      return "INITIALIZING";
    case LocalizationState::NORMAL:
      return "NORMAL";
    case LocalizationState::OBS_DEGRADED:
      return "OBS_DEGRADED";
    case LocalizationState::SUSPECT:
      return "SUSPECT";
    case LocalizationState::LOST:
      return "LOST";
  }
  return "UNKNOWN";
}

bool trusted(LocalizationState state)
{
  return state == LocalizationState::NORMAL || state == LocalizationState::OBS_DEGRADED;
}

MapOdomSource outputPolicy(LocalizationState state)
{
  switch (state) {
    case LocalizationState::INITIALIZING:
      return MapOdomSource::kNone;
    case LocalizationState::NORMAL:
    case LocalizationState::OBS_DEGRADED:
      return MapOdomSource::kEstimator;
    case LocalizationState::SUSPECT:
      return MapOdomSource::kHoldLastTrusted;
    case LocalizationState::LOST:
      return MapOdomSource::kFreezeMapBase;
  }
  return MapOdomSource::kNone;
}

Eigen::Isometry3d freezeMapToOdom(
  const Eigen::Isometry3d & last_trusted_map_to_base, const Eigen::Isometry3d & odom_to_base)
{
  return last_trusted_map_to_base * odom_to_base.inverse();
}

Eigen::Isometry3d selectMapToOdom(
  LocalizationState state, const Eigen::Isometry3d & estimator_map_to_odom,
  const Eigen::Isometry3d & last_trusted_map_to_odom,
  const Eigen::Isometry3d & last_trusted_map_to_base, const Eigen::Isometry3d & odom_to_base)
{
  switch (outputPolicy(state)) {
    case MapOdomSource::kHoldLastTrusted:
      return last_trusted_map_to_odom;
    case MapOdomSource::kFreezeMapBase:
      return freezeMapToOdom(last_trusted_map_to_base, odom_to_base);
    case MapOdomSource::kNone:
    case MapOdomSource::kEstimator:
      break;
  }
  return estimator_map_to_odom;
}

LocalizationStateMachine::LocalizationStateMachine(const LocalizationStateMachineParams & params)
: params_(params)
{
  params_.conflicts_before_suspect = std::max(1, params_.conflicts_before_suspect);
  params_.suspect_failures_before_lost = std::max(1, params_.suspect_failures_before_lost);
}

void LocalizationStateMachine::advanceTime(double now_s)
{
  now_s_ = now_s;
}

bool LocalizationStateMachine::transitionTo(LocalizationState next, const std::string & reason)
{
  if (next == state_) {
    return false;
  }
  last_transition_ = StateTransition{state_, next, reason, now_s_};
  // The conflict counter survives NORMAL <-> OBS_DEGRADED: conflicts are
  // counted while degraded. Every other transition starts a fresh episode.
  if (!(small_gicp_relocalization::trusted(state_) && small_gicp_relocalization::trusted(next))) {
    conflicts_ = 0;
  }
  if (state_ == LocalizationState::LOST) {
    recovery_seed_hint_ = false;
  }
  state_ = next;
  entered_s_ = now_s_;
  cycles_in_state_ = 0;
  recovery_failures_ = 0;
  ++transition_count_;
  if (next == LocalizationState::NORMAL) {
    ever_trusted_ = true;
  }
  return true;
}

bool LocalizationStateMachine::onObservation(const Observation & obs)
{
  if (!obs.ran) {
    return false;
  }
  ++cycles_in_state_;

  switch (state_) {
    case LocalizationState::INITIALIZING:
      if (obs.quality_ok && obs.full_rank && obs.innovation_passed && obs.informative) {
        return transitionTo(LocalizationState::NORMAL, "initial alignment accepted");
      }
      return false;

    case LocalizationState::NORMAL:
    case LocalizationState::OBS_DEGRADED: {
        const bool informative = obs.quality_ok && obs.informative;
        if (informative && obs.innovation_passed) {
          if (!obs.full_rank) {
            // Agreement in a subspace only (corridor, wall): the estimator
            // used it, but it is no evidence that the pose is right, so it
            // neither resets the conflict counter nor promotes OBS_DEGRADED.
            // NORMAL is not demoted either.
            return false;
          }
          conflicts_ = 0;
          return transitionTo(LocalizationState::NORMAL, "observation accepted");
        }
        if (obs.mismatch && obs.informative && !obs.quality_ok) {
          // Well supported but grossly wrong residual: counts like a conflict.
          ++conflicts_;
          if (conflicts_ >= params_.conflicts_before_suspect) {
            return transitionTo(
              LocalizationState::SUSPECT,
              "persistent registration mismatch (" + std::to_string(conflicts_) +
              " consecutive conflicts)");
          }
          return transitionTo(LocalizationState::OBS_DEGRADED, "persistent registration mismatch");
        }
        if (!informative) {
          return transitionTo(
            LocalizationState::OBS_DEGRADED,
            obs.quality_ok ? "no observable direction" : "weak observation (quality)");
        }
        // quality_ok, informative, innovation failed: the map disagrees.
        ++conflicts_;
        if (conflicts_ >= params_.conflicts_before_suspect) {
          return transitionTo(
            LocalizationState::SUSPECT,
            std::to_string(conflicts_) + " consecutive innovation conflicts");
        }
        return transitionTo(LocalizationState::OBS_DEGRADED, "innovation conflict");
      }

    case LocalizationState::SUSPECT:
    case LocalizationState::LOST:
      return false;
  }
  return false;
}

bool LocalizationStateMachine::onSeedAccepted()
{
  conflicts_ = 0;
  recovery_failures_ = 0;
  return transitionTo(LocalizationState::NORMAL, "seed accepted");
}

bool LocalizationStateMachine::onRecoveryAttempt(bool success)
{
  if (state_ != LocalizationState::SUSPECT && state_ != LocalizationState::LOST) {
    return false;
  }
  if (success) {
    return transitionTo(
      LocalizationState::NORMAL,
      state_ == LocalizationState::LOST ? "recovery from LOST accepted" : "recovery accepted");
  }
  ++recovery_failures_;
  if (state_ == LocalizationState::SUSPECT &&
    recovery_failures_ >= params_.suspect_failures_before_lost)
  {
    return transitionTo(
      LocalizationState::LOST,
      std::to_string(params_.suspect_failures_before_lost) + " consecutive recovery failures");
  }
  return false;
}

bool LocalizationStateMachine::onLioFault(LioFault fault)
{
  switch (fault) {
    case LioFault::kVelocity:
      if (small_gicp_relocalization::trusted(state_)) {
        return transitionTo(LocalizationState::SUSPECT, "LIO velocity fault");
      }
      return false;
    case LioFault::kDivergence:
      if (state_ == LocalizationState::NORMAL || state_ == LocalizationState::OBS_DEGRADED ||
        state_ == LocalizationState::SUSPECT)
      {
        return transitionTo(LocalizationState::LOST, "LIO divergence");
      }
      return false;
  }
  return false;
}

bool LocalizationStateMachine::onLioRestart()
{
  if (state_ == LocalizationState::INITIALIZING) {
    return false;
  }
  const bool changed = transitionTo(LocalizationState::LOST, "LIO restart");
  // Also refreshed when already LOST: odom was reset again.
  recovery_seed_hint_ = ever_trusted_;
  return changed;
}

}  // namespace small_gicp_relocalization
