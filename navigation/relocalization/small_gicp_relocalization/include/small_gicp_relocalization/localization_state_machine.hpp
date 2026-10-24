// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#ifndef SMALL_GICP_RELOCALIZATION__LOCALIZATION_STATE_MACHINE_HPP_
#define SMALL_GICP_RELOCALIZATION__LOCALIZATION_STATE_MACHINE_HPP_

#include <string>

#include <Eigen/Geometry>

namespace small_gicp_relocalization
{

enum class LocalizationState
{
  INITIALIZING,  // no trusted map->odom yet
  NORMAL,        // tracking, observations agree with the estimate
  OBS_DEGRADED,  // observation weak or rejected, LIO relative motion carries on
  SUSPECT,       // map->odom doubted, recovery attempts running
  LOST           // map->odom invalid, map->base frozen
};

const char * toString(LocalizationState state);

// NORMAL and OBS_DEGRADED.
bool trusted(LocalizationState state);

enum class LioFault
{
  kVelocity,    // implausible speed or yaw rate
  kDivergence   // LIO output is unusable (non-finite, huge)
};

// Result of one registration cycle.
struct Observation
{
  // The registration actually ran (cloud and TF available). false: the cycle
  // is ignored.
  bool ran = false;
  // Inliers, mean error and planarity are acceptable. false means the
  // observation is weak, which is NOT evidence against the estimate, unless
  // `mismatch` is set.
  bool quality_ok = false;
  // Gross mismatch: the registration is finite and planar and has plenty of
  // support (inliers >= the minimum) but its mean error exceeds the maximum.
  // A grossly wrong pose with many inliers is evidence against the estimate,
  // so with `informative` it counts like a conflict. Too few inliers,
  // non-finite, non-planar and rank-0 rejections are NOT mismatches.
  bool mismatch = false;
  // The observable basis has rank 3. Gates INITIALIZING and decides whether a
  // passing observation resets the conflict counter / returns to NORMAL.
  bool full_rank = false;
  // The innovation gate (NIS and physical limits) accepted the observation.
  // In INITIALIZING it means the alignment passed the correction limits
  // relative to its seed or init guess.
  bool innovation_passed = false;
  // The observation constrains at least one DoF (rank > 0). Rank-0
  // observations are weak, never conflicts.
  bool informative = true;
};

struct LocalizationStateMachineParams
{
  // Consecutive conflicts (innovation fails while quality_ok and informative,
  // or a gross registration mismatch) before NORMAL / OBS_DEGRADED -> SUSPECT.
  int conflicts_before_suspect = 7;
  // Consecutive failed recovery attempts in SUSPECT before -> LOST. Field case
  // (kidnap of 5.2 m): 3 failures took SUSPECT to LOST in ~1.5 s, before the
  // local search had more than two tries; 6 gives it a few seconds.
  int suspect_failures_before_lost = 6;
};

struct StateTransition
{
  LocalizationState from = LocalizationState::INITIALIZING;
  LocalizationState to = LocalizationState::INITIALIZING;
  std::string reason;
  double time_s = 0.0;
};

// Which map->odom to publish.
enum class MapOdomSource
{
  kNone,             // nothing trusted yet: do not publish
  kEstimator,        // current estimator state
  kHoldLastTrusted,  // last trusted map->odom (LIO relative motion still good)
  kFreezeMapBase     // last trusted map->base * current odom->base^-1
};

MapOdomSource outputPolicy(LocalizationState state);

// map->odom that keeps map->base constant at `last_trusted_map_to_base` while
// the odom->base moves: last_trusted_map_to_base * odom_to_base^-1. Also the
// restart recovery seed when odom has been reset (see lio_health.hpp).
Eigen::Isometry3d freezeMapToOdom(
  const Eigen::Isometry3d & last_trusted_map_to_base, const Eigen::Isometry3d & odom_to_base);

// Applies outputPolicy(): the transform to publish for `state`. For
// kNone it returns `estimator_map_to_odom`; callers should not publish it.
Eigen::Isometry3d selectMapToOdom(
  LocalizationState state, const Eigen::Isometry3d & estimator_map_to_odom,
  const Eigen::Isometry3d & last_trusted_map_to_odom,
  const Eigen::Isometry3d & last_trusted_map_to_base, const Eigen::Isometry3d & odom_to_base);

// Transition table (events are per registration cycle). "Passing" means
// quality_ok && informative && innovation_passed; it is "full rank" when
// full_rank is set too, else "rank-deficient" (the observation constrains
// only a subspace, e.g. a corridor or a single wall). A "conflict" is
// quality_ok && informative && !innovation_passed. A "mismatch" is
// mismatch && informative && !quality_ok (well supported, grossly wrong
// residual) and counts exactly like a conflict. Everything else with
// ran == true is "weak". Cycles with ran == false change nothing.
//
// state         event                              -> next          notes
// ------------  ---------------------------------  ---------------  ----------------------
// INITIALIZING  obs quality_ok+full_rank+passed    NORMAL           alignment accepted
// INITIALIZING  other obs / faults / restart       INITIALIZING     nothing to lose
// NORMAL        obs passing, full rank             NORMAL           conflicts = 0
// NORMAL        obs passing, rank-deficient        NORMAL           conflicts unchanged
// NORMAL        obs weak                           OBS_DEGRADED     conflicts unchanged
// NORMAL        obs conflict                       OBS_DEGRADED     conflicts + 1
// NORMAL        obs mismatch                       OBS_DEGRADED     conflicts + 1
// OBS_DEGRADED  obs passing, full rank             NORMAL           conflicts = 0
// OBS_DEGRADED  obs passing, rank-deficient        OBS_DEGRADED     conflicts unchanged
// OBS_DEGRADED  obs weak                           OBS_DEGRADED     conflicts unchanged
// OBS_DEGRADED  obs conflict                       OBS_DEGRADED     conflicts + 1
// OBS_DEGRADED  obs mismatch                       OBS_DEGRADED     conflicts + 1
// NORMAL/OBS_D  conflicts >= conflicts_before_susp SUSPECT          conflicts and mismatches
// NORMAL/OBS_D  LIO velocity fault                 SUSPECT
// SUSPECT       recovery success                   NORMAL
// SUSPECT       recovery failure                   SUSPECT          failures + 1
// SUSPECT       failures >= ..._before_lost        LOST
// SUSPECT/LOST  tracking observation               unchanged        ignored
// NORMAL/OBS_D/SUSPECT  LIO divergence fault       LOST
// NORMAL/OBS_D/SUSPECT  LIO restart                LOST             recovery seed hint
// LOST          recovery success                   NORMAL           accepted full-rank
// any           seed accepted                      NORMAL           counters reset
//
// Weak and rank-deficient passing observations carry no (or only partial)
// evidence: they neither count as conflicts nor reset the conflict counter,
// and a rank-deficient pass does not promote OBS_DEGRADED to NORMAL (it does
// not demote NORMAL either, unlike a weak observation). Only a full-rank
// passing observation resets the counter and returns to NORMAL. Reason: a
// wrong pose can agree with the map along one direction (a wall seen from the
// wrong place gives rank 1 and a mean error just under the gate) and, if that
// reset the counter, it would keep postponing the escalation to SUSPECT. The
// estimator still uses a rank-deficient observation in its observable
// subspace (that is the node's business, not the state machine's).
// `full_rank` also gates INITIALIZING. For recoveries, the caller reports
// success = accepted && full_rank.
class LocalizationStateMachine
{
public:
  explicit LocalizationStateMachine(
    const LocalizationStateMachineParams & params = LocalizationStateMachineParams());

  // Each event returns true when the state changed; see lastTransition().
  bool onObservation(const Observation & obs);
  bool onSeedAccepted();
  bool onRecoveryAttempt(bool success);
  bool onLioFault(LioFault fault);
  bool onLioRestart();

  // Feeds the clock for transition timestamps and timeInState().
  void advanceTime(double now_s);

  LocalizationState state() const {return state_;}
  bool trusted() const {return small_gicp_relocalization::trusted(state_);}
  MapOdomSource outputPolicy() const {return small_gicp_relocalization::outputPolicy(state_);}

  // True in LOST after a LIO restart when the machine had been trusted before:
  // the node holds a last trusted map->base and can build a recovery seed with
  // restartRecoverySeed(). Cleared on leaving LOST.
  bool hasRecoverySeedHint() const {return recovery_seed_hint_;}

  int consecutiveConflicts() const {return conflicts_;}
  int recoveryFailures() const {return recovery_failures_;}
  // Observation cycles (ran == true) handled since entering the state.
  int cyclesInState() const {return cycles_in_state_;}
  double timeInState() const {return now_s_ - entered_s_;}
  int transitionCount() const {return transition_count_;}
  const StateTransition & lastTransition() const {return last_transition_;}

private:
  bool transitionTo(LocalizationState next, const std::string & reason);

  LocalizationStateMachineParams params_;
  LocalizationState state_ = LocalizationState::INITIALIZING;
  bool ever_trusted_ = false;
  bool recovery_seed_hint_ = false;
  int conflicts_ = 0;
  int recovery_failures_ = 0;
  int cycles_in_state_ = 0;
  int transition_count_ = 0;
  double now_s_ = 0.0;
  double entered_s_ = 0.0;
  StateTransition last_transition_;
};

}  // namespace small_gicp_relocalization

#endif  // SMALL_GICP_RELOCALIZATION__LOCALIZATION_STATE_MACHINE_HPP_
