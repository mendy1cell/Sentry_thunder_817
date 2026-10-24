// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#include <string>

#include <gtest/gtest.h>

#include "small_gicp_relocalization/localization_state_machine.hpp"
#include "small_gicp_relocalization/pose2.hpp"

namespace small_gicp_relocalization
{
namespace
{

using S = LocalizationState;

Observation passing()
{
  Observation o;
  o.ran = true;
  o.quality_ok = true;
  o.full_rank = true;
  o.innovation_passed = true;
  return o;
}

Observation conflict()
{
  Observation o = passing();
  o.innovation_passed = false;
  return o;
}

Observation weakQuality()
{
  Observation o = passing();
  o.quality_ok = false;
  o.innovation_passed = false;
  return o;
}

// Well supported but grossly wrong residual: quality_ok is false only because
// the mean error is too large.
Observation mismatch()
{
  Observation o = passing();
  o.quality_ok = false;
  o.innovation_passed = false;
  o.mismatch = true;
  return o;
}

Observation rankZero()
{
  Observation o = passing();
  o.full_rank = false;
  o.informative = false;
  o.innovation_passed = false;  // nothing to test against
  return o;
}

LocalizationStateMachine normalMachine()
{
  LocalizationStateMachine m;
  EXPECT_TRUE(m.onObservation(passing()));
  EXPECT_EQ(m.state(), S::NORMAL);
  return m;
}

LocalizationStateMachine suspectMachine()
{
  LocalizationStateMachine m = normalMachine();
  EXPECT_TRUE(m.onLioFault(LioFault::kVelocity));
  EXPECT_EQ(m.state(), S::SUSPECT);
  return m;
}

LocalizationStateMachine lostMachine()
{
  LocalizationStateMachine m = suspectMachine();
  // The default is 6 failures (3 before the field kidnap of 5.2 m).
  for (int i = 1; i < LocalizationStateMachineParams().suspect_failures_before_lost; ++i) {
    EXPECT_FALSE(m.onRecoveryAttempt(false)) << i;
  }
  EXPECT_TRUE(m.onRecoveryAttempt(false));
  EXPECT_EQ(m.state(), S::LOST);
  return m;
}

TEST(StateMachine, ToStringAndTrusted)
{
  EXPECT_STREQ(toString(S::INITIALIZING), "INITIALIZING");
  EXPECT_STREQ(toString(S::NORMAL), "NORMAL");
  EXPECT_STREQ(toString(S::OBS_DEGRADED), "OBS_DEGRADED");
  EXPECT_STREQ(toString(S::SUSPECT), "SUSPECT");
  EXPECT_STREQ(toString(S::LOST), "LOST");
  EXPECT_FALSE(trusted(S::INITIALIZING));
  EXPECT_TRUE(trusted(S::NORMAL));
  EXPECT_TRUE(trusted(S::OBS_DEGRADED));
  EXPECT_FALSE(trusted(S::SUSPECT));
  EXPECT_FALSE(trusted(S::LOST));
}

TEST(StateMachine, StartsInitializing)
{
  LocalizationStateMachine m;
  EXPECT_EQ(m.state(), S::INITIALIZING);
  EXPECT_FALSE(m.trusted());
  EXPECT_EQ(m.transitionCount(), 0);
}

TEST(StateMachine, InitializingToNormalOnlyOnQualityFullRankAcceptedAlignment)
{
  {
    LocalizationStateMachine m;
    EXPECT_FALSE(m.onObservation(weakQuality()));
    EXPECT_EQ(m.state(), S::INITIALIZING);
  }
  {
    LocalizationStateMachine m;
    Observation o = passing();
    o.full_rank = false;
    EXPECT_FALSE(m.onObservation(o));  // degenerate geometry cannot initialize
    EXPECT_EQ(m.state(), S::INITIALIZING);
  }
  {
    LocalizationStateMachine m;
    EXPECT_FALSE(m.onObservation(conflict()));  // rejected by the correction limits
    EXPECT_EQ(m.state(), S::INITIALIZING);
  }
  {
    LocalizationStateMachine m;
    EXPECT_FALSE(m.onObservation(rankZero()));
    EXPECT_EQ(m.state(), S::INITIALIZING);
  }
  {
    LocalizationStateMachine m;
    Observation o = passing();
    o.ran = false;
    EXPECT_FALSE(m.onObservation(o));  // registration never ran
    EXPECT_EQ(m.state(), S::INITIALIZING);
  }
  {
    LocalizationStateMachine m;
    EXPECT_TRUE(m.onObservation(passing()));
    EXPECT_EQ(m.state(), S::NORMAL);
    EXPECT_TRUE(m.trusted());
  }
}

TEST(StateMachine, InitializingIgnoresFaultsAndRestarts)
{
  LocalizationStateMachine m;
  EXPECT_FALSE(m.onLioFault(LioFault::kVelocity));
  EXPECT_FALSE(m.onLioFault(LioFault::kDivergence));
  EXPECT_FALSE(m.onLioRestart());
  EXPECT_FALSE(m.onRecoveryAttempt(true));
  EXPECT_EQ(m.state(), S::INITIALIZING);
  EXPECT_FALSE(m.hasRecoverySeedHint());
}

TEST(StateMachine, NormalStaysNormalOnPassingObservations)
{
  LocalizationStateMachine m = normalMachine();
  for (int i = 0; i < 20; ++i) {
    EXPECT_FALSE(m.onObservation(passing()));
  }
  EXPECT_EQ(m.state(), S::NORMAL);
}

TEST(StateMachine, NormalToObsDegradedOnConflictThenBackOnPass)
{
  LocalizationStateMachine m = normalMachine();
  EXPECT_TRUE(m.onObservation(conflict()));
  EXPECT_EQ(m.state(), S::OBS_DEGRADED);
  EXPECT_TRUE(m.trusted());
  EXPECT_EQ(m.consecutiveConflicts(), 1);
  EXPECT_TRUE(m.onObservation(passing()));
  EXPECT_EQ(m.state(), S::NORMAL);
  EXPECT_EQ(m.consecutiveConflicts(), 0);
}

TEST(StateMachine, NormalToObsDegradedOnQualityFailureThenBackOnPass)
{
  LocalizationStateMachine m = normalMachine();
  EXPECT_TRUE(m.onObservation(weakQuality()));
  EXPECT_EQ(m.state(), S::OBS_DEGRADED);
  EXPECT_EQ(m.consecutiveConflicts(), 0);
  EXPECT_TRUE(m.onObservation(passing()));
  EXPECT_EQ(m.state(), S::NORMAL);
}

// Passes in a subspace only (a corridor, a single wall): informative and in
// agreement with the estimate, but not full rank.
Observation rankDeficientPass()
{
  Observation o = passing();
  o.full_rank = false;
  return o;
}

TEST(StateMachine, RankDeficientPassDoesNotPromoteObsDegradedToNormal)
{
  LocalizationStateMachine m = normalMachine();
  m.onObservation(weakQuality());
  ASSERT_EQ(m.state(), S::OBS_DEGRADED);
  for (int i = 0; i < 5; ++i) {
    EXPECT_FALSE(m.onObservation(rankDeficientPass()));
    EXPECT_EQ(m.state(), S::OBS_DEGRADED) << i;
  }
  EXPECT_TRUE(m.trusted());
  // Only a full-rank pass returns to NORMAL.
  EXPECT_TRUE(m.onObservation(passing()));
  EXPECT_EQ(m.state(), S::NORMAL);
}

TEST(StateMachine, RankDeficientPassDoesNotDemoteNormal)
{
  LocalizationStateMachine m = normalMachine();
  for (int i = 0; i < 20; ++i) {
    EXPECT_FALSE(m.onObservation(rankDeficientPass()));
  }
  EXPECT_EQ(m.state(), S::NORMAL);
  EXPECT_EQ(m.consecutiveConflicts(), 0);
}

TEST(StateMachine, FullRankPassPromotesObsDegradedAfterConflict)
{
  LocalizationStateMachine m = normalMachine();
  m.onObservation(conflict());
  ASSERT_EQ(m.state(), S::OBS_DEGRADED);
  EXPECT_TRUE(m.onObservation(passing()));
  EXPECT_EQ(m.state(), S::NORMAL);
  EXPECT_EQ(m.consecutiveConflicts(), 0);
}

TEST(StateMachine, RankDeficientPassDoesNotResetTheConflictCounter)
{
  LocalizationStateMachine m = normalMachine();
  for (int i = 0; i < 3; ++i) {
    m.onObservation(conflict());
  }
  EXPECT_FALSE(m.onObservation(rankDeficientPass()));
  EXPECT_EQ(m.consecutiveConflicts(), 3);
  EXPECT_EQ(m.state(), S::OBS_DEGRADED);
  // A full-rank pass does.
  EXPECT_TRUE(m.onObservation(passing()));
  EXPECT_EQ(m.consecutiveConflicts(), 0);
}

// The field failure: a wrong pose is rejected by the mismatch gate, but every
// few cycles it also gives a rank-deficient pass just under the gate.
TEST(StateMachine, RankDeficientPassesInterleavedWithMismatchesStillReachSuspect)
{
  LocalizationStateMachine m = normalMachine();
  int mismatches = 0;
  int cycles = 0;
  while (m.state() != S::SUSPECT && cycles < 200) {
    if (cycles % 3 == 2) {
      m.onObservation(rankDeficientPass());
    } else {
      m.onObservation(mismatch());
      ++mismatches;
    }
    ++cycles;
  }
  EXPECT_EQ(m.state(), S::SUSPECT);
  EXPECT_EQ(mismatches, 7);  // conflicts_before_suspect, the passes did not matter
  EXPECT_FALSE(m.trusted());
}

TEST(StateMachine, RankDeficientPassesInterleavedWithConflictsStillReachSuspect)
{
  LocalizationStateMachineParams p;
  p.conflicts_before_suspect = 4;
  LocalizationStateMachine m(p);
  m.onObservation(passing());
  for (int i = 1; i <= 3; ++i) {
    m.onObservation(conflict());
    m.onObservation(rankDeficientPass());
    EXPECT_EQ(m.state(), S::OBS_DEGRADED) << i;
    EXPECT_EQ(m.consecutiveConflicts(), i);
  }
  EXPECT_TRUE(m.onObservation(conflict()));
  EXPECT_EQ(m.state(), S::SUSPECT);
}

TEST(StateMachine, FullRankPassInterleavedWithMismatchesResetsTheCount)
{
  LocalizationStateMachine m = normalMachine();
  for (int round = 0; round < 5; ++round) {
    for (int i = 0; i < 6; ++i) {
      m.onObservation(mismatch());
    }
    m.onObservation(passing());  // full rank
    EXPECT_EQ(m.consecutiveConflicts(), 0);
  }
  EXPECT_EQ(m.state(), S::NORMAL);
}

TEST(StateMachine, SevenConsecutiveConflictsGoSuspect)
{
  LocalizationStateMachine m = normalMachine();
  for (int i = 1; i <= 6; ++i) {
    m.onObservation(conflict());
    EXPECT_EQ(m.state(), S::OBS_DEGRADED) << i;
    EXPECT_EQ(m.consecutiveConflicts(), i);
  }
  EXPECT_TRUE(m.onObservation(conflict()));
  EXPECT_EQ(m.state(), S::SUSPECT);
  EXPECT_FALSE(m.trusted());
  EXPECT_NE(m.lastTransition().reason.find("7"), std::string::npos);
}

TEST(StateMachine, ConflictThresholdIsConfigurable)
{
  LocalizationStateMachineParams p;
  p.conflicts_before_suspect = 2;
  LocalizationStateMachine m(p);
  m.onObservation(passing());
  m.onObservation(conflict());
  EXPECT_EQ(m.state(), S::OBS_DEGRADED);
  m.onObservation(conflict());
  EXPECT_EQ(m.state(), S::SUSPECT);
}

TEST(StateMachine, PassingObservationResetsConflictCount)
{
  LocalizationStateMachine m = normalMachine();
  for (int round = 0; round < 5; ++round) {
    for (int i = 0; i < 6; ++i) {
      m.onObservation(conflict());
    }
    m.onObservation(passing());
    EXPECT_EQ(m.state(), S::NORMAL);
  }
}

TEST(StateMachine, WeakObservationsNeverCountAsConflicts)
{
  LocalizationStateMachine m = normalMachine();
  for (int i = 0; i < 100; ++i) {
    m.onObservation(i % 2 == 0 ? weakQuality() : rankZero());
  }
  EXPECT_EQ(m.state(), S::OBS_DEGRADED);
  EXPECT_EQ(m.consecutiveConflicts(), 0);
  EXPECT_TRUE(m.trusted());
}

TEST(StateMachine, WeakObservationsNeitherCountNorResetConflicts)
{
  LocalizationStateMachine m = normalMachine();
  for (int i = 0; i < 3; ++i) {
    m.onObservation(conflict());
  }
  m.onObservation(weakQuality());
  m.onObservation(rankZero());
  EXPECT_EQ(m.consecutiveConflicts(), 3);
  for (int i = 0; i < 3; ++i) {
    m.onObservation(conflict());
  }
  EXPECT_EQ(m.state(), S::OBS_DEGRADED);
  m.onObservation(conflict());  // the seventh real conflict
  EXPECT_EQ(m.state(), S::SUSPECT);
}

TEST(StateMachine, RankZeroWithFailedInnovationFlagIsStillNotAConflict)
{
  LocalizationStateMachine m = normalMachine();
  for (int i = 0; i < 20; ++i) {
    m.onObservation(rankZero());
  }
  EXPECT_NE(m.state(), S::SUSPECT);
}

TEST(StateMachine, MismatchCountsLikeConflictAndGoesSuspectAtThreshold)
{
  LocalizationStateMachine m = normalMachine();
  for (int i = 1; i <= 6; ++i) {
    m.onObservation(mismatch());
    EXPECT_EQ(m.state(), S::OBS_DEGRADED) << i;
    EXPECT_TRUE(m.trusted());
    EXPECT_EQ(m.consecutiveConflicts(), i);
  }
  EXPECT_TRUE(m.onObservation(mismatch()));
  EXPECT_EQ(m.state(), S::SUSPECT);
  EXPECT_FALSE(m.trusted());
  EXPECT_NE(m.lastTransition().reason.find("persistent registration mismatch"), std::string::npos);
}

TEST(StateMachine, MismatchThresholdIsConfigurableAndMixesWithConflicts)
{
  LocalizationStateMachineParams p;
  p.conflicts_before_suspect = 3;
  LocalizationStateMachine m(p);
  m.onObservation(passing());
  m.onObservation(mismatch());
  m.onObservation(conflict());
  EXPECT_EQ(m.state(), S::OBS_DEGRADED);
  EXPECT_EQ(m.consecutiveConflicts(), 2);
  m.onObservation(mismatch());
  EXPECT_EQ(m.state(), S::SUSPECT);
}

TEST(StateMachine, PassingObservationResetsMismatchCount)
{
  LocalizationStateMachine m = normalMachine();
  for (int round = 0; round < 5; ++round) {
    for (int i = 0; i < 6; ++i) {
      m.onObservation(mismatch());
    }
    EXPECT_EQ(m.consecutiveConflicts(), 6);
    m.onObservation(passing());
    EXPECT_EQ(m.state(), S::NORMAL);
    EXPECT_EQ(m.consecutiveConflicts(), 0);
  }
}

TEST(StateMachine, WeakObservationsDoNotCountOrResetMismatches)
{
  LocalizationStateMachine m = normalMachine();
  for (int i = 0; i < 3; ++i) {
    m.onObservation(mismatch());
  }
  m.onObservation(weakQuality());
  m.onObservation(rankZero());
  EXPECT_EQ(m.consecutiveConflicts(), 3);
  for (int i = 0; i < 3; ++i) {
    m.onObservation(mismatch());
  }
  EXPECT_EQ(m.state(), S::OBS_DEGRADED);
  m.onObservation(mismatch());
  EXPECT_EQ(m.state(), S::SUSPECT);
}

TEST(StateMachine, LongRunOfWeakObservationsNeverEscalates)
{
  LocalizationStateMachine m = normalMachine();
  for (int i = 0; i < 500; ++i) {
    m.onObservation(weakQuality());
  }
  EXPECT_EQ(m.state(), S::OBS_DEGRADED);
  EXPECT_EQ(m.consecutiveConflicts(), 0);
}

TEST(StateMachine, MismatchWithoutInformationIsWeak)
{
  LocalizationStateMachine m = normalMachine();
  Observation o = mismatch();
  o.informative = false;  // rank 0 or invalid innovation
  for (int i = 0; i < 50; ++i) {
    m.onObservation(o);
  }
  EXPECT_EQ(m.state(), S::OBS_DEGRADED);
  EXPECT_EQ(m.consecutiveConflicts(), 0);
}

TEST(StateMachine, MismatchIsIgnoredOutsideTracking)
{
  {
    LocalizationStateMachine m;
    EXPECT_FALSE(m.onObservation(mismatch()));
    EXPECT_EQ(m.state(), S::INITIALIZING);
    EXPECT_EQ(m.consecutiveConflicts(), 0);
  }
  {
    LocalizationStateMachine m = suspectMachine();
    for (int i = 0; i < 20; ++i) {
      EXPECT_FALSE(m.onObservation(mismatch()));
    }
    EXPECT_EQ(m.state(), S::SUSPECT);
    EXPECT_EQ(m.consecutiveConflicts(), 0);
  }
  {
    LocalizationStateMachine m = lostMachine();
    for (int i = 0; i < 20; ++i) {
      EXPECT_FALSE(m.onObservation(mismatch()));
    }
    EXPECT_EQ(m.state(), S::LOST);
  }
}

TEST(StateMachine, CyclesWithoutRegistrationChangeNothing)
{
  LocalizationStateMachine m = normalMachine();
  Observation idle;  // ran == false
  for (int i = 0; i < 50; ++i) {
    EXPECT_FALSE(m.onObservation(idle));
  }
  EXPECT_EQ(m.state(), S::NORMAL);
  m.onObservation(conflict());
  for (int i = 0; i < 50; ++i) {
    m.onObservation(idle);
  }
  EXPECT_EQ(m.consecutiveConflicts(), 1);
}

TEST(StateMachine, VelocityFaultGoesSuspectFromNormalAndDegraded)
{
  {
    LocalizationStateMachine m = normalMachine();
    EXPECT_TRUE(m.onLioFault(LioFault::kVelocity));
    EXPECT_EQ(m.state(), S::SUSPECT);
  }
  {
    LocalizationStateMachine m = normalMachine();
    m.onObservation(weakQuality());
    ASSERT_EQ(m.state(), S::OBS_DEGRADED);
    EXPECT_TRUE(m.onLioFault(LioFault::kVelocity));
    EXPECT_EQ(m.state(), S::SUSPECT);
  }
  {
    LocalizationStateMachine m = lostMachine();
    EXPECT_FALSE(m.onLioFault(LioFault::kVelocity));
    EXPECT_EQ(m.state(), S::LOST);
  }
}

TEST(StateMachine, SuspectIgnoresTrackingObservations)
{
  LocalizationStateMachine m = suspectMachine();
  for (int i = 0; i < 10; ++i) {
    EXPECT_FALSE(m.onObservation(passing()));
  }
  EXPECT_EQ(m.state(), S::SUSPECT);
}

TEST(StateMachine, SuspectRecoverySuccessGoesNormal)
{
  LocalizationStateMachine m = suspectMachine();
  EXPECT_FALSE(m.onRecoveryAttempt(false));
  EXPECT_EQ(m.recoveryFailures(), 1);
  EXPECT_TRUE(m.onRecoveryAttempt(true));
  EXPECT_EQ(m.state(), S::NORMAL);
  EXPECT_EQ(m.recoveryFailures(), 0);
}

TEST(StateMachine, SuspectDefaultIsSixFailuresBeforeLost)
{
  EXPECT_EQ(LocalizationStateMachineParams().suspect_failures_before_lost, 6);
}

TEST(StateMachine, SuspectSixConsecutiveFailuresGoLost)
{
  LocalizationStateMachine m = suspectMachine();
  for (int i = 1; i <= 5; ++i) {
    EXPECT_FALSE(m.onRecoveryAttempt(false)) << i;
    EXPECT_EQ(m.state(), S::SUSPECT) << i;
    EXPECT_EQ(m.recoveryFailures(), i);
  }
  EXPECT_TRUE(m.onRecoveryAttempt(false));
  EXPECT_EQ(m.state(), S::LOST);
  EXPECT_NE(m.lastTransition().reason.find("6 consecutive recovery failures"), std::string::npos);
  EXPECT_FALSE(m.hasRecoverySeedHint());  // lost by failures, not by a restart
}

TEST(StateMachine, SuspectFailureLimitIsConfigurable)
{
  LocalizationStateMachineParams p;
  p.suspect_failures_before_lost = 3;
  LocalizationStateMachine m(p);
  ASSERT_TRUE(m.onObservation(passing()));
  ASSERT_TRUE(m.onLioFault(LioFault::kVelocity));
  EXPECT_FALSE(m.onRecoveryAttempt(false));
  EXPECT_FALSE(m.onRecoveryAttempt(false));
  EXPECT_TRUE(m.onRecoveryAttempt(false));
  EXPECT_EQ(m.state(), S::LOST);
}

TEST(StateMachine, SuspectFailureCountIsConsecutive)
{
  LocalizationStateMachine m = suspectMachine();
  for (int i = 0; i < 5; ++i) {
    m.onRecoveryAttempt(false);  // one short of the default limit (6)
  }
  EXPECT_TRUE(m.onRecoveryAttempt(true));  // success leaves SUSPECT entirely
  EXPECT_TRUE(m.onLioFault(LioFault::kVelocity));
  for (int i = 0; i < 5; ++i) {
    EXPECT_FALSE(m.onRecoveryAttempt(false)) << i;  // a new episode starts at zero
  }
  EXPECT_EQ(m.state(), S::SUSPECT);
}

TEST(StateMachine, LostRecoverySuccessGoesNormalFailureStaysLost)
{
  LocalizationStateMachine m = lostMachine();
  EXPECT_FALSE(m.onRecoveryAttempt(false));
  EXPECT_FALSE(m.onObservation(passing()));  // tracking observations are not recoveries
  EXPECT_EQ(m.state(), S::LOST);
  EXPECT_TRUE(m.onRecoveryAttempt(true));
  EXPECT_EQ(m.state(), S::NORMAL);
}

TEST(StateMachine, DivergenceGoesLostFromEveryActiveState)
{
  {
    LocalizationStateMachine m = normalMachine();
    EXPECT_TRUE(m.onLioFault(LioFault::kDivergence));
    EXPECT_EQ(m.state(), S::LOST);
  }
  {
    LocalizationStateMachine m = normalMachine();
    m.onObservation(conflict());
    EXPECT_TRUE(m.onLioFault(LioFault::kDivergence));
    EXPECT_EQ(m.state(), S::LOST);
  }
  {
    LocalizationStateMachine m = suspectMachine();
    EXPECT_TRUE(m.onLioFault(LioFault::kDivergence));
    EXPECT_EQ(m.state(), S::LOST);
  }
  {
    LocalizationStateMachine m = lostMachine();
    EXPECT_FALSE(m.onLioFault(LioFault::kDivergence));
  }
}

TEST(StateMachine, RestartGoesLostWithRecoverySeedHint)
{
  for (int variant = 0; variant < 3; ++variant) {
    LocalizationStateMachine m = normalMachine();
    if (variant == 1) {
      m.onObservation(conflict());
    } else if (variant == 2) {
      m.onLioFault(LioFault::kVelocity);
    }
    EXPECT_TRUE(m.onLioRestart()) << variant;
    EXPECT_EQ(m.state(), S::LOST);
    EXPECT_TRUE(m.hasRecoverySeedHint());
    EXPECT_EQ(m.lastTransition().reason, "LIO restart");
  }
}

TEST(StateMachine, RestartWhileLostRefreshesHintAndLeavingLostClearsIt)
{
  LocalizationStateMachine m = lostMachine();
  EXPECT_FALSE(m.hasRecoverySeedHint());
  EXPECT_FALSE(m.onLioRestart());  // already LOST
  EXPECT_TRUE(m.hasRecoverySeedHint());
  EXPECT_TRUE(m.onRecoveryAttempt(true));
  EXPECT_EQ(m.state(), S::NORMAL);
  EXPECT_FALSE(m.hasRecoverySeedHint());
}

TEST(StateMachine, SeedAcceptedGoesNormalFromEveryState)
{
  {
    LocalizationStateMachine m;
    EXPECT_TRUE(m.onSeedAccepted());
    EXPECT_EQ(m.state(), S::NORMAL);
  }
  {
    LocalizationStateMachine m = normalMachine();
    m.onObservation(conflict());
    EXPECT_TRUE(m.onSeedAccepted());
    EXPECT_EQ(m.state(), S::NORMAL);
    EXPECT_EQ(m.consecutiveConflicts(), 0);
  }
  {
    LocalizationStateMachine m = suspectMachine();
    EXPECT_TRUE(m.onSeedAccepted());
    EXPECT_EQ(m.state(), S::NORMAL);
  }
  {
    LocalizationStateMachine m = lostMachine();
    m.onLioRestart();
    EXPECT_TRUE(m.onSeedAccepted());
    EXPECT_EQ(m.state(), S::NORMAL);
    EXPECT_FALSE(m.hasRecoverySeedHint());
  }
  {
    LocalizationStateMachine m = normalMachine();
    EXPECT_FALSE(m.onSeedAccepted());  // already NORMAL: no transition
    EXPECT_EQ(m.state(), S::NORMAL);
  }
}

TEST(StateMachine, SeedAcceptedResetsConflictCounterInNormal)
{
  LocalizationStateMachine m = normalMachine();
  for (int i = 0; i < 6; ++i) {
    m.onObservation(conflict());
  }
  m.onSeedAccepted();
  m.onObservation(conflict());
  EXPECT_EQ(m.state(), S::OBS_DEGRADED);
  EXPECT_EQ(m.consecutiveConflicts(), 1);
}

TEST(StateMachine, TransitionLogAndDurations)
{
  LocalizationStateMachine m;
  m.advanceTime(10.0);
  m.onObservation(passing());
  EXPECT_EQ(m.transitionCount(), 1);
  EXPECT_EQ(m.lastTransition().from, S::INITIALIZING);
  EXPECT_EQ(m.lastTransition().to, S::NORMAL);
  EXPECT_DOUBLE_EQ(m.lastTransition().time_s, 10.0);
  EXPECT_FALSE(m.lastTransition().reason.empty());

  m.advanceTime(12.5);
  EXPECT_DOUBLE_EQ(m.timeInState(), 2.5);
  m.onObservation(passing());
  m.onObservation(passing());
  EXPECT_EQ(m.cyclesInState(), 2);

  m.onObservation(conflict());
  EXPECT_EQ(m.transitionCount(), 2);
  EXPECT_EQ(m.lastTransition().to, S::OBS_DEGRADED);
  EXPECT_DOUBLE_EQ(m.timeInState(), 0.0);
  EXPECT_EQ(m.cyclesInState(), 0);
}

TEST(OutputPolicy, FollowsState)
{
  EXPECT_EQ(outputPolicy(S::INITIALIZING), MapOdomSource::kNone);
  EXPECT_EQ(outputPolicy(S::NORMAL), MapOdomSource::kEstimator);
  EXPECT_EQ(outputPolicy(S::OBS_DEGRADED), MapOdomSource::kEstimator);
  EXPECT_EQ(outputPolicy(S::SUSPECT), MapOdomSource::kHoldLastTrusted);
  EXPECT_EQ(outputPolicy(S::LOST), MapOdomSource::kFreezeMapBase);
  LocalizationStateMachine m = lostMachine();
  EXPECT_EQ(m.outputPolicy(), MapOdomSource::kFreezeMapBase);
}

TEST(OutputPolicy, FreezeKeepsMapBaseConstantWhileOdomMoves)
{
  const Eigen::Isometry3d last_map_base = toIsometry(Pose2{10.0, -4.0, 0.8});
  const Eigen::Isometry3d last_map_odom = toIsometry(Pose2{2.0, 1.0, 0.3});
  // The robot drifts in odom after the last trusted pose.
  for (const Pose2 & odom_base :
    {Pose2{0.0, 0.0, 0.0}, Pose2{5.0, 1.0, 0.2}, Pose2{-3.0, 8.0, -2.5}})
  {
    const Eigen::Isometry3d odom_to_base = toIsometry(odom_base);
    const Eigen::Isometry3d frozen = freezeMapToOdom(last_map_base, odom_to_base);
    const Eigen::Isometry3d map_base = frozen * odom_to_base;
    EXPECT_LT((map_base.matrix() - last_map_base.matrix()).norm(), 1e-12);
    // selectMapToOdom agrees in LOST.
    const Eigen::Isometry3d sel = selectMapToOdom(
      S::LOST, toIsometry(Pose2{99, 99, 1}), last_map_odom, last_map_base, odom_to_base);
    EXPECT_LT((sel.matrix() - frozen.matrix()).norm(), 1e-12);
  }
}

TEST(OutputPolicy, SelectPublishedMapToOdomPerState)
{
  const Eigen::Isometry3d est = toIsometry(Pose2{1.0, 2.0, 0.1});
  const Eigen::Isometry3d last = toIsometry(Pose2{3.0, 4.0, 0.2});
  const Eigen::Isometry3d map_base = toIsometry(Pose2{5.0, 6.0, 0.3});
  const Eigen::Isometry3d odom_base = toIsometry(Pose2{0.5, 0.0, 0.1});
  EXPECT_EQ(selectMapToOdom(S::NORMAL, est, last, map_base, odom_base).matrix(), est.matrix());
  EXPECT_EQ(selectMapToOdom(S::OBS_DEGRADED, est, last, map_base, odom_base).matrix(),
    est.matrix());
  EXPECT_EQ(selectMapToOdom(S::SUSPECT, est, last, map_base, odom_base).matrix(), last.matrix());
  EXPECT_EQ(selectMapToOdom(S::INITIALIZING, est, last, map_base, odom_base).matrix(),
    est.matrix());
  EXPECT_NE(selectMapToOdom(S::LOST, est, last, map_base, odom_base).matrix(), est.matrix());
}

}  // namespace
}  // namespace small_gicp_relocalization
