// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include "small_gicp_relocalization/bundle_builder.hpp"
#include "small_gicp_relocalization/global_reloc.hpp"

namespace small_gicp_relocalization
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

Eigen::Isometry3d odomToBase(double x, double y, double z, double yaw)
{
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() << x, y, z;
  pose.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return pose;
}

TEST(BuildQueryPoints, IsGravityAlignedBaseFrameWithHeightAboveGround)
{
  // Base at (2, 1) heading +y, sitting 0.1 m above the odom origin plane.
  const Eigen::Isometry3d ob = odomToBase(2.0, 1.0, 0.1, kPi / 2.0);
  // 2 m to the left of the base (odom +y... base x axis is odom +y): the point
  // straight ahead of the base is (2, 3) in odom.
  const std::vector<Eigen::Vector3f> points{{2.0F, 3.0F, 1.1F}};
  const auto q = buildQueryPoints(points, ob, 10.0, 0.0);
  ASSERT_EQ(q.size(), 1U);
  EXPECT_NEAR(q[0].x(), 2.0F, 1e-5F);  // ahead of the base
  EXPECT_NEAR(q[0].y(), 0.0F, 1e-5F);
  EXPECT_NEAR(q[0].z(), 1.0F, 1e-5F);  // height above the base plane (ground)
}

TEST(BuildQueryPoints, MatchesTheDocumentedFormulaForAnyYaw)
{
  const double yaw = 0.7;
  const Eigen::Isometry3d ob = odomToBase(-3.0, 4.0, 0.0, yaw);
  const Eigen::Vector3f p(1.5F, -2.0F, 0.8F);
  const auto q = buildQueryPoints({p}, ob, 50.0, 0.0);
  ASSERT_EQ(q.size(), 1U);
  const double dx = p.x() + 3.0;
  const double dy = p.y() - 4.0;
  EXPECT_NEAR(q[0].x(), std::cos(yaw) * dx + std::sin(yaw) * dy, 1e-5);
  EXPECT_NEAR(q[0].y(), -std::sin(yaw) * dx + std::cos(yaw) * dy, 1e-5);
  EXPECT_NEAR(q[0].z(), 0.8, 1e-6);
}

TEST(BuildQueryPoints, DropsFarAndNonFinitePointsAndKeepsHighestPerVoxel)
{
  const Eigen::Isometry3d ob = odomToBase(0.0, 0.0, 0.0, 0.0);
  const std::vector<Eigen::Vector3f> points{
    {1.0F, 1.0F, 0.6F},
    {1.05F, 1.02F, 0.9F},   // same 0.5 m voxel, higher
    {30.0F, 0.0F, 1.0F},    // beyond max_radius
    {std::nanf(""), 0.0F, 1.0F}};
  const auto q = buildQueryPoints(points, ob, 10.0, 0.5);
  ASSERT_EQ(q.size(), 1U);
  EXPECT_NEAR(q[0].z(), 0.9F, 1e-6F);
}

TEST(BuildQueryPoints, HeightOffsetRaisesTheHeightsAndNothingElse)
{
  const Eigen::Isometry3d ob = odomToBase(1.0, 2.0, 0.0, 0.4);
  const std::vector<Eigen::Vector3f> points{{3.0F, 2.5F, 0.8F}, {-1.0F, 0.0F, 1.5F}};
  const auto plain = buildQueryPoints(points, ob, 20.0, 0.0);
  const auto raised = buildQueryPoints(points, ob, 20.0, 0.0, 0.25);
  ASSERT_EQ(plain.size(), raised.size());
  for (std::size_t i = 0; i < plain.size(); ++i) {
    EXPECT_FLOAT_EQ(raised[i].x(), plain[i].x());
    EXPECT_FLOAT_EQ(raised[i].y(), plain[i].y());
    EXPECT_NEAR(raised[i].z(), plain[i].z() + 0.25F, 1e-6F);
  }
}

TEST(BaseHeightAboveGround, IsBaseZMinusBundleFloor)
{
  EXPECT_DOUBLE_EQ(baseHeightAboveGround(0.0, -0.059), 0.059);
  EXPECT_DOUBLE_EQ(baseHeightAboveGround(0.0, 0.0), 0.0);
  EXPECT_DOUBLE_EQ(baseHeightAboveGround(0.1, 0.1), 0.0);
}

// Median of (a - b) over the cells that are occupied in both descriptors.
double medianHeightDifference(const Descriptor & a, const Descriptor & b, int * shared = nullptr)
{
  std::vector<double> diffs;
  for (int c = 0; c < a.cols(); ++c) {
    for (int r = 0; r < a.rows(); ++r) {
      if (a(r, c) > 0.0F && b(r, c) > 0.0F) {
        diffs.push_back(static_cast<double>(a(r, c)) - static_cast<double>(b(r, c)));
      }
    }
  }
  if (shared != nullptr) {
    *shared = static_cast<int>(diffs.size());
  }
  if (diffs.empty()) {
    return std::nan("");
  }
  std::sort(diffs.begin(), diffs.end());
  return diffs[diffs.size() / 2];
}

// Vertical reference: the node builds the query relative to base_link
// (z = p_odom.z - t_ob.z) while the bundle stores heights above the floor.
// With base_link h above the floor the two differ by h unless the node adds
// baseHeightAboveGround(map_ground_z, bundle.ground_z).
TEST(VerticalReference, QueryBuiltTheNodeWayMatchesTheBundleDescriptor)
{
  // Convex 20 x 14 m room (no occlusion), floor at map z = -0.3, base_link at
  // map z = 0, walls of different heights above the floor.
  const double floor_z = -0.3;
  const double wall_heights[4] = {1.0, 1.4, 1.8, 2.2};
  std::vector<Eigen::Vector3f> map;
  for (double x = -10.0; x <= 10.0; x += 0.1) {
    for (double y = -7.0; y <= 7.0; y += 0.1) {
      map.emplace_back(static_cast<float>(x), static_cast<float>(y), static_cast<float>(floor_z));
    }
  }
  for (double h = 0.1; h <= 2.2; h += 0.1) {
    for (double t = -10.0; t <= 10.0; t += 0.1) {
      if (h <= wall_heights[0]) {
        map.emplace_back(static_cast<float>(t), -7.0F, static_cast<float>(floor_z + h));
      }
      if (h <= wall_heights[1]) {
        map.emplace_back(static_cast<float>(t), 7.0F, static_cast<float>(floor_z + h));
      }
    }
    for (double t = -7.0; t <= 7.0; t += 0.1) {
      if (h <= wall_heights[2]) {
        map.emplace_back(-10.0F, static_cast<float>(t), static_cast<float>(floor_z + h));
      }
      if (h <= wall_heights[3]) {
        map.emplace_back(10.0F, static_cast<float>(t), static_cast<float>(floor_z + h));
      }
    }
  }

  BundleBuildParams params;
  params.scan_context.max_radius = 15.0;
  params.scan_context.num_rings = 30;
  params.step = 2.0;
  params.augment_count = 1;
  params.scan_voxel = 0.2;
  const MapBundle bundle = generateBundleFromCloud(map, params);
  EXPECT_NEAR(bundle.ground_z, floor_z, 0.06);

  // The keyframe nearest to the room centre; the robot stands there, odom == map.
  const Keyframe * kf = &bundle.keyframes.front();
  for (const auto & k : bundle.keyframes) {
    if (k.xy.norm() < kf->xy.norm()) {
      kf = &k;
    }
  }
  const double map_ground_z = 0.0;  // base_link height in the map frame
  const Eigen::Isometry3d ob = odomToBase(kf->xy.x(), kf->xy.y(), map_ground_z, 0.0);
  const double offset = baseHeightAboveGround(map_ground_z, bundle.ground_z);
  EXPECT_NEAR(offset, 0.3, 0.06);

  const auto old_way = buildQueryPoints(map, ob, params.scan_context.max_radius, 0.2);
  const auto node_way = buildQueryPoints(map, ob, params.scan_context.max_radius, 0.2, offset);
  const Descriptor d_old = makeScanContext(old_way, bundle.params);
  const Descriptor d_node = makeScanContext(node_way, bundle.params);
  const Descriptor & expected = kf->descriptors.front();

  int shared_old = 0;
  int shared_node = 0;
  const double diff_old = medianHeightDifference(d_old, expected, &shared_old);
  const double diff_node = medianHeightDifference(d_node, expected, &shared_node);
  EXPECT_GT(shared_node, 100);
  EXPECT_GT(shared_old, 100);
  // The node way gives the heights of the bundle; without the offset they are h too low.
  EXPECT_NEAR(diff_node, 0.0, 0.05);
  EXPECT_NEAR(diff_old, -offset, 0.05);
  // Whole descriptor: the node way is closer to the bundle descriptor.
  EXPECT_LT((d_node - expected).cwiseAbs().sum(), (d_old - expected).cwiseAbs().sum());
}

TEST(SuppressNearbyCandidates, KeepsTheBestOfEachPlaceAndRespectsTheLimit)
{
  std::vector<Candidate> sorted;
  const double xs[] = {1.0, 1.4, 9.0, 1.9, 9.5, 5.0};  // best first
  for (int i = 0; i < 6; ++i) {
    Candidate c;
    c.keyframe_id = i;
    c.xy << xs[i], 2.0;
    c.distance = 0.1 * i;
    sorted.push_back(c);
  }
  auto kept = suppressNearbyCandidates(sorted, 1.0, 10);
  // 1.4 is within 1 m of 1.0; 1.9 is not within 1 m of 1.0 (0.9 -> suppressed:
  // <= radius); 9.5 is within 1 m of 9.0.
  ASSERT_EQ(kept.size(), 3U);
  EXPECT_EQ(kept[0].keyframe_id, 0);
  EXPECT_EQ(kept[1].keyframe_id, 2);
  EXPECT_EQ(kept[2].keyframe_id, 5);
  EXPECT_EQ(suppressNearbyCandidates(sorted, 1.0, 2).size(), 2U);
  EXPECT_EQ(suppressNearbyCandidates(sorted, 0.0, 10).size(), 6U);  // off
}

// ---------------------------------------------------------------------------
// verifyCandidates with a fake evaluator.
// ---------------------------------------------------------------------------

Candidate candidate(int id, double x, double y, double yaw)
{
  Candidate c;
  c.keyframe_id = id;
  c.xy << x, y;
  c.yaw_seed = yaw;
  c.distance = 0.1 * id;
  return c;
}

HypothesisOutcome outcome(double x, double y, double yaw, double error, std::size_t inliers = 500)
{
  HypothesisOutcome o;
  o.acceptable = true;
  o.mean_error = error;
  o.inliers = inliers;
  o.map_to_base = Pose2{x, y, yaw};
  return o;
}

HypothesisOutcome rejected()
{
  HypothesisOutcome o;
  o.acceptable = false;
  o.mean_error = 0.01;  // a good looking error must not matter
  o.inliers = 500;
  return o;
}

VerificationParams params()
{
  VerificationParams p;
  p.early_accept_mean_error = 0.003;
  p.early_accept_min_inliers = 200;
  return p;
}

TEST(VerifyCandidates, NoCandidates)
{
  const auto r = verifyCandidates({}, params(), [](const Candidate &, double) {
      return rejected();
    });
  EXPECT_EQ(r.verdict, VerificationVerdict::kNoCandidates);
  EXPECT_EQ(r.runs(), 0);
}

TEST(VerifyCandidates, NothingAcceptable)
{
  const std::vector<Candidate> cands{candidate(0, 1, 1, 0), candidate(1, 5, 5, 1)};
  const auto r = verifyCandidates(cands, params(), [](const Candidate &, double) {
      return rejected();
    });
  EXPECT_EQ(r.verdict, VerificationVerdict::kNoValidHypothesis);
  EXPECT_EQ(r.best_index, -1);
  EXPECT_GT(r.runs(), 2);  // the sweeps were tried
}

TEST(VerifyCandidates, LowestMeanErrorWinsAndNearbyDuplicatesAreNotAmbiguous)
{
  const std::vector<Candidate> cands{candidate(0, 1.0, 1.0, 0.0), candidate(1, 1.5, 1.0, 0.0)};
  const auto r = verifyCandidates(cands, params(), [](const Candidate & c, double) {
      // Both converge to (almost) the same place, candidate 1 slightly better.
      return c.keyframe_id == 0 ? outcome(1.2, 1.0, 0.0, 0.020) : outcome(1.21, 1.0, 0.0, 0.019);
    });
  ASSERT_EQ(r.verdict, VerificationVerdict::kAccepted);
  EXPECT_EQ(r.records[static_cast<std::size_t>(r.best_index)].candidate_index, 1);
  EXPECT_EQ(r.second_index, -1);
}

TEST(VerifyCandidates, FarPoseWithSimilarErrorIsAmbiguous)
{
  const std::vector<Candidate> cands{candidate(0, 2.0, 2.0, 0.3), candidate(1, 10.0, 6.0, 0.3 + kPi)};
  const auto r = verifyCandidates(cands, params(), [](const Candidate & c, double) {
      return c.keyframe_id == 0 ? outcome(2.0, 2.0, 0.3, 0.0100) :
             outcome(10.0, 6.0, 0.3 - kPi, 0.0105);
    });
  EXPECT_EQ(r.verdict, VerificationVerdict::kAmbiguous);
  ASSERT_GE(r.best_index, 0);
  ASSERT_GE(r.second_index, 0);
  EXPECT_NE(r.best_index, r.second_index);
  EXPECT_NEAR(r.records[static_cast<std::size_t>(r.best_index)].outcome.map_to_base.x, 2.0, 1e-9);
}

TEST(VerifyCandidates, FarPoseWithClearlyWorseErrorIsAccepted)
{
  const std::vector<Candidate> cands{candidate(0, 2.0, 2.0, 0.3), candidate(1, 10.0, 6.0, 0.3 + kPi)};
  const auto r = verifyCandidates(cands, params(), [](const Candidate & c, double) {
      return c.keyframe_id == 0 ? outcome(2.0, 2.0, 0.3, 0.0100) : outcome(10.0, 6.0, 0.3, 0.0200);
    });
  ASSERT_EQ(r.verdict, VerificationVerdict::kAccepted);
  EXPECT_NEAR(r.records[static_cast<std::size_t>(r.best_index)].outcome.map_to_base.x, 2.0, 1e-9);
}

TEST(VerifyCandidates, RatioBoundaryIsInclusiveAndConfigurable)
{
  const std::vector<Candidate> cands{candidate(0, 2.0, 2.0, 0.0), candidate(1, 8.0, 2.0, 0.0)};
  const auto evaluator = [](const Candidate & c, double) {
      return c.keyframe_id == 0 ? outcome(2.0, 2.0, 0.0, 0.0100) : outcome(8.0, 2.0, 0.0, 0.0110);
    };
  VerificationParams p = params();
  p.ambiguity_ratio = 1.1 + 1e-9;  // 0.011 <= 1.1 * 0.01, with a margin for rounding
  EXPECT_EQ(verifyCandidates(cands, p, evaluator).verdict, VerificationVerdict::kAmbiguous);
  p.ambiguity_ratio = 1.05;
  EXPECT_EQ(verifyCandidates(cands, p, evaluator).verdict, VerificationVerdict::kAccepted);
}

// Field case (RMUL, point symmetric arena, real LIO scans): the twin fits at 0.1798, the
// true pose at ~0.24, a ratio of 1.33. The old default 1.1 accepted the twin; 1.5 refuses.
TEST(VerifyCandidates, FieldTwinPairAtRatio1p33IsAmbiguousWithTheDefaultAndAcceptedWith1p1)
{
  const std::vector<Candidate> cands{candidate(0, 0.4, -1.6, 0.0), candidate(1, 0.0, -3.0, 0.0)};
  const auto evaluator = [](const Candidate & c, double) {
      // Same quality and rank (outcome() is acceptable with 500 inliers), far apart.
      return c.keyframe_id == 0 ? outcome(-0.4, -1.6, kPi, 0.1798) :
             outcome(0.0, -3.0, 0.0, 0.2400);
    };
  EXPECT_DOUBLE_EQ(GlobalRelocParams().ambiguity_ratio, 1.5);
  EXPECT_DOUBLE_EQ(VerificationParams().ambiguity_ratio, 1.5);

  VerificationParams p = params();
  p.ambiguity_ratio = GlobalRelocParams().ambiguity_ratio;
  const auto refused = verifyCandidates(cands, p, evaluator);
  EXPECT_EQ(refused.verdict, VerificationVerdict::kAmbiguous);
  ASSERT_GE(refused.best_index, 0);
  EXPECT_NEAR(
    refused.records[static_cast<std::size_t>(refused.best_index)].outcome.mean_error, 0.1798,
    1e-12);

  p.ambiguity_ratio = 1.1;
  const auto accepted = verifyCandidates(cands, p, evaluator);
  ASSERT_EQ(accepted.verdict, VerificationVerdict::kAccepted);
  EXPECT_NEAR(
    accepted.records[static_cast<std::size_t>(accepted.best_index)].outcome.map_to_base.x, -0.4,
    1e-9);  // the wrong twin wins at 1.1
}

TEST(VerifyCandidates, RivalSixtyPercentWorseIsAcceptedWithTheDefaultRatio)
{
  const std::vector<Candidate> cands{candidate(0, 0.4, -1.6, 0.0), candidate(1, 0.0, -3.0, 0.0)};
  const auto evaluator = [](const Candidate & c, double) {
      return c.keyframe_id == 0 ? outcome(-0.4, -1.6, kPi, 0.1798) :
             outcome(0.0, -3.0, 0.0, 1.6 * 0.1798);
    };
  VerificationParams p = params();
  p.ambiguity_ratio = GlobalRelocParams().ambiguity_ratio;
  EXPECT_EQ(verifyCandidates(cands, p, evaluator).verdict, VerificationVerdict::kAccepted);
}

// LOST search order: restricted first, unrestricted only after a non-ambiguous failure and
// the delay, at once without a last trusted pose.
TEST(ChooseLostSearch, NeverTrustedRunsUnrestrictedAtOnce)
{
  for (const LostPhase phase :
    {LostPhase::kNotTried, LostPhase::kRestrictedFailed, LostPhase::kRestrictedAmbiguous,
      LostPhase::kUnrestricted})
  {
    EXPECT_EQ(chooseLostSearch(false, phase, 0.0, 5.0), LostSearchChoice::kUnrestricted);
  }
}

TEST(ChooseLostSearch, RestrictedFirstThenUnrestrictedAfterTheDelay)
{
  EXPECT_EQ(chooseLostSearch(true, LostPhase::kNotTried, 0.0, 5.0), LostSearchChoice::kRestricted);
  // Even long in LOST: the restricted search has not ended yet.
  EXPECT_EQ(
    chooseLostSearch(true, LostPhase::kNotTried, 60.0, 5.0), LostSearchChoice::kRestricted);
  EXPECT_EQ(
    chooseLostSearch(true, LostPhase::kRestrictedFailed, 4.9, 5.0), LostSearchChoice::kRestricted);
  EXPECT_EQ(
    chooseLostSearch(true, LostPhase::kRestrictedFailed, 5.0, 5.0),
    LostSearchChoice::kUnrestricted);
  EXPECT_EQ(
    chooseLostSearch(true, LostPhase::kRestrictedFailed, 0.0, 0.0),
    LostSearchChoice::kUnrestricted);
  EXPECT_EQ(
    chooseLostSearch(true, LostPhase::kUnrestricted, 0.0, 5.0), LostSearchChoice::kUnrestricted);
}

TEST(ChooseLostSearch, AmbiguousRestrictedSearchNeverEscalates)
{
  for (const double t : {0.0, 5.0, 1000.0}) {
    EXPECT_EQ(
      chooseLostSearch(true, LostPhase::kRestrictedAmbiguous, t, 5.0),
      LostSearchChoice::kRestricted);
  }
}

TEST(VerifyCandidates, YawOnlyDifferenceBeyondThresholdIsAmbiguous)
{
  const std::vector<Candidate> cands{candidate(0, 2.0, 2.0, 0.0), candidate(1, 2.0, 2.0, 0.5)};
  const auto evaluator = [](const Candidate & c, double) {
      return c.keyframe_id == 0 ? outcome(2.0, 2.0, 0.0, 0.01) :
             outcome(2.0, 2.0, 0.5, 0.01);  // 28.6 deg apart
    };
  EXPECT_EQ(verifyCandidates(cands, params(), evaluator).verdict, VerificationVerdict::kAmbiguous);
  const auto close = [](const Candidate & c, double) {
      return c.keyframe_id == 0 ? outcome(2.0, 2.0, 0.0, 0.01) :
             outcome(2.0, 2.0, 0.2, 0.01);  // 11.5 deg apart: the same place
    };
  EXPECT_EQ(verifyCandidates(cands, params(), close).verdict, VerificationVerdict::kAccepted);
}

TEST(VerifyCandidates, UnacceptableHypothesesNeverCauseAmbiguity)
{
  const std::vector<Candidate> cands{candidate(0, 2.0, 2.0, 0.0), candidate(1, 9.0, 5.0, 0.0)};
  const auto r = verifyCandidates(cands, params(), [](const Candidate & c, double) {
      return c.keyframe_id == 0 ? outcome(2.0, 2.0, 0.0, 0.01) : rejected();
    });
  EXPECT_EQ(r.verdict, VerificationVerdict::kAccepted);
}

TEST(VerifyCandidates, RankDeficientButPlausibleHypothesisRivalsTheBest)
{
  // The true place fits best but its Hessian is weak (not acceptable); a
  // wrong place with full rank fits almost as well: refuse to pick it.
  const std::vector<Candidate> cands{candidate(0, 2.0, 2.0, 0.0), candidate(1, 9.0, 5.0, 0.0)};
  const auto evaluator = [](const Candidate & c, double) {
      if (c.keyframe_id == 0) {
        HypothesisOutcome o = outcome(2.0, 2.0, 0.0, 0.0100);
        o.acceptable = false;
        o.plausible = true;
        return o;
      }
      return outcome(9.0, 5.0, 0.0, 0.0105);
    };
  const auto r = verifyCandidates(cands, params(), evaluator);
  EXPECT_EQ(r.verdict, VerificationVerdict::kAmbiguous);
  EXPECT_EQ(r.records[static_cast<std::size_t>(r.best_index)].candidate_index, 1);
  EXPECT_EQ(r.records[static_cast<std::size_t>(r.second_index)].candidate_index, 0);
  // A plausible rival at the same place as the best is just the same answer.
  const auto same_place = [](const Candidate & c, double) {
      if (c.keyframe_id == 0) {
        HypothesisOutcome o = outcome(2.0, 2.0, 0.0, 0.0100);
        o.acceptable = false;
        o.plausible = true;
        return o;
      }
      return outcome(2.1, 2.0, 0.0, 0.0105);
    };
  EXPECT_EQ(verifyCandidates(cands, params(), same_place).verdict, VerificationVerdict::kAccepted);
  // Implausible (rejected) hypotheses never rival, whatever their error.
  const auto implausible = [](const Candidate & c, double) {
      return c.keyframe_id == 0 ? rejected() : outcome(9.0, 5.0, 0.0, 0.0105);
    };
  EXPECT_EQ(verifyCandidates(cands, params(), implausible).verdict, VerificationVerdict::kAccepted);
}

TEST(VerifyCandidates, BestAboveMaxAcceptMeanErrorFailsWithItsPoseAndError)
{
  const std::vector<Candidate> cands{candidate(0, 2.0, 2.0, 0.0), candidate(1, 8.0, 2.0, 0.0)};
  // The wrong place 0.48 is the best of the search: plausible but above the limit.
  const auto evaluator = [](const Candidate & c, double) {
      return c.keyframe_id == 0 ? outcome(2.0, 2.5, 0.1, 0.48) : outcome(8.0, 2.0, 0.0, 0.55);
    };
  VerificationParams p = params();
  p.max_accept_mean_error = 0.35;
  const auto r = verifyCandidates(cands, p, evaluator);
  EXPECT_EQ(r.verdict, VerificationVerdict::kAboveMaxError);
  EXPECT_STREQ(toString(r.verdict), "best mean error above the acceptance limit");
  ASSERT_GE(r.best_index, 0);
  const auto & best = r.records[static_cast<std::size_t>(r.best_index)].outcome;
  EXPECT_DOUBLE_EQ(best.mean_error, 0.48);
  EXPECT_DOUBLE_EQ(best.map_to_base.y, 2.5);
  EXPECT_EQ(r.second_index, -1);  // not an ambiguity
}

TEST(VerifyCandidates, BestBelowMaxAcceptMeanErrorSucceeds)
{
  const std::vector<Candidate> cands{candidate(0, 2.0, 2.0, 0.0)};
  VerificationParams p = params();
  p.max_accept_mean_error = 0.35;
  EXPECT_EQ(
    verifyCandidates(cands, p, [](const Candidate &, double) {
      return outcome(2.0, 2.0, 0.0, 0.2328);
    }).verdict,
    VerificationVerdict::kAccepted);
  // The limit is inclusive.
  EXPECT_EQ(
    verifyCandidates(cands, p, [](const Candidate &, double) {
      return outcome(2.0, 2.0, 0.0, 0.35);
    }).verdict,
    VerificationVerdict::kAccepted);
  // The default accepts everything that is acceptable.
  EXPECT_EQ(
    verifyCandidates(cands, params(), [](const Candidate &, double) {
      return outcome(2.0, 2.0, 0.0, 5.0);
    }).verdict,
    VerificationVerdict::kAccepted);
}

TEST(VerifyCandidates, NonFiniteErrorNeverPassesTheLimit)
{
  const std::vector<Candidate> cands{candidate(0, 2.0, 2.0, 0.0)};
  VerificationParams p = params();
  p.max_accept_mean_error = 0.35;
  const auto r = verifyCandidates(cands, p, [](const Candidate &, double) {
      return outcome(2.0, 2.0, 0.0, std::numeric_limits<double>::quiet_NaN());
    });
  EXPECT_EQ(r.verdict, VerificationVerdict::kNoValidHypothesis);
}

// The field failure: the true place was inside the prior radius but only the
// wrong one (0.48, plausible, full rank) was verified. When both are verified
// the true pose (0.23) wins by a clear margin and the wrong one is not a rival.
TEST(VerifyCandidates, WrongButPlausibleCandidateLosesToTheTruePose)
{
  const std::vector<Candidate> cands{
    candidate(0, 0.35, -3.03, -1.93), candidate(1, 2.5, 0.0, 0.0)};  // 0 is the better descriptor
  const auto evaluator = [](const Candidate & c, double) {
      return c.keyframe_id == 0 ? outcome(0.35, -3.03, -1.93, 0.4810) :
             outcome(2.53, 0.03, 0.0, 0.2328);
    };
  VerificationParams p = params();
  p.max_accept_mean_error = 0.35;
  const auto r = verifyCandidates(cands, p, evaluator);
  ASSERT_EQ(r.verdict, VerificationVerdict::kAccepted);
  const auto & best = r.records[static_cast<std::size_t>(r.best_index)].outcome;
  EXPECT_NEAR(best.map_to_base.x, 2.53, 1e-9);
  EXPECT_DOUBLE_EQ(best.mean_error, 0.2328);
  // Without the limit it is the same answer (the ratio 2.07 is far above 1.1).
  EXPECT_EQ(verifyCandidates(cands, params(), evaluator).verdict, VerificationVerdict::kAccepted);
  // The true pose is missing: the wrong place alone is rejected by the limit.
  const std::vector<Candidate> only_wrong{cands[0]};
  EXPECT_EQ(
    verifyCandidates(only_wrong, p, evaluator).verdict, VerificationVerdict::kAboveMaxError);
  EXPECT_EQ(
    verifyCandidates(only_wrong, params(), evaluator).verdict, VerificationVerdict::kAccepted);
}

// The limit does not weaken the ambiguity check: two distinct poses that both
// fit below the limit are still ambiguous.
TEST(VerifyCandidates, AmbiguityStillAppliesBelowTheLimit)
{
  const std::vector<Candidate> cands{candidate(0, 2.0, 2.0, 0.3), candidate(1, 10.0, 6.0, 0.3 + kPi)};
  VerificationParams p = params();
  p.max_accept_mean_error = 0.35;
  const auto r = verifyCandidates(cands, p, [](const Candidate & c, double) {
      return c.keyframe_id == 0 ? outcome(2.0, 2.0, 0.3, 0.2300) :
             outcome(10.0, 6.0, 0.3 - kPi, 0.2350);
    });
  EXPECT_EQ(r.verdict, VerificationVerdict::kAmbiguous);
}

TEST(VerifyCandidates, TiesGoToMoreInliersThenToTheEarlierRecord)
{
  const std::vector<Candidate> cands{candidate(0, 2.0, 2.0, 0.0), candidate(1, 2.3, 2.0, 0.0)};
  auto r = verifyCandidates(cands, params(), [](const Candidate & c, double) {
      return c.keyframe_id == 0 ? outcome(2.0, 2.0, 0.0, 0.01, 300) :
             outcome(2.3, 2.0, 0.0, 0.01, 400);
    });
  ASSERT_EQ(r.verdict, VerificationVerdict::kAccepted);
  EXPECT_EQ(r.records[static_cast<std::size_t>(r.best_index)].candidate_index, 1);
  r = verifyCandidates(cands, params(), [](const Candidate & c, double) {
      return outcome(2.0 + 0.3 * c.keyframe_id, 2.0, 0.0, 0.01, 300);
    });
  ASSERT_EQ(r.verdict, VerificationVerdict::kAccepted);
  EXPECT_EQ(r.best_index, 0);
}

TEST(VerifyCandidates, EarlyExitSkipsTheSweepButEvaluatesEveryCandidatesSeedYaw)
{
  const std::vector<Candidate> cands{
    candidate(0, 2.0, 2.0, 0.0), candidate(1, 8.0, 2.0, 0.0), candidate(2, 8.0, 6.0, 0.0)};
  int calls = 0;
  const auto r = verifyCandidates(cands, params(), [&calls](const Candidate & c, double) {
      ++calls;
      return c.keyframe_id == 0 ? outcome(2.0, 2.0, 0.0, 0.001) : rejected();
    });
  EXPECT_EQ(r.verdict, VerificationVerdict::kAccepted);
  EXPECT_TRUE(r.early_exit);
  EXPECT_EQ(calls, 3);  // seed yaw of each candidate, no sweep
}

TEST(VerifyCandidates, EarlyExitNeedsEnoughInliers)
{
  const std::vector<Candidate> cands{candidate(0, 2.0, 2.0, 0.0)};
  const auto r = verifyCandidates(cands, params(), [](const Candidate &, double) {
      return outcome(2.0, 2.0, 0.0, 0.001, 150);  // below early_accept_min_inliers
    });
  EXPECT_EQ(r.verdict, VerificationVerdict::kAccepted);
  EXPECT_FALSE(r.early_exit);
  EXPECT_GT(r.runs(), 1);  // the sweep ran
}

TEST(VerifyCandidates, SweepFindsTheYawThatTheDescriptorGotWrong)
{
  const std::vector<Candidate> cands{candidate(0, 2.0, 2.0, 3.0)};
  const auto r = verifyCandidates(cands, params(), [](const Candidate &, double yaw) {
      return std::abs(wrapAngle(yaw - kPi / 3.0)) < 0.01 ?
             outcome(2.0, 2.0, kPi / 3.0, 0.01) : rejected();
    });
  ASSERT_EQ(r.verdict, VerificationVerdict::kAccepted);
  EXPECT_NEAR(r.records[static_cast<std::size_t>(r.best_index)].yaw_guess, kPi / 3.0, 1e-9);
  EXPECT_EQ(r.records.front().yaw_guess, wrapAngle(3.0));  // the seed went first
}

TEST(VerifyCandidates, RunLimit)
{
  const std::vector<Candidate> cands{
    candidate(0, 2.0, 2.0, 0.0), candidate(1, 8.0, 2.0, 0.0), candidate(2, 8.0, 6.0, 0.0)};
  VerificationParams p = params();
  p.max_hypotheses = 4;
  const auto r = verifyCandidates(cands, p, [](const Candidate &, double) {return rejected();});
  EXPECT_EQ(r.runs(), 4);
  EXPECT_TRUE(r.hit_run_limit);
  EXPECT_EQ(r.verdict, VerificationVerdict::kNoValidHypothesis);
}

TEST(VerifyCandidates, TimeLimit)
{
  std::vector<Candidate> cands;
  for (int i = 0; i < 20; ++i) {
    cands.push_back(candidate(i, i, 0.0, 0.0));
  }
  VerificationParams p = params();
  p.max_time_s = 0.05;
  const auto r = verifyCandidates(cands, p, [](const Candidate &, double) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
      return rejected();
    });
  EXPECT_TRUE(r.hit_time_limit);
  EXPECT_LT(r.runs(), 20);
  EXPECT_GE(r.runs(), 1);
}

TEST(VerifyCandidates, AbortStopsBeforeTheNextRun)
{
  const std::vector<Candidate> cands{candidate(0, 2.0, 2.0, 0.0), candidate(1, 8.0, 2.0, 0.0)};
  int calls = 0;
  const auto r = verifyCandidates(
    cands, params(), [&calls](const Candidate &, double) {
      ++calls;
      return outcome(2.0, 2.0, 0.0, 0.01);
    },
    [&calls] {return calls >= 1;});
  EXPECT_EQ(r.verdict, VerificationVerdict::kAborted);
  EXPECT_EQ(calls, 1);
}

TEST(PoseWithinPrior, RadiusAndYawGate)
{
  PositionPrior prior;
  prior.xy << 0.0, 0.0;
  prior.radius = 5.0;
  prior.yaw = 0.0;
  prior.yaw_sigma = 0.5;
  EXPECT_TRUE(poseWithinPrior(Pose2{2.5, 0.0, 0.0}, prior, 3.0, 0.0));
  EXPECT_FALSE(poseWithinPrior(Pose2{5.1, 0.0, 0.0}, prior, 3.0, 0.0));
  // 3 * 0.5 rad = 86 deg: -110 deg is outside.
  EXPECT_FALSE(poseWithinPrior(Pose2{0.35, -3.03, -110.7 * kPi / 180.0}, prior, 3.0, 0.0));
  EXPECT_TRUE(poseWithinPrior(Pose2{0.35, -3.03, -80.0 * kPi / 180.0}, prior, 3.0, 0.0));
  // The gate wraps across +-pi.
  prior.yaw = kPi - 0.1;
  EXPECT_TRUE(poseWithinPrior(Pose2{0.0, 0.0, -kPi + 0.1}, prior, 3.0, 0.0));
  // The minimum gate applies when sigma * sigmas is smaller.
  prior.yaw = 0.0;
  prior.yaw_sigma = 0.01;
  EXPECT_FALSE(poseWithinPrior(Pose2{0.0, 0.0, 0.1}, prior, 3.0, 0.0));
  EXPECT_TRUE(poseWithinPrior(Pose2{0.0, 0.0, 0.1}, prior, 3.0, 0.14));
  // No yaw in the prior: only the radius counts.
  prior.yaw.reset();
  EXPECT_TRUE(poseWithinPrior(Pose2{0.0, 0.0, 3.0}, prior, 3.0, 0.0));
  EXPECT_FALSE(poseWithinPrior(Pose2{NAN, 0.0, 0.0}, prior, 3.0, 0.0));
}

// Field case (RMUL sim, robot moved 2.5 m): the SUSPECT local search adopted
// (0.35, -3.03, -110.7 deg) with mean error 0.481 although the prior was the
// last trusted pose (0, 0, 0 deg) with sigma 0.5 rad: the sweep yaws and GICP
// are not gated by the candidate filter. The refined pose must be gated too.
TEST(VerifyCandidates, PosePriorRejectsRefinedPosesOutsideThePrior)
{
  const std::vector<Candidate> cands{candidate(0, 0.5, -3.0, 0.0), candidate(1, 2.5, 0.0, 0.0)};
  const auto evaluator = [](const Candidate & c, double) {
      return c.keyframe_id == 0 ? outcome(0.35, -3.03, -110.7 * kPi / 180.0, 0.20) :
             outcome(2.53, 0.03, 0.0, 0.23);
    };
  VerificationParams p = params();
  // 0.20 vs 0.23 is a ratio of 1.15: pinned to the old 1.1 so that without the pose prior the
  // wrong pose wins on error (with the default 1.5 it would be an ambiguity instead).
  p.ambiguity_ratio = 1.1;
  // Without the pose prior the wrong pose wins on error.
  const auto ungated = verifyCandidates(cands, p, evaluator);
  ASSERT_EQ(ungated.verdict, VerificationVerdict::kAccepted);
  EXPECT_EQ(ungated.records[static_cast<std::size_t>(ungated.best_index)].candidate_index, 0);

  PositionPrior prior;
  prior.radius = 5.0;
  prior.yaw = 0.0;
  prior.yaw_sigma = 0.5;
  p.pose_prior = prior;
  const auto gated = verifyCandidates(cands, p, evaluator);
  ASSERT_EQ(gated.verdict, VerificationVerdict::kAccepted);
  const auto & best = gated.records[static_cast<std::size_t>(gated.best_index)];
  EXPECT_EQ(best.candidate_index, 1);
  EXPECT_NEAR(best.outcome.map_to_base.x, 2.53, 1e-12);
  // The gated wrong pose is recorded but marked, and is not an ambiguity rival.
  bool saw_outside = false;
  for (const auto & record : gated.records) {
    if (record.candidate_index == 0) {
      EXPECT_TRUE(record.outside_prior);
      EXPECT_FALSE(record.outcome.acceptable);
      saw_outside = true;
    }
  }
  EXPECT_TRUE(saw_outside);
  EXPECT_EQ(gated.second_index, -1);
}

TEST(VerifyCandidates, PosePriorWithEverythingOutsideFindsNothing)
{
  const std::vector<Candidate> cands{candidate(0, 0.0, 0.0, 0.0)};
  VerificationParams p = params();
  PositionPrior prior;
  prior.xy << 20.0, 0.0;
  prior.radius = 3.0;
  p.pose_prior = prior;
  const auto r = verifyCandidates(cands, p, [](const Candidate &, double) {
      return outcome(0.0, 0.0, 0.0, 0.01);
    });
  EXPECT_EQ(r.verdict, VerificationVerdict::kNoValidHypothesis);
}

}  // namespace
}  // namespace small_gicp_relocalization
