// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#ifndef SMALL_GICP_RELOCALIZATION__GLOBAL_RELOC_HPP_
#define SMALL_GICP_RELOCALIZATION__GLOBAL_RELOC_HPP_

#include <cstddef>
#include <functional>
#include <limits>
#include <optional>
#include <vector>

#include <Eigen/Geometry>

#include "small_gicp_relocalization/descriptor_search.hpp"
#include "small_gicp_relocalization/pose2.hpp"

namespace small_gicp_relocalization
{

// Parameters of the global relocalization (Scan Context candidates verified by
// GICP). Declared as `global_reloc.*` by declareGlobalRelocParams().
struct GlobalRelocParams
{
  // Rolling buffer of recent registered clouds that forms the query scan [s].
  double query_accumulation_s = 1.0;
  // Highest-point voxel of the query cloud [m].
  double query_voxel_size = 0.2;
  // A query cloud with fewer points (after the voxel filter) is not searched.
  int min_query_points = 200;

  // Pause between two automatic searches while LOST / SUSPECT / INITIALIZING.
  double retry_period_s = 2.0;
  // INITIALIZING without seed: the init_pose alignment gets this long before
  // the global search starts.
  double init_timeout_s = 3.0;

  // Spawn prior as PositionPrior (INITIALIZING after the spawn seed was
  // dropped): radius [m] and yaw sigma [rad].
  double spawn_prior_radius = 3.0;
  double spawn_prior_yaw_sigma = 0.3;
  // SUSPECT: PositionPrior around the last trusted map->base.
  double suspect_radius = 5.0;
  double suspect_yaw_sigma = 0.5;
  // Best unrestricted candidates appended to the local ones in SUSPECT.
  // 0: SUSPECT searches only near the last trusted pose. Unrestricted
  // candidates re-introduce the twin pose of a point-symmetric arena (RMUL).
  int suspect_global_fallback_candidates = 0;
  // LOST: the automatic search is first restricted to a PositionPrior around
  // the last trusted map->base (radius [m], no yaw prior), refined poses gated
  // with the pose prior gate like SUSPECT local. A place and its point
  // symmetric twin are told apart by distance only when the twin is outside
  // this radius; inside, both rival and the search is refused as ambiguous.
  double lost_radius = 8.0;
  // The unrestricted search (whole map, no prior) starts only after the node
  // was this long [s] in LOST and the restricted search ended without an
  // accepted pose and without being ambiguous. Without a last trusted pose the
  // unrestricted search runs at once.
  double lost_unrestricted_after_s = 5.0;

  // Candidate search (SearchParams). top_k counts distinct places: the search
  // looks at kCandidatePoolFactor * top_k descriptors and keeps the best ones
  // that are not within candidate_nms_radius [m] of a better one (<= 0: off),
  // else the neighbours of one place could fill the list and hide a second,
  // equally good place (the mirror twin in a symmetric arena).
  SearchParams search;
  double candidate_nms_radius = 1.5;

  // Verification.
  // A hypothesis counts only if at least this fraction of the (voxelized)
  // query points has a correspondence in the map. A wrong place often aligns
  // the walls well (low mean error) but leaves a good part of the scan
  // unexplained.
  double min_inlier_ratio = 0.7;
  int sweep_count = 6;
  int max_hypotheses = 60;
  double max_time_s = 3.0;
  // Mean error that ends the search early. <= 0: 0.6 * the node's
  // max_registration_mean_error (resolved by the node).
  double early_accept_mean_error = 0.0;
  // Acceptance limit on the mean error of the winning hypothesis [m]. Global
  // acceptance has to be stricter than tracking: a tracking observation only
  // has to agree with an estimate that is already trusted (gate
  // max_registration_mean_error), while a search adopts a pose out of nothing
  // and a wrong place (a partial overlap of the walls) can fit at 0.4 - 0.5 m
  // where the true pose fits at the steady state value. The default 0.35 sits
  // clearly below the 0.5 tracking gate of hero_normalized.yaml and above the
  // 0.23 - 0.25 steady state error of the RMUL prior map. It depends on the
  // map and the sensor and must be calibrated per map: take the mean error
  // logged by "GICP accepted" while tracking on the true pose, and put this
  // limit about 1.4x above it (and below max_registration_mean_error; the node
  // warns at startup otherwise). A search whose best verified hypothesis is
  // above it fails; the early exit never uses a larger value.
  double max_accept_mean_error = 0.35;
  // The second best pose (different by more than the distance / yaw below)
  // within this factor of the best mean error makes the search ambiguous.
  // Field evidence (RMUL, point symmetric arena, real LIO scans): the true pose
  // fits at 0.24 and its twin at 0.1798, a ratio of 1.33, so mean_error cannot
  // rank a place against its twin within 10 %. Earlier twin pairs were 1.004 and
  // 1.05. 1.5 refuses such pairs; a rival 1.5x worse or more is not a rival.
  double ambiguity_ratio = 1.5;
  double ambiguity_distance_m = 1.0;
  double ambiguity_yaw_rad = 0.3490658503988659;  // 20 deg

  // Threads of the GICP runs of the worker (the registration timer keeps its
  // own num_threads).
  int num_threads = 2;
};

constexpr int kCandidatePoolFactor = 8;

// How the automatic LOST search of the current LOST episode went so far.
enum class LostPhase
{
  kNotTried,            // no automatic LOST search finished yet
  kRestrictedFailed,    // the restricted search ended without a pose (not ambiguous)
  kRestrictedAmbiguous, // the restricted search found rivals: a bigger search is worse
  kUnrestricted         // the unrestricted search was tried
};

enum class LostSearchChoice
{
  kRestricted,    // PositionPrior(last trusted map->base, lost_radius), pose prior gate
  kUnrestricted   // whole map, no prior
};

// Which search the automatic LOST trigger runs next.
//  - no last trusted pose: unrestricted at once (nothing to restrict to);
//  - restricted not tried yet, or it was ambiguous: restricted (ambiguous results
//    never escalate: the unrestricted search would only have more rivals; the
//    restricted one is retried on the normal retry period);
//  - restricted failed otherwise: restricted again until the node was
//    `unrestricted_after_s` in LOST, then unrestricted for the rest of the episode.
LostSearchChoice chooseLostSearch(
  bool has_last_trusted, LostPhase phase, double time_in_lost_s, double unrestricted_after_s);

// Greedy non-maximum suppression over candidates sorted best first: a
// candidate is dropped when an earlier kept one is within `radius` (planar).
// At most `max_count` are kept.
std::vector<Candidate> suppressNearbyCandidates(
  const std::vector<Candidate> & sorted, double radius, std::size_t max_count);

// Height of base_link above the floor of the bundle [m], the vertical reference
// that makes query and bundle descriptors comparable.
//
// A bundle descriptor stores heights above the FLOOR (the builder shifts z so
// that `bundle_ground_z` becomes 0). The query cloud is built relative to
// base_link (z = p_odom.z - t_ob.z), and base_link sits at `map_ground_z` in
// the map frame (the z that constrain_to_ground enforces and that candidate
// poses are placed at). base_link is therefore `map_ground_z - bundle_ground_z`
// above the floor, and every query height has to be raised by that amount.
// With base_link exactly on the floor (or equal values) the offset is 0, and a
// bundle written by an older build_map_bundle stays valid (same format).
double baseHeightAboveGround(double map_ground_z, double bundle_ground_z);

// Query cloud for the Scan Context descriptor.
//
// `points_odom` are points of the registered cloud in the (gravity aligned)
// odom frame, `odom_to_base` the pose of the gravity aligned base frame in odom.
// Returns p_q = Rz(-yaw_ob) * (p - t_ob) in x / y and
// z = p.z - t_ob.z + height_offset, so z is the height above the floor when
// `height_offset` is baseHeightAboveGround() (the default 0 means base_link is
// on the floor). Points farther than `max_radius` (planar) are dropped; the
// rest is reduced to the highest point per `voxel` voxel (voxel <= 0: no
// reduction).
std::vector<Eigen::Vector3f> buildQueryPoints(
  const std::vector<Eigen::Vector3f> & points_odom, const Eigen::Isometry3d & odom_to_base,
  double max_radius, double voxel, double height_offset = 0.0);

// Outcome of one GICP run from a (candidate, yaw) hypothesis.
struct HypothesisOutcome
{
  // Quality gates and correction limits passed, but the observation may be
  // rank deficient. Such a hypothesis cannot win, but it explains the scan
  // and so counts as a rival in the ambiguity check (else the true place
  // could be invisible to it just because its Hessian is weak).
  bool plausible = false;
  // plausible and full rank: may be accepted.
  bool acceptable = false;
  double mean_error = 0.0;
  std::size_t inliers = 0;
  // Refined planar map->base pose.
  Pose2 map_to_base;
};

struct VerificationParams
{
  int sweep_count = 6;
  int max_hypotheses = 60;
  double max_time_s = 3.0;
  double early_accept_mean_error = 0.3;
  std::size_t early_accept_min_inliers = 200;
  // The best hypothesis must have at most this mean error (else
  // kAboveMaxError). The default accepts everything.
  double max_accept_mean_error = std::numeric_limits<double>::infinity();
  // Same default as GlobalRelocParams::ambiguity_ratio (see there).
  double ambiguity_ratio = 1.5;
  double ambiguity_distance_m = 1.0;
  double ambiguity_yaw_rad = 0.3490658503988659;
  // The search prior, applied to the REFINED pose of every hypothesis. The
  // candidate filter only gates the descriptor yaw seed; the sweep yaws and
  // GICP can land anywhere, so without this a local search could adopt a
  // pose far outside its prior (field case: yaw -110 deg accepted with a
  // prior of 0 deg +- 86 deg). A hypothesis outside the prior can neither win
  // nor rival: the prior is what disambiguates a symmetric arena.
  std::optional<PositionPrior> pose_prior;
  double pose_prior_yaw_gate_sigmas = 3.0;
  // Lower bound of the yaw gate [rad] (the candidate filter uses 2 sectors).
  double pose_prior_min_yaw_gate = 0.0;
};

// True if `pose` lies within `prior.radius` of `prior.xy` and, when the prior
// has a yaw, within max(yaw_gate_sigmas * yaw_sigma, min_yaw_gate) of it.
bool poseWithinPrior(
  const Pose2 & pose, const PositionPrior & prior, double yaw_gate_sigmas, double min_yaw_gate);

struct HypothesisRecord
{
  int candidate_index = 0;
  double yaw_guess = 0.0;
  HypothesisOutcome outcome;
  // The refined pose fell outside VerificationParams::pose_prior; the outcome
  // was then marked neither plausible nor acceptable.
  bool outside_prior = false;
};

enum class VerificationVerdict
{
  kAccepted,
  kAmbiguous,
  // The best acceptable hypothesis has a mean error above
  // VerificationParams::max_accept_mean_error: nothing is good enough.
  kAboveMaxError,
  kNoValidHypothesis,
  kNoCandidates,
  kAborted
};

const char * toString(VerificationVerdict verdict);

struct VerificationResult
{
  VerificationVerdict verdict = VerificationVerdict::kNoCandidates;
  // Indices into `records`; -1: none. second_index is the ambiguity partner.
  // best_index is also set for kAboveMaxError (the rejected best).
  int best_index = -1;
  int second_index = -1;
  std::vector<HypothesisRecord> records;
  bool early_exit = false;
  bool hit_run_limit = false;
  bool hit_time_limit = false;
  double elapsed_s = 0.0;

  int runs() const {return static_cast<int>(records.size());}
};

using HypothesisEvaluator = std::function<HypothesisOutcome(const Candidate &, double yaw)>;

// Runs the evaluator over the hypotheses of the candidates (in the order
// given) and picks the answer.
//
// Pass 1 evaluates the descriptor yaw (yawHypotheses()[0]) of every candidate.
// Pass 2 evaluates the sweep yaws, candidate by candidate. The search ends
// when `max_hypotheses` runs were made or `max_time_s` passed. Pass 2 is
// skipped and a running pass 2 stops as soon as the best acceptable hypothesis
// has mean_error < early_accept_mean_error and at least
// early_accept_min_inliers (the other candidates' pass 1 hypotheses still
// run: they are what the ambiguity check needs).
//
// Best: acceptable hypothesis with the lowest mean error; ties go to more
// inliers, then to the earlier record. A best above max_accept_mean_error ends
// the search with kAboveMaxError (checked before the ambiguity). Ambiguous: an acceptable or plausible
// hypothesis (also one with a lower mean error than the best, if it is rank
// deficient) whose pose differs from the best by more than
// ambiguity_distance_m or ambiguity_yaw_rad has a mean error <=
// ambiguity_ratio * best. `should_abort` is polled before every run
// (kAborted).
VerificationResult verifyCandidates(
  const std::vector<Candidate> & candidates, const VerificationParams & params,
  const HypothesisEvaluator & evaluator, const std::function<bool()> & should_abort = {});

}  // namespace small_gicp_relocalization

#endif  // SMALL_GICP_RELOCALIZATION__GLOBAL_RELOC_HPP_
