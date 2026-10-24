// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#ifndef SMALL_GICP_RELOCALIZATION__SCAN_CONTEXT_HPP_
#define SMALL_GICP_RELOCALIZATION__SCAN_CONTEXT_HPP_

#include <vector>

#include <Eigen/Core>

namespace small_gicp_relocalization
{

// Scan Context style polar descriptor for global relocalization (own
// implementation of the published idea; no third-party code).
//
// Input points are relative to the robot: x / y are the planar offset from the
// robot, z is the height ABOVE GROUND (base_link sits on the ground plane, so
// z in the base_link frame is already the height above ground). The yaw of the
// point frame is arbitrary, the frame only has to be gravity aligned.
//
// Polar convention (used everywhere in this package):
//   azimuth theta = atan2(y, x) wrapped to [0, 2*pi), counter-clockwise,
//   sector = floor(theta / (2*pi / num_sectors)),
//   ring   = floor(r / max_radius * num_rings), r = hypot(x, y).
//
// Yaw convention (the crucial one): a descriptor built from a yaw-0 map-frame
// virtual scan is the "candidate". A descriptor built from the real scan in
// the robot frame is the "query". If the robot has map yaw psi, the query is
// the candidate rotated by -psi, and
//   scanContextDistance(query, candidate).shift * 2*pi / num_sectors == psi
// (see yawFromShift). `shift` is defined by: query column j matches candidate
// column (j + shift) mod num_sectors. Rotating a cloud by +theta about the
// origin therefore yields shift * 2*pi / num_sectors == -theta.
struct ScanContextParams
{
  int num_rings{40};
  int num_sectors{90};
  // Points at or beyond this planar range are ignored [m].
  double max_radius{40.0};
  // Points lower than this above ground are ignored so the floor does not
  // contribute [m].
  double min_height{0.15};
  // Points higher than this above ground are ignored [m].
  double max_height{3.0};
  // Fraction of the sectors searched on each side of the sector-key coarse
  // alignment during the fine shift search.
  double search_ratio{0.1};
  // Weight of each of the two ring neighbours when the distance compares
  // columns ([0, 0.5]; 0 = off). Without it a feature that falls into the
  // neighbouring ring after a small position change (one-hot columns in
  // adjacent rings have cosine 0) counts as a complete mismatch.
  double ring_blur{0.25};
};

// rings x sectors; each cell is the maximum height above ground of the points
// in that polar cell, 0 means empty.
using Descriptor = Eigen::MatrixXf;

struct DistanceResult
{
  // Mean column-wise cosine distance of the best shift, in [0, 1].
  double distance{1.0};
  // Best column shift in [0, num_sectors), see ScanContextParams.
  int shift{0};
};

// Throws std::invalid_argument when the parameters are unusable (non-positive
// sizes, non-finite or non-positive radius, inverted height band, ...).
void validateScanContextParams(const ScanContextParams & params);

// Builds the descriptor. Points outside the height band or the radius, and
// non-finite points, are skipped. An empty / fully filtered cloud gives an
// all-zero descriptor.
Descriptor makeScanContext(
  const std::vector<Eigen::Vector3f> & points, const ScanContextParams & params);

// Row means (num_rings), rotation invariant.
Eigen::VectorXf ringKey(const Descriptor & descriptor);
// Column means (num_sectors); a circular shift of the descriptor shifts it too.
Eigen::VectorXf sectorKey(const Descriptor & descriptor);

// Smooths along the rings: out(i, j) = (1 - 2 w) d(i, j) + w (d(i-1, j) +
// d(i+1, j)), a missing neighbour at the first / last ring is replaced by d(i, j).
// w in [0, 0.5]; empty columns stay empty.
Descriptor blurRings(const Descriptor & descriptor, double weight);

// Column-wise cosine distance with the best circular column shift. The shift
// is coarsely aligned with the sector keys and then refined over
// +-ceil(search_ratio * num_sectors) sectors around it. The columns are
// compared after blurRings(., ring_blur).
// Columns empty in both descriptors are ignored; a column empty in only one of
// them counts as distance 1; if no column is occupied in either descriptor,
// or one descriptor is empty, the distance is 1 (no information).
// Throws std::invalid_argument on a size mismatch or search_ratio outside
// [0, 1].
DistanceResult scanContextDistance(
  const Descriptor & query, const Descriptor & candidate, double search_ratio,
  double ring_blur = 0.0);

// Same distance, but every one of the num_sectors shifts is evaluated
// (reference implementation, used by tests).
DistanceResult scanContextDistanceFull(
  const Descriptor & query, const Descriptor & candidate, double ring_blur = 0.0);

// Robot yaw in the map frame [rad, (-pi, pi]] for a shift returned by the
// distance functions (candidate = yaw-0 map-frame scan, query = robot-frame
// scan). Shifts above num_sectors / 2 are mapped to negative yaw.
double yawFromShift(int shift, int num_sectors);

// Width of one sector [rad].
double sectorWidth(int num_sectors);

}  // namespace small_gicp_relocalization

#endif  // SMALL_GICP_RELOCALIZATION__SCAN_CONTEXT_HPP_
