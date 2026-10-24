// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.

#include "small_gicp_relocalization/scan_context.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "small_gicp_relocalization/pose2.hpp"

namespace small_gicp_relocalization
{

namespace
{
constexpr double kTwoPi = 6.28318530717958647692;
// Columns with a smaller norm count as empty.
constexpr float kEmptyNorm = 1e-9F;

void requireSameShape(const Descriptor & a, const Descriptor & b)
{
  if (a.rows() != b.rows() || a.cols() != b.cols() || a.rows() == 0 || a.cols() == 0) {
    throw std::invalid_argument("scan context descriptors must be non-empty and of equal size");
  }
}

std::vector<float> columnNorms(const Descriptor & d)
{
  std::vector<float> norms(static_cast<std::size_t>(d.cols()));
  for (Eigen::Index j = 0; j < d.cols(); ++j) {
    norms[static_cast<std::size_t>(j)] = d.col(j).norm();
  }
  return norms;
}

// Distance of one shift: query column j against candidate column (j+shift)%S.
double shiftDistance(
  const Descriptor & q, const Descriptor & c, const std::vector<float> & qn,
  const std::vector<float> & cn, int shift)
{
  const int cols = static_cast<int>(q.cols());
  double sum = 0.0;
  int used = 0;
  for (int j = 0; j < cols; ++j) {
    int k = j + shift;
    if (k >= cols) {
      k -= cols;
    }
    const float a = qn[static_cast<std::size_t>(j)];
    const float b = cn[static_cast<std::size_t>(k)];
    const bool a_empty = a < kEmptyNorm;
    const bool b_empty = b < kEmptyNorm;
    if (a_empty && b_empty) {
      continue;
    }
    ++used;
    if (a_empty || b_empty) {
      sum += 1.0;
      continue;
    }
    const double cosine = static_cast<double>(q.col(j).dot(c.col(k))) / (static_cast<double>(a) * b);
    sum += 1.0 - std::min(1.0, std::max(0.0, cosine));
  }
  if (used == 0) {
    return 1.0;
  }
  return sum / used;
}

bool isEmpty(const std::vector<float> & norms)
{
  return std::all_of(norms.begin(), norms.end(), [](float n) {return n < kEmptyNorm;});
}

}  // namespace

void validateScanContextParams(const ScanContextParams & p)
{
  if (p.num_rings < 1 || p.num_rings > 1024) {
    throw std::invalid_argument("scan context num_rings must be in [1, 1024]");
  }
  if (p.num_sectors < 2 || p.num_sectors > 4096) {
    throw std::invalid_argument("scan context num_sectors must be in [2, 4096]");
  }
  if (!std::isfinite(p.max_radius) || p.max_radius <= 0.0) {
    throw std::invalid_argument("scan context max_radius must be positive and finite");
  }
  if (!std::isfinite(p.min_height) || !std::isfinite(p.max_height) || p.min_height < 0.0 ||
    p.max_height <= p.min_height)
  {
    throw std::invalid_argument("scan context needs 0 <= min_height < max_height (finite)");
  }
  if (!std::isfinite(p.search_ratio) || p.search_ratio < 0.0 || p.search_ratio > 1.0) {
    throw std::invalid_argument("scan context search_ratio must be in [0, 1]");
  }
  if (!std::isfinite(p.ring_blur) || p.ring_blur < 0.0 || p.ring_blur > 0.5) {
    throw std::invalid_argument("scan context ring_blur must be in [0, 0.5]");
  }
}

double sectorWidth(int num_sectors)
{
  return kTwoPi / static_cast<double>(num_sectors);
}

Descriptor makeScanContext(
  const std::vector<Eigen::Vector3f> & points, const ScanContextParams & params)
{
  validateScanContextParams(params);
  Descriptor d = Descriptor::Zero(params.num_rings, params.num_sectors);
  const float min_h = static_cast<float>(params.min_height);
  const float max_h = static_cast<float>(params.max_height);
  const float max_r = static_cast<float>(params.max_radius);
  const float ring_scale = static_cast<float>(params.num_rings) / max_r;
  const float sector_scale = static_cast<float>(params.num_sectors / kTwoPi);
  const float two_pi = static_cast<float>(kTwoPi);
  for (const auto & p : points) {
    const float z = p.z();
    if (!(z >= min_h && z <= max_h)) {  // also rejects NaN
      continue;
    }
    const float r = std::hypot(p.x(), p.y());
    if (!(r < max_r)) {
      continue;
    }
    float theta = std::atan2(p.y(), p.x());
    if (theta < 0.0F) {
      theta += two_pi;
    }
    const int ring = std::min(static_cast<int>(r * ring_scale), params.num_rings - 1);
    const int sector = std::min(static_cast<int>(theta * sector_scale), params.num_sectors - 1);
    float & cell = d(ring, sector);
    cell = std::max(cell, z);
  }
  return d;
}

Descriptor blurRings(const Descriptor & d, double weight)
{
  if (!(weight >= 0.0 && weight <= 0.5)) {
    throw std::invalid_argument("ring blur weight must be in [0, 0.5]");
  }
  if (weight == 0.0 || d.rows() < 2) {
    return d;
  }
  const float w = static_cast<float>(weight);
  const Eigen::Index rows = d.rows();
  Descriptor out(rows, d.cols());
  for (Eigen::Index j = 0; j < d.cols(); ++j) {
    for (Eigen::Index i = 0; i < rows; ++i) {
      const float c = d(i, j);
      const float lo = i > 0 ? d(i - 1, j) : c;
      const float hi = i + 1 < rows ? d(i + 1, j) : c;
      out(i, j) = (1.0F - 2.0F * w) * c + w * (lo + hi);
    }
  }
  return out;
}

Eigen::VectorXf ringKey(const Descriptor & descriptor)
{
  return descriptor.rowwise().mean();
}

Eigen::VectorXf sectorKey(const Descriptor & descriptor)
{
  return descriptor.colwise().mean().transpose();
}

DistanceResult scanContextDistance(
  const Descriptor & raw_query, const Descriptor & raw_candidate, double search_ratio,
  double ring_blur)
{
  requireSameShape(raw_query, raw_candidate);
  if (!(search_ratio >= 0.0 && search_ratio <= 1.0)) {
    throw std::invalid_argument("search_ratio must be in [0, 1]");
  }
  const Descriptor query = blurRings(raw_query, ring_blur);
  const Descriptor candidate = blurRings(raw_candidate, ring_blur);
  const std::vector<float> qn = columnNorms(query);
  const std::vector<float> cn = columnNorms(candidate);
  if (isEmpty(qn) || isEmpty(cn)) {
    return DistanceResult{1.0, 0};
  }
  const int cols = static_cast<int>(query.cols());

  // Coarse alignment: shift that minimises the squared sector-key difference.
  const Eigen::VectorXf qk = sectorKey(query);
  const Eigen::VectorXf ck = sectorKey(candidate);
  int coarse = 0;
  float best_key = std::numeric_limits<float>::infinity();
  for (int shift = 0; shift < cols; ++shift) {
    float acc = 0.0F;
    for (int j = 0; j < cols; ++j) {
      const int k = (j + shift) % cols;
      const float diff = qk[j] - ck[k];
      acc += diff * diff;
    }
    if (acc < best_key) {
      best_key = acc;
      coarse = shift;
    }
  }

  // Fine search around the coarse shift.
  const int window = std::min(
    cols / 2, static_cast<int>(std::ceil(search_ratio * static_cast<double>(cols))));
  DistanceResult best{std::numeric_limits<double>::infinity(), coarse};
  for (int offset = -window; offset <= window; ++offset) {
    const int shift = ((coarse + offset) % cols + cols) % cols;
    const double dist = shiftDistance(query, candidate, qn, cn, shift);
    if (dist < best.distance) {
      best = DistanceResult{dist, shift};
    }
  }
  return best;
}

DistanceResult scanContextDistanceFull(
  const Descriptor & raw_query, const Descriptor & raw_candidate, double ring_blur)
{
  requireSameShape(raw_query, raw_candidate);
  const Descriptor query = blurRings(raw_query, ring_blur);
  const Descriptor candidate = blurRings(raw_candidate, ring_blur);
  const std::vector<float> qn = columnNorms(query);
  const std::vector<float> cn = columnNorms(candidate);
  if (isEmpty(qn) || isEmpty(cn)) {
    return DistanceResult{1.0, 0};
  }
  const int cols = static_cast<int>(query.cols());
  DistanceResult best{std::numeric_limits<double>::infinity(), 0};
  for (int shift = 0; shift < cols; ++shift) {
    const double dist = shiftDistance(query, candidate, qn, cn, shift);
    if (dist < best.distance) {
      best = DistanceResult{dist, shift};
    }
  }
  return best;
}

double yawFromShift(int shift, int num_sectors)
{
  return wrapAngle(static_cast<double>(shift) * sectorWidth(num_sectors));
}

}  // namespace small_gicp_relocalization
