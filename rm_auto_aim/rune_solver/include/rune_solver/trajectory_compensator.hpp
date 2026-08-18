// Trajectory Compensator - bullet drop compensation
// Adapted from FYT2024_vision rm_utils

#ifndef RUNE_SOLVER_TRAJECTORY_COMPENSATOR_HPP_
#define RUNE_SOLVER_TRAJECTORY_COMPENSATOR_HPP_

#include <Eigen/Dense>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

namespace rm_rune {

class TrajectoryCompensator {
public:
  TrajectoryCompensator() = default;
  virtual ~TrajectoryCompensator() = default;

  bool compensate(const Eigen::Vector3d &target_position,
                  double &pitch) const noexcept {
    double target_height = target_position(2);
    double iterative_height = target_height;
    double impact_height = 0;
    double distance = std::sqrt(target_position(0) * target_position(0) +
                                target_position(1) * target_position(1));
    double angle = std::atan2(target_height, distance);
    double dh = 0;
    for (int i = 0; i < iteration_times; ++i) {
      angle = std::atan2(iterative_height, distance);
      if (std::abs(angle) > M_PI / 2.5) {
        break;
      }
      impact_height = calculateTrajectory(distance, angle);
      dh = target_height - impact_height;
      if (std::abs(dh) < 0.01) {
        break;
      }
      iterative_height += dh;
    }
    if (std::abs(dh) > 0.01 || std::abs(angle) > M_PI / 2.5) {
      return false;
    }
    pitch = angle;
    return true;
  }

  virtual double
  getFlyingTime(const Eigen::Vector3d &target_position) const noexcept = 0;

  double velocity = 15.0;
  int iteration_times = 20;
  double gravity = 9.8;
  double resistance = 0.01;

protected:
  virtual double calculateTrajectory(const double x,
                                     const double angle) const noexcept = 0;
};

class IdealCompensator : public TrajectoryCompensator {
public:
  double getFlyingTime(
      const Eigen::Vector3d &target_position) const noexcept override {
    double distance = sqrt(target_position(0) * target_position(0) +
                           target_position(1) * target_position(1));
    double angle = atan2(target_position(2), distance);
    double t = distance / (velocity * cos(angle));
    return t;
  }

protected:
  double calculateTrajectory(const double x,
                             const double angle) const noexcept override {
    double t = x / (velocity * cos(angle));
    double y = velocity * sin(angle) * t - 0.5 * gravity * t * t;
    return y;
  }
};

class ResistanceCompensator : public TrajectoryCompensator {
public:
  double getFlyingTime(
      const Eigen::Vector3d &target_position) const noexcept override {
    double r = resistance < 1e-4 ? 1e-4 : resistance;
    double distance = sqrt(target_position(0) * target_position(0) +
                           target_position(1) * target_position(1));
    double angle = atan2(target_position(2), distance);
    double t = (exp(r * distance) - 1) / (r * velocity * cos(angle));
    return t;
  }

protected:
  double calculateTrajectory(const double x,
                             const double angle) const noexcept override {
    double r = resistance < 1e-4 ? 1e-4 : resistance;
    double t = (exp(r * x) - 1) / (r * velocity * cos(angle));
    double y = velocity * sin(angle) * t - 0.5 * gravity * t * t;
    return y;
  }
};

class CompensatorFactory {
public:
  static std::unique_ptr<TrajectoryCompensator>
  createCompensator(const std::string &type) {
    if (type == "ideal") {
      return std::make_unique<IdealCompensator>();
    } else if (type == "resistance") {
      return std::make_unique<ResistanceCompensator>();
    } else {
      return std::make_unique<IdealCompensator>();
    }
  }

private:
  CompensatorFactory() = delete;
  ~CompensatorFactory() = delete;
};

} // namespace rm_rune
#endif // RUNE_SOLVER_TRAJECTORY_COMPENSATOR_HPP_
