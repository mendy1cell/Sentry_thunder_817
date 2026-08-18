// Curve Fitter using Ceres optimization
// Adapted from FYT2024_vision rune_solver

#ifndef RUNE_SOLVER_CURVE_FITTER_HPP_
#define RUNE_SOLVER_CURVE_FITTER_HPP_

#include <array>
#include <deque>
#include <future>
#include <string>

#include <ceres/ceres.h>

#include "rune_solver/types.hpp"

namespace rm_rune {

class CurveFitter {
public:
  explicit CurveFitter(const MotionType &t)
      : type_(t), fitting_future_(nullptr) {
    fitting_param_ = {1.045, 0, 0, 0, 0};
    direction_ = Direction::UNKNOWN;
  };

  double predict(double time);
  void update(double time, double angle);
  void reset();
  bool statusVerified();
  void setType(const MotionType &t);
  void setAutoTypeDetermined(bool auto_type_determined);
  MotionType getType() const;
  std::string getDebugText();

private:
  void fitDoubleCurve();
  void fitCurve();

  MotionType type_;
  bool is_static_ = false;
  bool auto_type_determined_ = false;
  int direction_;

  static constexpr int QUEUE_UPPER_LIMIT = 500;
  static constexpr int QUEUE_LOWER_LIMIT = 50;
  struct Data {
    double time;
    double angle;
  };
  std::deque<Data> data_history_queue_;

  std::array<double, 5> fitting_param_;
  std::unique_ptr<std::future<void>> fitting_future_;

private:
  struct BigRuneFittingCost {
    BigRuneFittingCost(double x, double y, int m)
        : x_(x), y_(y), mov_(static_cast<double>(m)) {}
    template <typename T> bool operator()(const T *const p, T *residual) const {
      residual[0] = y_ - BIG_RUNE_CURVE(x_, p[0], p[1], p[2], p[3], p[4], mov_);
      return true;
    }

    const double x_, y_;
    const double mov_;
  };

  struct SmallRuneFittingCost {
    SmallRuneFittingCost(double x, double y, int m)
        : x_(x), y_(y), mov_(static_cast<double>(m)) {}
    template <typename T> bool operator()(const T *const p, T *residual) const {
      residual[0] = y_ - SMALL_RUNE_CURVE(x_, p[0], p[1], p[2], mov_);
      return true;
    }

    const double x_, y_;
    const double mov_;
  };
};
} // namespace rm_rune
#endif // RUNE_SOLVER_CURVE_FITTER_HPP_
