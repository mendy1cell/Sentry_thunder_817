#pragma once
// ============================================================================
// curve_fitter — ROS-free port of the rm_vision rune angle-vs-time curve
// fitter (Ceres). Behavior parity, ZERO math change.
//
// Source: /home/ben/VSG/reference/rm_vision_ws/src/rm_auto_aim/rune_solver/
//   src/curve_fitter.cpp + include/rune_solver/curve_fitter.hpp
//
// Deliberate deviation (mechanics only, zero math change): the source runs the
// fitting on std::async background threads guarded by fitting_future_ (a
// "don't overlap fits" guard for its 250 Hz publish timer). This port fits
// SYNCHRONOUSLY inside update() — the framework tracker consumes one nn_front
// frame per process() (~camera rate) with no 250 Hz timer, so the async
// decoupling is unnecessary. The residual blocks, Cauchy loss, parameter
// bounds, auto big/small double-fit selection, static detection and direction
// handling are all byte-for-byte the source logic.
// ============================================================================

#include <array>
#include <deque>
#include <string>

#include <ceres/ceres.h>

#include "tracker_manager/rune_types.hpp"

namespace tracker_manager
{

class CurveFitter
{
public:
    explicit CurveFitter(const MotionType & t) : type_(t)
    {
        fitting_param_ = {1.045, 0, 0, 0, 0};
        direction_ = Direction::UNKNOWN;
    }

    double predict(double current_time);
    void update(double time, double angle);
    void reset();
    bool statusVerified();
    void setType(const MotionType & t);
    void setAutoTypeDetermined(bool auto_type_determined);
    MotionType getType() const { return type_; }

private:
    void fitDoubleCurve();
    void fitCurve();

    MotionType type_;
    bool is_static_ = false;
    bool auto_type_determined_ = false;
    int direction_;
    bool fitted_ = false;  // replaces fitting_future_ != nullptr (sync port)

    static constexpr int QUEUE_UPPER_LIMIT = 500;
    static constexpr int QUEUE_LOWER_LIMIT = 50;
    struct Data
    {
        double time;
        double angle;
    };
    std::deque<Data> data_history_queue_;

    std::array<double, 5> fitting_param_;

private:
    struct BigRuneFittingCost
    {
        BigRuneFittingCost(double x, double y, int m) : x_(x), y_(y), mov_(static_cast<double>(m)) {}
        template <typename T>
        bool operator()(const T * const p, T * residual) const
        {
            residual[0] = y_ - BIG_RUNE_CURVE(x_, p[0], p[1], p[2], p[3], p[4], mov_);
            return true;
        }
        const double x_, y_;
        const double mov_;
    };

    struct SmallRuneFittingCost
    {
        SmallRuneFittingCost(double x, double y, int m) : x_(x), y_(y), mov_(static_cast<double>(m)) {}
        template <typename T>
        bool operator()(const T * const p, T * residual) const
        {
            residual[0] = y_ - SMALL_RUNE_CURVE(x_, p[0], p[1], p[2], mov_);
            return true;
        }
        const double x_, y_;
        const double mov_;
    };
};

}  // namespace tracker_manager
