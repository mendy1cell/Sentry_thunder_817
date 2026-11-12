// curve_fitter — see header for the contract and source map.
//
// Source (behavior parity, ZERO math change):
//   /home/ben/VSG/reference/rm_vision_ws/src/rm_auto_aim/rune_solver/src/curve_fitter.cpp

#include "tracker_manager/curve_fitter.hpp"

#include <algorithm>
#include <cmath>

namespace tracker_manager
{

void CurveFitter::fitDoubleCurve()
{
    if (is_static_) {
        type_ = MotionType::SMALL;
        return;
    }

    ceres::Problem small_fitting_problem;
    ceres::Problem big_fitting_problem;

    std::array<double, 5> small_param;
    std::array<double, 5> big_param;

    switch (type_) {
        case MotionType::UNKNOWN: {
            small_param = {1.045, 0, 0, 0, 0};
            big_param = {0.9125, 1.942, 2.090 - 0.9125, 0, 0};
            break;
        }
        case MotionType::BIG: {
            small_param = {1.045, 0, 0, 0, 0};
            big_param = fitting_param_;
            break;
        }
        case MotionType::SMALL: {
            small_param = fitting_param_;
            big_param = {0.9125, 1.942, 2.090 - 0.9125, 0, 0};
            break;
        }
    }

    double * big_param_ptr = big_param.data();
    double * small_param_ptr = small_param.data();
    std::for_each(
        data_history_queue_.begin(), data_history_queue_.end(), [&](const auto & data) {
            small_fitting_problem.AddResidualBlock(
                new ceres::AutoDiffCostFunction<CurveFitter::SmallRuneFittingCost, 1, 3>(
                    new SmallRuneFittingCost(data.time, data.angle, direction_)),
                new ceres::CauchyLoss(0.5), small_param_ptr);

            big_fitting_problem.AddResidualBlock(
                new ceres::AutoDiffCostFunction<CurveFitter::BigRuneFittingCost, 1, 5>(
                    new BigRuneFittingCost(data.time, data.angle, direction_)),
                new ceres::CauchyLoss(0.5), big_param_ptr);
        });

    big_fitting_problem.SetParameterLowerBound(big_param_ptr, 0, 0.780 * 0.5);
    big_fitting_problem.SetParameterUpperBound(big_param_ptr, 0, 1.045 * 1.5);
    big_fitting_problem.SetParameterLowerBound(big_param_ptr, 1, 1.884 * 0.5);
    big_fitting_problem.SetParameterUpperBound(big_param_ptr, 1, 2.000 * 1.5);
    big_fitting_problem.SetParameterLowerBound(big_param_ptr, 2, (2.090 - 1.045) * 0.5);
    big_fitting_problem.SetParameterUpperBound(big_param_ptr, 2, (2.090 - 0.780) * 1.5);
    small_fitting_problem.SetParameterLowerBound(small_param_ptr, 0, 1.045 * 0.5);
    small_fitting_problem.SetParameterUpperBound(small_param_ptr, 0, 1.045 * 1.5);

    ceres::Solver::Options options;
    options.linear_solver_type = ceres::DENSE_QR;
    ceres::Solver::Summary small_summary;
    ceres::Solver::Summary big_summary;

    ceres::Solve(options, &small_fitting_problem, &small_summary);
    ceres::Solve(options, &big_fitting_problem, &big_summary);

    const double small_cost = small_summary.final_cost;
    const double big_cost = big_summary.final_cost;
    if (small_cost < big_cost) {
        fitting_param_ = small_param;
        type_ = MotionType::SMALL;
    } else {
        fitting_param_ = big_param;
        type_ = MotionType::BIG;
    }
}

void CurveFitter::fitCurve()
{
    if (is_static_) {
        return;
    }

    ceres::Problem problem;

    std::array<double, 5> temp_param = fitting_param_;

    if (type_ == MotionType::BIG) {
        temp_param = {0.9125, 1.942, 2.090 - 0.9125, 0, 0};
    } else if (type_ == MotionType::SMALL) {
        temp_param = {1.045, 0, 0, 0, 0};
    }

    double * param_ptr = temp_param.data();

    std::for_each(
        data_history_queue_.begin(), data_history_queue_.end(), [&](const auto & data) {
            if (type_ == MotionType::BIG) {
                problem.AddResidualBlock(
                    new ceres::AutoDiffCostFunction<CurveFitter::BigRuneFittingCost, 1, 5>(
                        new BigRuneFittingCost(data.time, data.angle, direction_)),
                    new ceres::CauchyLoss(0.5), param_ptr);
            } else if (type_ == MotionType::SMALL) {
                problem.AddResidualBlock(
                    new ceres::AutoDiffCostFunction<CurveFitter::SmallRuneFittingCost, 1, 3>(
                        new SmallRuneFittingCost(data.time, data.angle, direction_)),
                    new ceres::CauchyLoss(0.5), param_ptr);
            }
        });

    if (type_ == MotionType::BIG) {
        problem.SetParameterLowerBound(param_ptr, 0, 0.780 * 0.5);
        problem.SetParameterUpperBound(param_ptr, 0, 1.045 * 1.5);
        problem.SetParameterLowerBound(param_ptr, 1, 1.884 * 0.5);
        problem.SetParameterUpperBound(param_ptr, 1, 2.000 * 1.5);
        problem.SetParameterLowerBound(param_ptr, 2, (2.090 - 1.045) * 0.5);
        problem.SetParameterUpperBound(param_ptr, 2, (2.090 - 0.780) * 1.5);
    } else if (type_ == MotionType::SMALL) {
        problem.SetParameterLowerBound(param_ptr, 0, 1.045 * 0.5);
        problem.SetParameterUpperBound(param_ptr, 0, 1.045 * 1.5);
    }

    ceres::Solver::Options options;
    options.linear_solver_type = ceres::DENSE_QR;
    ceres::Solver::Summary summary;
    ceres::Solve(options, &problem, &summary);

    fitting_param_ = temp_param;
}

double CurveFitter::predict(double current_time)
{
    if (is_static_) {
        return data_history_queue_.back().angle;
    }

    double pred_angle = 0;
    if (type_ == MotionType::BIG) {
        pred_angle = BIG_RUNE_CURVE(
            current_time, fitting_param_[0], fitting_param_[1], fitting_param_[2],
            fitting_param_[3], fitting_param_[4], direction_);
    } else if (type_ == MotionType::SMALL) {
        pred_angle = SMALL_RUNE_CURVE(
            current_time, fitting_param_[0], fitting_param_[1], fitting_param_[2], direction_);
    }

    return pred_angle;
}

void CurveFitter::reset()
{
    type_ = MotionType::UNKNOWN;
    direction_ = Direction::UNKNOWN;
    fitted_ = false;
    data_history_queue_.clear();
}

void CurveFitter::setType(const MotionType & t)
{
    if (type_ == t || auto_type_determined_) {
        return;
    }

    type_ = t;
    if (t == MotionType::BIG) {
        fitting_param_ = {0.9125, 1.942, 2.090 - 0.9125, 0, 0};
    } else if (t == MotionType::SMALL) {
        fitting_param_ = {1.045, 0, 0, 0, 0};
    }
}

void CurveFitter::setAutoTypeDetermined(bool auto_type_determined)
{
    auto_type_determined_ = auto_type_determined;
}

void CurveFitter::update(double time, double angle)
{
    data_history_queue_.emplace_back(Data{.time = time, .angle = angle});

    if (data_history_queue_.size() < QUEUE_LOWER_LIMIT) {
        return;
    }

    if (data_history_queue_.size() > QUEUE_UPPER_LIMIT) {
        data_history_queue_.pop_front();
    }

    const double angle_diff = data_history_queue_.back().angle - data_history_queue_.front().angle;
    if (std::abs(angle_diff) < 2 * CV_PI / 180) {
        is_static_ = true;
        data_history_queue_.pop_front();
    } else {
        is_static_ = false;
    }

    direction_ = static_cast<int>(angle_diff < 0 ? Direction::CLOCKWISE
                                                 : Direction::ANTI_CLOCKWISE);

    if (auto_type_determined_) {
        fitDoubleCurve();
    } else {
        fitCurve();
    }
    fitted_ = true;
}

bool CurveFitter::statusVerified()
{
    if (type_ == MotionType::UNKNOWN || direction_ == Direction::UNKNOWN || !fitted_) {
        return false;
    }
    return true;
}

}  // namespace tracker_manager
