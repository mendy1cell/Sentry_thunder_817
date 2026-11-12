#pragma once

// ============================================================================
// trajectory_compensator — ROS-free port of the rm_vision rune ballistics
// compensator (T11c).
//
// Source (behavior parity, ZERO math change):
//   /home/ben/VSG/reference/rm_vision_ws/src/rm_auto_aim/rune_solver/include/rune_solver/trajectory_compensator.hpp
//
// Shared by two consumers (both carry the SAME frozen values from
// node_params.yaml /rune_solver: bullet_speed=28.0, gravity=9.8, resistance=0.01;
// all three now flow from the TrackerManager.json rune block — single authority):
//   - TrackerManager rune branch : getFlyingTime() for the prediction horizon
//     (rune_solver_node.cpp:174-178 parity)
//   - PlannerControl rune branch: compensate() for the commanded pitch
//     (rune_solver.cpp:244-251 parity, iteration_times = 30)
//
// MUST NOT (plan T11): 弹道模型参数不得改动（28 / 9.8 / 阻力系数 0.01 原值）。
// Header-only on purpose (Eigen + <cmath> only) so neither consumer needs an
// extra library.
// ============================================================================

#include <cmath>
#include <memory>
#include <string>

#include <Eigen/Dense>

namespace rune
{

class TrajectoryCompensator
{
public:
    TrajectoryCompensator() = default;
    virtual ~TrajectoryCompensator() = default;

    bool compensate(const Eigen::Vector3d &target_position, double &pitch) const noexcept
    {
        double target_height = target_position(2);
        double iterative_height = target_height;
        double impact_height = 0;
        double distance = std::sqrt(target_position(0) * target_position(0) +
                                    target_position(1) * target_position(1));
        double angle = std::atan2(target_height, distance);
        double dh = 0;
        for (int i = 0; i < iteration_times; ++i)
        {
            angle = std::atan2(iterative_height, distance);
            if (std::abs(angle) > M_PI / 2.5)
            {
                break;
            }
            impact_height = calculateTrajectory(distance, angle);
            dh = target_height - impact_height;
            if (std::abs(dh) < 0.01)
            {
                break;
            }
            iterative_height += dh;
        }
        if (std::abs(dh) > 0.01 || std::abs(angle) > M_PI / 2.5)
        {
            return false;
        }
        pitch = angle;
        return true;
    }

    virtual double getFlyingTime(const Eigen::Vector3d &target_position) const noexcept = 0;

    // velocity/iteration_times 为理想补偿分支的历史默认（生产配置恒覆盖：
    // bullet_speed=28 / iteration_times=30，权威 = TrackerManager.json rune 块；
    // 保留仅作未配置时兜底，不改值）。
    double velocity = 15.0;
    int iteration_times = 20;
    double gravity = 9.8;
    double resistance = 0.01;

protected:
    virtual double calculateTrajectory(const double x, const double angle) const noexcept = 0;
};

class IdealCompensator : public TrajectoryCompensator
{
public:
    double getFlyingTime(const Eigen::Vector3d &target_position) const noexcept override
    {
        double distance = sqrt(target_position(0) * target_position(0) +
                               target_position(1) * target_position(1));
        double angle = atan2(target_position(2), distance);
        double t = distance / (velocity * cos(angle));
        return t;
    }

protected:
    double calculateTrajectory(const double x, const double angle) const noexcept override
    {
        double t = x / (velocity * cos(angle));
        double y = velocity * sin(angle) * t - 0.5 * gravity * t * t;
        return y;
    }
};

class ResistanceCompensator : public TrajectoryCompensator
{
public:
    double getFlyingTime(const Eigen::Vector3d &target_position) const noexcept override
    {
        double r = resistance < 1e-4 ? 1e-4 : resistance;
        double distance = sqrt(target_position(0) * target_position(0) +
                               target_position(1) * target_position(1));
        double angle = atan2(target_position(2), distance);
        double t = (exp(r * distance) - 1) / (r * velocity * cos(angle));
        return t;
    }

protected:
    double calculateTrajectory(const double x, const double angle) const noexcept override
    {
        double r = resistance < 1e-4 ? 1e-4 : resistance;
        double t = (exp(r * x) - 1) / (r * velocity * cos(angle));
        double y = velocity * sin(angle) * t - 0.5 * gravity * t * t;
        return y;
    }
};

class CompensatorFactory
{
public:
    static std::unique_ptr<TrajectoryCompensator> createCompensator(const std::string &type)
    {
        if (type == "ideal")
        {
            return std::make_unique<IdealCompensator>();
        }
        else if (type == "resistance")
        {
            return std::make_unique<ResistanceCompensator>();
        }
        else
        {
            return std::make_unique<IdealCompensator>();
        }
    }

private:
    CompensatorFactory() = delete;
    ~CompensatorFactory() = delete;
};

}  // namespace rune
