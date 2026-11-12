#pragma once
// ============================================================================
// rune_types — shared rune-solver types/constants (rune_solver/types.hpp parity,
// plus the angles-package helpers the solver relies on). ROS-free.
//
// Source: /home/ben/VSG/reference/rm_vision_ws/src/rm_auto_aim/rune_solver/
//   include/rune_solver/types.hpp (constants) and the angles-package
//   normalize_angle / normalize_angle_positive / shortest_angular_distance
//   helpers the solver uses.
// ============================================================================

#include <cmath>
#include <vector>

#include <opencv2/core.hpp>

#include "common/math.hpp"

namespace tracker_manager
{

constexpr double DEG_72 = 0.4 * CV_PI;
constexpr int ARMOR_KEYPOINTS_NUM = 4;
constexpr int KEYPOINTS_NUM = 5;

enum class MotionType { SMALL, BIG, UNKNOWN };

enum Direction { CLOCKWISE = -1, ANTI_CLOCKWISE = 1, UNKNOWN = 0 };

// Rune arm length, Unit: m (types.hpp parity).
constexpr double ARM_LENGTH = 0.700;

// Acceptable distance between robot and rune, Unit: m.
constexpr double MIN_RUNE_DISTANCE = 4.0;
constexpr double MAX_RUNE_DISTANCE = 9.0;

// Rune object points (r_tag, bottom_left, top_left, top_right, bottom_right).
inline const std::vector<cv::Point3f> RUNE_OBJECT_POINTS = {
    cv::Point3f(0, 0, 0) / 1000, cv::Point3f(0, -541.5, 186) / 1000,
    cv::Point3f(0, -858.5, 160) / 1000, cv::Point3f(0, -858.5, -160) / 1000,
    cv::Point3f(0, -541.5, -186) / 1000};

// Big-rune motion model (sinusoidal + linear drift): a/omega * (-cos(omega*(x+d)))
// + b*(x+d) + c, times the rotation direction sign.
// Small-rune motion model (constant angular velocity): a*(x+b) + c.
// Ceres::cos is used so the residual auto-diffs over Jet<double>.
#define BIG_RUNE_CURVE(x, a, omega, b, c, d, sign)                            \
    ((-((a) / (omega) * ceres::cos((omega) * ((x) + (d)))) + (b) * ((x) + (d)) + \
      (c)) *                                                                  \
     (sign))

#define SMALL_RUNE_CURVE(x, a, b, c, sign) (((a) * ((x) + (b)) + (c)) * (sign))

// --- angles-package helpers (rune_solver.cpp dependency) --------------------

// normalize to (-pi, pi]
inline double normalizeAngle(double angle)
{
    return common::normalizeAnglePi(angle);
}

// normalize to [0, 2*pi)
inline double normalizeAnglePositive(double angle)
{
    angle = normalizeAngle(angle);
    if (angle < 0)
        angle += 2.0 * M_PI;
    return angle;
}

// shortest signed rotation from `from` to `to`.
inline double shortestAngularDistance(double from, double to)
{
    return normalizeAngle(to - from);
}

}  // namespace tracker_manager
