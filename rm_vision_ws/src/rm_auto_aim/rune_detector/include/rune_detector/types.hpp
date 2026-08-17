// Rune detector types
// Adapted from FYT2024_vision rune_detector

#ifndef RUNE_DETECTOR_TYPES_HPP_
#define RUNE_DETECTOR_TYPES_HPP_

#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

namespace rm_rune {

enum class EnemyColor {
  RED = 0,
  BLUE = 1,
  WHITE = 2,
};

inline std::string enemyColorToString(EnemyColor color) {
  switch (color) {
  case EnemyColor::RED:
    return "RED";
  case EnemyColor::BLUE:
    return "BLUE";
  case EnemyColor::WHITE:
    return "WHITE";
  default:
    return "UNKNOWN";
  }
}

enum class RuneType { INACTIVATED = 0, ACTIVATED };

struct FeaturePoints {
  FeaturePoints() {
    r_center = cv::Point2f(-1, -1);
    bottom_right = cv::Point2f(-1, -1);
    top_right = cv::Point2f(-1, -1);
    top_left = cv::Point2f(-1, -1);
    bottom_left = cv::Point2f(-1, -1);
  }

  void reset() {
    r_center = cv::Point2f(-1, -1);
    bottom_right = cv::Point2f(-1, -1);
    top_right = cv::Point2f(-1, -1);
    top_left = cv::Point2f(-1, -1);
    bottom_left = cv::Point2f(-1, -1);
  }

  FeaturePoints operator+(const FeaturePoints &other) {
    FeaturePoints res;
    res.r_center = r_center + other.r_center;
    res.bottom_right = bottom_right + other.bottom_right;
    res.top_right = top_right + other.top_right;
    res.top_left = top_left + other.top_left;
    res.bottom_left = bottom_left + other.bottom_left;
    return res;
  }

  FeaturePoints operator/(const float &other) {
    FeaturePoints res;
    res.r_center = r_center / other;
    res.bottom_right = bottom_right / other;
    res.top_right = top_right / other;
    res.top_left = top_left / other;
    res.bottom_left = bottom_left / other;
    return res;
  }

  std::vector<cv::Point2f> toVector2f() const {
    return {r_center, bottom_left, top_left, top_right, bottom_right};
  }
  std::vector<cv::Point> toVector2i() const {
    return {r_center, bottom_left, top_left, top_right, bottom_right};
  }

  cv::Point2f r_center;
  cv::Point2f bottom_right;
  cv::Point2f top_right;
  cv::Point2f top_left;
  cv::Point2f bottom_left;

  std::vector<FeaturePoints> children;
};

struct RuneObject {
  EnemyColor color;
  RuneType type;
  float prob;
  FeaturePoints pts;
  cv::Rect box;
};

} // namespace rm_rune
#endif // RUNE_DETECTOR_TYPES_HPP_
