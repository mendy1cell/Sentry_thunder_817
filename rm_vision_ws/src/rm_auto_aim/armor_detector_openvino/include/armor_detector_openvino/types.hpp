#ifndef ARMOR_DETECTOR_OPENVINO__TYPES_HPP_
#define ARMOR_DETECTOR_OPENVINO__TYPES_HPP_

#include <vector>

#include "opencv2/core/mat.hpp"

namespace rm_auto_aim
{

enum class ArmorColor { BLUE = 0, RED, NONE, PURPLE };

enum class ArmorNumber { SENTRY = 0, NO1, NO2, NO3, NO4, NO5, OUTPOST, BASE, BASE_BIG };

typedef struct 
{
    ArmorColor color;
    ArmorNumber number;
    float prob;
    float num_conf{0.0f};
    float color_conf{0.0f};
    std::vector<cv::Point2f> pts;
    cv::Rect rect;

}ArmorObject;

constexpr const char * K_ARMOR_NAMES[] = {
  "guard", "1", "2", "3", "4", "5", "outpost", "base", "base_big"};

}




#endif  // ARMOR_DETECTOR_OPENVINO__TYPES_HPP_
