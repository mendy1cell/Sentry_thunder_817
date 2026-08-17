// 移植自 QD_Vision2026，来源: src/rm_auto_aim/armor_detector/include/armor_detector/light_corner_corrector.hpp
// Maintained by Shenglin Qin, Chengfu Zou
// Copyright (C) FYT Vision Group. All rights reserved.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0

#ifndef ARMOR_DETECTOR__LIGHT_CORNER_CORRECTOR_HPP_
#define ARMOR_DETECTOR__LIGHT_CORNER_CORRECTOR_HPP_

// opencv
#include <opencv2/opencv.hpp>
// std
#include <string>
// project
#include "armor_detector/armor.hpp"

namespace rm_auto_aim
{

struct SymmetryAxis
{
  cv::Point2f centroid;
  cv::Point2f direction;
  float mean_val;  // Mean brightness
};

// This class is used to improve the precision of the corner points of the light bar.
// First, the PCA algorithm is used to find the symmetry axis of the light bar,
// and then along the symmetry axis to find the corner points of the light bar based on the gradient of brightness.
class LightCornerCorrector
{
public:
  explicit LightCornerCorrector() noexcept {}

  // Correct the corners of the armor's lights
  void correctCorners(Armor & armor, const cv::Mat & gray_img);

private:
  // Find the symmetry axis of the light
  SymmetryAxis findSymmetryAxis(const cv::Mat & gray_img, const Light & light);

  // Find the corner of the light
  cv::Point2f findCorner(
    const cv::Mat & gray_img, const Light & light, const SymmetryAxis & axis, std::string order);
};

}  // namespace rm_auto_aim
#endif  // ARMOR_DETECTOR__LIGHT_CORNER_CORRECTOR_HPP_
