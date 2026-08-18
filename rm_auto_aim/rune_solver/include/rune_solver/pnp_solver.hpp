// PnP Solver - self-contained wrapper around OpenCV solvePnP
// Adapted from FYT2024_vision rm_utils

#ifndef RUNE_SOLVER_PNP_SOLVER_HPP_
#define RUNE_SOLVER_PNP_SOLVER_HPP_

#include <Eigen/Dense>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <unordered_map>
#include <vector>

namespace rm_rune {

class PnPSolver {
public:
  PnPSolver(const std::array<double, 9> &camera_matrix,
            const std::vector<double> &distortion_coefficients,
            cv::SolvePnPMethod method = cv::SOLVEPNP_IPPE)
      : camera_matrix_(
            cv::Mat(3, 3, CV_64F, const_cast<double *>(camera_matrix.data()))
                .clone()),
        distortion_coefficients_(
            cv::Mat(1, 5, CV_64F,
                    const_cast<double *>(distortion_coefficients.data()))
                .clone()),
        method_(method) {}

  void setObjectPoints(const std::string &coord_frame_name,
                       const std::vector<cv::Point3f> &object_points) noexcept {
    object_points_map_[coord_frame_name] = object_points;
  }

  template <class InputArray>
  bool solvePnP(const InputArray &image_points, cv::Mat &rvec, cv::Mat &tvec,
                const std::string &coord_frame_name) {
    if (object_points_map_.find(coord_frame_name) != object_points_map_.end()) {
      const auto &object_points = object_points_map_[coord_frame_name];
      return cv::solvePnP(object_points, image_points, camera_matrix_,
                          distortion_coefficients_, rvec, tvec, false, method_);
    } else {
      return false;
    }
  }

private:
  std::unordered_map<std::string, std::vector<cv::Point3f>> object_points_map_;
  cv::Mat camera_matrix_;
  cv::Mat distortion_coefficients_;
  cv::SolvePnPMethod method_;
};

} // namespace rm_rune
#endif // RUNE_SOLVER_PNP_SOLVER_HPP_
