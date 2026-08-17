#include "armor_detector_openvino/mono_measure_tool.hpp"

#include <cmath>


namespace rm_auto_aim
{
//从左上到左下逆时针，坐标系理论是上y,右z
//大概率对齐出现问题
// std::vector<cv::Point3f> MonoMeasureTool::SMALL_ARMOR_3D_POINTS = {
//   {0, 0.027, -0.066},
//   {0, -0.027, -0.066},
//   {0, -0.027, 0.066},
//   {0, 0.027, 0.066},
// };

// std::vector<cv::Point3f> MonoMeasureTool::LARGE_ARMOR_3D_POINTS = {
//   {0, 0.027, -0.1125},
//   {0, -0.027, -0.1125},
//   {0, -0.027, 0.1125},
//   {0, 0.027, 0.1125},
// };
std::vector<cv::Point3f> MonoMeasureTool::SMALL_ARMOR_3D_POINTS = {
  {0,  0.066,  0.027},   // TL: y=+左, z=+上
  {0,  0.066, -0.027},   // BL: y=+左, z=-下
  {0, -0.066, -0.027},   // BR: y=-右, z=-下
  {0, -0.066,  0.027},   // TR: y=-右, z=+上
};
std::vector<cv::Point3f> MonoMeasureTool::LARGE_ARMOR_3D_POINTS = {
  {0,  0.1125,  0.027},
  {0,  0.1125, -0.027},
  {0, -0.1125, -0.027},
  {0, -0.1125,  0.027},
};

//需要重映射模型识别类别与自定义的类别
bool is_big_armor(const ArmorObject & obj)
{
  switch (obj.number) {
    case ArmorNumber::NO1:
    case ArmorNumber::BASE:
      return true;
    default:
      return false;
  }
}

MonoMeasureTool::MonoMeasureTool(
  std::vector<double> camera_intrinsic, std::vector<double> camera_distortion)
{
  setCameraInfo(camera_intrinsic, camera_distortion);
}

bool MonoMeasureTool::setCameraInfo(
  std::vector<double> camera_intrinsic, std::vector<double> camera_distortion)
{
  if (camera_intrinsic.size() != 9) {
    // the size of camera intrinsic must be 9 (equal 3*3)
    return false;
  }
  // init camera_intrinsic and camera_distortion
  cv::Mat camera_intrinsic_mat(camera_intrinsic, true);
  camera_intrinsic_mat = camera_intrinsic_mat.reshape(0, 3);
  camera_intrinsic_ = camera_intrinsic_mat.clone();

  cv::Mat camera_distortion_mat(camera_distortion, true);
  camera_distortion_mat = camera_distortion_mat.reshape(0, 1);
  camera_distortion_ = camera_distortion_mat.clone();
  return true;
}
//需要判断这个坐标系的方向
bool MonoMeasureTool::solvePnp(
  const std::vector<cv::Point2f> & points2d, const std::vector<cv::Point3f> & points3d,
  cv::Point3f & position, cv::Mat & rvec, cv::SolvePnPMethod pnp_method)
{
  if (points2d.size() != points3d.size()) {
    return false;  // 投影点数量不匹配
  }
  cv::Mat trans = cv::Mat::zeros(3, 1, CV_64FC1);
  cv::Mat r;  // 旋转向量
  bool res = cv::solvePnP(
    points3d, points2d, camera_intrinsic_, camera_distortion_, r, trans, false, pnp_method);
  rvec = r.clone();
  position = cv::Point3f(trans);
  return res;
}

//通过判断大小装甲板去获取相应的识别距离
bool MonoMeasureTool::calcArmorTarget(
  const ArmorObject & obj, cv::Point3f & position, cv::Mat & rvec, std::string & armor_type)
{
  std::vector<cv::Point3f> pts_3d;
  if (is_big_armor(obj)) {
    armor_type = "large";
    pts_3d = LARGE_ARMOR_3D_POINTS;
  } else {
    armor_type = "small";
    pts_3d = SMALL_ARMOR_3D_POINTS;
  }
  bool result = solvePnp(obj.pts, pts_3d, position, rvec, cv::SOLVEPNP_IPPE);
  if (result) {
    cv::Mat tvec_mat = (cv::Mat_<double>(3, 1) << position.x, position.y, position.z);
    refineYaw(obj.pts, pts_3d, tvec_mat, rvec);
  }
  return result;
}

bool MonoMeasureTool::refineYaw(
  const std::vector<cv::Point2f> & pts_2d,
  const std::vector<cv::Point3f> & pts_3d,
  const cv::Mat & tvec,
  cv::Mat & rvec) const
{
  cv::Mat rot_mat;
  cv::Rodrigues(rvec, rot_mat);

  double init_yaw = std::atan2(rot_mat.at<double>(1, 0), rot_mat.at<double>(0, 0));
  double init_pitch = std::asin(-rot_mat.at<double>(2, 0));
  double init_roll = std::atan2(rot_mat.at<double>(2, 1), rot_mat.at<double>(2, 2));

  // Compute initial reprojection error with real tvec
  std::vector<cv::Point2f> proj_pts;
  cv::projectPoints(pts_3d, rvec, tvec, camera_intrinsic_, camera_distortion_, proj_pts);
  double init_error = 0.0;
  for (size_t i = 0; i < pts_2d.size(); i++) {
    double dx = proj_pts[i].x - pts_2d[i].x;
    double dy = proj_pts[i].y - pts_2d[i].y;
    init_error += std::sqrt(dx * dx + dy * dy);
  }
  double avg_init_error = init_error / static_cast<double>(pts_2d.size());

  if (avg_init_error < 2.0) {
    return true;
  }

  // ─── Helper lambda: reprojection error for a candidate yaw ───
  auto reprojError = [&](double yaw, double &best_err, cv::Mat &best_rvec) {
    double cr = std::cos(init_roll), sr = std::sin(init_roll);
    double cp = std::cos(init_pitch), sp = std::sin(init_pitch);
    double cy = std::cos(yaw), sy = std::sin(yaw);

    cv::Mat R = (cv::Mat_<double>(3, 3) <<
      cy * cp,                cy * sp * sr - sy * cr,  cy * sp * cr + sy * sr,
      sy * cp,                sy * sp * sr + cy * cr,  sy * sp * cr - cy * sr,
      -sp,                    cp * sr,                 cp * cr);

    cv::Mat candidate_rvec;
    cv::Rodrigues(R, candidate_rvec);

    std::vector<cv::Point2f> pts;
    cv::projectPoints(pts_3d, candidate_rvec, tvec, camera_intrinsic_, camera_distortion_, pts);

    double err = 0.0;
    for (size_t j = 0; j < pts_2d.size(); j++) {
      err += cv::norm(pts[j] - pts_2d[j]);
    }

    if (err < best_err) {
      best_err = err;
      best_rvec = candidate_rvec.clone();
    }
  };

  double best_error = avg_init_error;
  cv::Mat best_rvec = rvec.clone();

  // ─── Stage 1: Coarse search ±90°, step 3° ───
  constexpr double COARSE_STEP_RAD = 3.0 * CV_PI / 180.0;
  constexpr int COARSE_HALF = 30;  // ±90° at 3° step = 61 candidates
  for (int i = -COARSE_HALF; i <= COARSE_HALF; i++) {
    double yaw = init_yaw + i * COARSE_STEP_RAD;
    reprojError(yaw, best_error, best_rvec);
  }

  // ─── Stage 2: Fine search ±3° around best, step 0.5° ───
  cv::Mat coarse_rvec = best_rvec.clone();
  cv::Mat coarse_rot;
  cv::Rodrigues(coarse_rvec, coarse_rot);
  double best_yaw = std::atan2(coarse_rot.at<double>(1, 0), coarse_rot.at<double>(0, 0));

  constexpr double FINE_STEP_RAD = 0.5 * CV_PI / 180.0;
  constexpr int FINE_HALF = 6;  // ±3° at 0.5° step = 13 candidates
  for (int i = -FINE_HALF; i <= FINE_HALF; i++) {
    if (i == 0) continue;  // skip center (already evaluated in coarse)
    double yaw = best_yaw + i * FINE_STEP_RAD;
    reprojError(yaw, best_error, best_rvec);
  }

  rvec = best_rvec.clone();
  return true;
}

// refer to :http://www.cnblogs.com/singlex/p/pose_estimation_1_1.html
// 根据输入的参数将图像坐标转换到相机坐标中
// 输入为图像上的点坐标
// double distance 物距
// 输出3d点坐标的单位与distance（物距）的单位保持一致
cv::Point3f MonoMeasureTool::unproject(cv::Point2f p, float distance)
{
  auto fx = camera_intrinsic_.ptr<double>(0)[0];
  auto u0 = camera_intrinsic_.ptr<double>(0)[2];
  auto fy = camera_intrinsic_.ptr<double>(1)[1];
  auto v0 = camera_intrinsic_.ptr<double>(1)[2];

  float zc = distance;
  float xc = (p.x - u0) * distance / fx;
  float yc = (p.y - v0) * distance / fy;
  return cv::Point3f(xc, yc, zc);
}

// 获取image任意点的视角，pitch，yaw（相对相机坐标系）。
// 与相机坐标系保持一致。
void MonoMeasureTool::calcViewAngle(cv::Point2f p, float & pitch, float & yaw)
{
  auto fx = camera_intrinsic_.ptr<double>(0)[0];
  auto u0 = camera_intrinsic_.ptr<double>(0)[2];
  auto fy = camera_intrinsic_.ptr<double>(1)[1];
  auto v0 = camera_intrinsic_.ptr<double>(1)[2];

  pitch = atan2((p.y - v0), fy);
  yaw = atan2((p.x - u0), fx);
}

float MonoMeasureTool::calcDistanceToCenter(const ArmorObject & obj)
{
  // 这里的逻辑是计算像素空间下装甲板中心距离图像中心的像素距离
  // 如果是为了给视觉追踪器做优先级排序，这是合理的
  cv::Point2f img_center(
    this->camera_intrinsic_.at<double>(0, 2), this->camera_intrinsic_.at<double>(1, 2));
  cv::Point2f armor_center;
  armor_center.x = (obj.pts[0].x + obj.pts[1].x + obj.pts[2].x + obj.pts[3].x) / 4.;
  armor_center.y = (obj.pts[0].y + obj.pts[1].y + obj.pts[2].y + obj.pts[3].y) / 4.;
  auto dis_vec = img_center - armor_center;
  return sqrt(dis_vec.dot(dis_vec));
}

}
