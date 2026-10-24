/**
 * @file test_armor_corner_pnp.cpp
 * @brief 四角 PnP 入口的合成标定测试：由 OpenCV projectPoints 生成像素，检查 solveRmArmorCorners
 *        的位姿复原、对象原点、顺序对应与拒绝条件，并与 legacy detectRmArmor 数值对比。
 * @note 全部几何为明确合成的平面标定数据，不是模型输出或实机传感器测量。
 */
#include "companion/rm_auto_aim.hpp"
#include "npu_armor_decode.hpp"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <array>
#include <cassert>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <utility>
#include <vector>

namespace {

// 合成标定板：梯形平面四点，单位 m，z=0，按给定顺序构成凸四边形。
const std::array<Eigen::Vector3d, 4> kPlate{
    Eigen::Vector3d(-0.090, 0.055, 0.0), Eigen::Vector3d(-0.075, -0.055, 0.0),
    Eigen::Vector3d(0.075, -0.055, 0.0), Eigen::Vector3d(0.090, 0.055, 0.0)};

constexpr double kFx = 520.0, kFy = 515.0, kCx = 319.5, kCy = 239.5;
// 非对称姿态：roll/pitch/yaw 各不相同，避免对称姿态掩盖对应错误。
constexpr double kRollRad = 8.0 * CV_PI / 180.0;
constexpr double kPitchRad = -12.0 * CV_PI / 180.0;
constexpr double kYawRad = 17.0 * CV_PI / 180.0;
const Eigen::Vector3d kTrueOriginM{0.031, -0.024, 0.76};
const std::array<double, 5> kZeroDistortion{0.0, 0.0, 0.0, 0.0, 0.0};
// 合成非零畸变 (k1,k2,p1,p2,k3)。
const std::array<double, 5> kDistortion{-0.275, 0.115, 0.0013, -0.0008, -0.021};

cv::Matx33d cameraMatrix() {
  return cv::Matx33d(kFx, 0, kCx, 0, kFy, kCy, 0, 0, 1);
}

cv::Vec3d rotationVector() {
  const cv::Matx33d roll(1, 0, 0, 0, std::cos(kRollRad), -std::sin(kRollRad), 0,
                         std::sin(kRollRad), std::cos(kRollRad));
  const cv::Matx33d pitch(std::cos(kPitchRad), 0, std::sin(kPitchRad), 0, 1, 0,
                          -std::sin(kPitchRad), 0, std::cos(kPitchRad));
  const cv::Matx33d yaw(std::cos(kYawRad), -std::sin(kYawRad), 0, std::sin(kYawRad),
                        std::cos(kYawRad), 0, 0, 0, 1);
  cv::Vec3d rotation;
  cv::Rodrigues(yaw * pitch * roll, rotation);
  return rotation;
}

std::array<Eigen::Vector2d, 4> projectPlate(const std::array<Eigen::Vector3d, 4>& object_points,
                                            const cv::Vec3d& rotation,
                                            const cv::Vec3d& translation,
                                            const std::array<double, 5>& distortion) {
  std::vector<cv::Point3d> object;
  for (const auto& point : object_points) object.emplace_back(point.x(), point.y(), point.z());
  std::vector<cv::Point2d> image;
  const cv::Matx<double, 1, 5> coefficients(distortion[0], distortion[1], distortion[2],
                                            distortion[3], distortion[4]);
  cv::projectPoints(object, rotation, translation, cameraMatrix(), coefficients, image);
  std::array<Eigen::Vector2d, 4> pixels;
  for (size_t i = 0; i < 4; ++i) pixels[i] = Eigen::Vector2d(image[i].x, image[i].y);
  return pixels;
}

companion::RmCornerPnpConfig configFor(const std::array<Eigen::Vector3d, 4>& object_points,
                                       const std::array<double, 5>& distortion) {
  companion::RmCornerPnpConfig config;
  config.camera.fx_px = kFx;
  config.camera.fy_px = kFy;
  config.camera.cx_px = kCx;
  config.camera.cy_px = kCy;
  config.object_points_m = object_points;
  config.distortion = distortion;
  return config;
}

// 输入校验拒绝：结果必须保持默认无效值，不留下有限数值。
void expectRejected(const char* name, const std::array<Eigen::Vector2d, 4>& pixels,
                    const companion::RmCornerPnpConfig& config) {
  const companion::RmArmorDetection result = companion::solveRmArmorCorners(pixels, config);
  if (result.valid || std::isfinite(result.reprojection_error_px) ||
      !result.position_camera_m.isZero(0.0)) {
    std::cerr << "expected rejection: " << name << " valid=" << result.valid
              << " rms=" << result.reprojection_error_px << std::endl;
    std::exit(1);
  }
  std::cout << "rejected " << name << std::endl;
}

// 几何一致但无可用解：只要求 valid=false。
void expectNoValidSolution(const char* name, const std::array<Eigen::Vector2d, 4>& pixels,
                           const companion::RmCornerPnpConfig& config) {
  const companion::RmArmorDetection result = companion::solveRmArmorCorners(pixels, config);
  if (result.valid) {
    std::cerr << "expected no valid solution: " << name
              << " rms=" << result.reprojection_error_px << std::endl;
    std::exit(1);
  }
  std::cout << "no valid solution " << name << " rms=" << result.reprojection_error_px << std::endl;
}

void checkUndistortedRecovery() {
  const cv::Vec3d rotation = rotationVector();
  const cv::Vec3d translation(kTrueOriginM.x(), kTrueOriginM.y(), kTrueOriginM.z());
  const auto pixels = projectPlate(kPlate, rotation, translation, kZeroDistortion);
  const auto result = companion::solveRmArmorCorners(pixels, configFor(kPlate, kZeroDistortion));
  assert(result.valid);
  assert((result.position_camera_m - kTrueOriginM).norm() < 1e-6);
  assert(result.reprojection_error_px < 1e-6);
  for (size_t i = 0; i < 4; ++i) {
    assert(result.corners[i].x() == pixels[i].x() && result.corners[i].y() == pixels[i].y());
  }
  std::cout << "undistorted position=" << result.position_camera_m.transpose()
            << " rms=" << result.reprojection_error_px << std::endl;
}

void checkDistortedRecovery() {
  const cv::Vec3d rotation = rotationVector();
  const cv::Vec3d translation(kTrueOriginM.x(), kTrueOriginM.y(), kTrueOriginM.z());
  const auto pixels = projectPlate(kPlate, rotation, translation, kDistortion);
  const auto matched = companion::solveRmArmorCorners(pixels, configFor(kPlate, kDistortion));
  assert(matched.valid);
  const double matched_error = (matched.position_camera_m - kTrueOriginM).norm();
  assert(matched_error < 5e-3);
  const auto mismatched = companion::solveRmArmorCorners(pixels, configFor(kPlate, kZeroDistortion));
  const double mismatched_error = (mismatched.position_camera_m - kTrueOriginM).norm();
  assert(!mismatched.valid || mismatched_error > matched_error);
  std::cout << "distorted position=" << matched.position_camera_m.transpose()
            << " rms=" << matched.reprojection_error_px << " matched_error=" << matched_error
            << " zero_distortion_error=" << mismatched_error
            << " zero_distortion_valid=" << mismatched.valid << std::endl;
}

void checkObjectFrameOrigin() {
  const cv::Vec3d rotation = rotationVector();
  const cv::Vec3d translation(kTrueOriginM.x(), kTrueOriginM.y(), kTrueOriginM.z());
  const auto pixels = projectPlate(kPlate, rotation, translation, kZeroDistortion);
  // 板中心为对象原点时，位置就是生成像素所用的平移。
  const auto centered = companion::solveRmArmorCorners(pixels, configFor(kPlate, kZeroDistortion));
  assert(centered.valid && (centered.position_camera_m - kTrueOriginM).norm() < 1e-6);
  // 同一像素改用整体平移 offset 的对象点：对象原点移到板外，位置按 -R*offset 变化。
  const Eigen::Vector3d offset(0.04, -0.03, 0.0);
  std::array<Eigen::Vector3d, 4> shifted;
  for (size_t i = 0; i < 4; ++i) shifted[i] = kPlate[i] + offset;
  const auto result = companion::solveRmArmorCorners(pixels, configFor(shifted, kZeroDistortion));
  assert(result.valid);
  cv::Matx33d rotation_matrix;
  cv::Rodrigues(rotation, rotation_matrix);
  const cv::Vec3d rotated = rotation_matrix * cv::Vec3d(offset.x(), offset.y(), offset.z());
  const Eigen::Vector3d expected(translation[0] - rotated[0], translation[1] - rotated[1],
                                 translation[2] - rotated[2]);
  assert((result.position_camera_m - expected).norm() < 1e-6);
  assert((result.position_camera_m - centered.position_camera_m).norm() > 0.01);
  std::cout << "object origin centered=" << centered.position_camera_m.transpose()
            << " shifted=" << result.position_camera_m.transpose()
            << " expected=" << expected.transpose() << std::endl;
}

void checkDepthScaling() {
  const cv::Vec3d rotation = rotationVector();
  const auto near_pixels = projectPlate(kPlate, rotation, cv::Vec3d(0, 0, 0.45), kZeroDistortion);
  const auto far_pixels = projectPlate(kPlate, rotation, cv::Vec3d(0, 0, 0.90), kZeroDistortion);
  const auto near_result = companion::solveRmArmorCorners(near_pixels, configFor(kPlate, kZeroDistortion));
  const auto far_result = companion::solveRmArmorCorners(far_pixels, configFor(kPlate, kZeroDistortion));
  assert(near_result.valid && far_result.valid);
  assert(std::abs(near_result.position_camera_m.z() - 0.45) < 1e-6);
  assert(std::abs(far_result.position_camera_m.z() - 0.90) < 1e-6);
  // 同一物理尺寸正对相机时深度加倍，投影尺寸精确减半。
  const auto near_frontal = projectPlate(kPlate, cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 0.45), kZeroDistortion);
  const auto far_frontal = projectPlate(kPlate, cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 0.90), kZeroDistortion);
  const double near_size = (near_frontal[2] - near_frontal[0]).norm();
  const double far_size = (far_frontal[2] - far_frontal[0]).norm();
  assert(std::abs(near_size / far_size - 2.0) < 1e-9);
  // 同一像素配以两倍物理尺寸的对象点：解出的整个平移相应加倍，重投影仍很小。
  std::array<Eigen::Vector3d, 4> doubled;
  for (size_t i = 0; i < 4; ++i) doubled[i] = 2.0 * kPlate[i];
  const auto doubled_result =
      companion::solveRmArmorCorners(near_pixels, configFor(doubled, kZeroDistortion));
  assert(doubled_result.valid);
  const Eigen::Vector3d doubled_expected(0.0, 0.0, 0.90);
  assert((doubled_result.position_camera_m - doubled_expected).norm() < 1e-6);
  assert(doubled_result.reprojection_error_px < 1e-6);
  std::cout << "depth scaling z=" << near_result.position_camera_m.z() << " and "
            << far_result.position_camera_m.z() << " size_ratio=" << near_size / far_size
            << " doubled_size_position=" << doubled_result.position_camera_m.transpose()
            << std::endl;
}

void checkModelOrderMapping() {
  const cv::Vec3d rotation = rotationVector();
  const cv::Vec3d translation(kTrueOriginM.x(), kTrueOriginM.y(), kTrueOriginM.z());
  // 模型顺序（左上、左下、右下、右上）与项目顺序（左下、左上、右上、右下）互为重排。
  const std::array<Eigen::Vector3d, 4> model_order{kPlate[1], kPlate[0], kPlate[3], kPlate[2]};
  const auto model_pixels = projectPlate(model_order, rotation, translation, kZeroDistortion);
  const std::array<int, 4>& order = drone_sim::research::kArmorToProjectCornerOrder;
  std::array<Eigen::Vector3d, 4> project_order_points;
  std::array<Eigen::Vector2d, 4> project_order_pixels;
  for (size_t i = 0; i < 4; ++i) {
    project_order_points[i] = model_order[order[i]];
    project_order_pixels[i] = model_pixels[order[i]];
  }
  for (size_t i = 0; i < 4; ++i) assert((project_order_points[i] - kPlate[i]).norm() == 0.0);
  const auto result =
      companion::solveRmArmorCorners(project_order_pixels, configFor(project_order_points, kZeroDistortion));
  assert(result.valid);
  assert((result.position_camera_m - kTrueOriginM).norm() < 1e-6);
  // 未重排的像素与重排后的对象点不再逐点对应，不能给出同一结果。
  const auto mismatched =
      companion::solveRmArmorCorners(model_pixels, configFor(project_order_points, kZeroDistortion));
  assert(!mismatched.valid || mismatched.reprojection_error_px > 1.0);
  std::cout << "mapped position=" << result.position_camera_m.transpose()
            << " mismatched_valid=" << mismatched.valid
            << " mismatched_rms=" << mismatched.reprojection_error_px << std::endl;
}

void checkRejections() {
  const cv::Vec3d rotation = rotationVector();
  const cv::Vec3d translation(kTrueOriginM.x(), kTrueOriginM.y(), kTrueOriginM.z());
  const auto pixels = projectPlate(kPlate, rotation, translation, kZeroDistortion);
  const auto config = configFor(kPlate, kZeroDistortion);

  companion::RmCornerPnpConfig missing;  // 默认全零对象点
  missing.camera = config.camera;
  expectRejected("missing_geometry", pixels, missing);

  auto zero_focal = config;
  zero_focal.camera.fx_px = 0.0;
  expectRejected("zero_focal", pixels, zero_focal);
  auto zero_vertical_focal = config;
  zero_vertical_focal.camera.fy_px = 0.0;
  expectRejected("zero_vertical_focal", pixels, zero_vertical_focal);
  auto nan_focal = config;
  nan_focal.camera.fx_px = std::nan("");
  expectRejected("nan_focal", pixels, nan_focal);
  auto infinite_focal = config;
  infinite_focal.camera.fy_px = std::numeric_limits<double>::infinity();
  expectRejected("infinite_focal", pixels, infinite_focal);

  auto nan_distortion = config;
  nan_distortion.distortion[2] = std::nan("");
  expectRejected("nan_distortion", pixels, nan_distortion);

  auto nan_pixel = pixels;
  nan_pixel[1].y() = std::nan("");
  expectRejected("nan_pixel", nan_pixel, config);

  auto nan_object_point = config;
  nan_object_point.object_points_m[2].y() = std::nan("");
  expectRejected("nan_object_point", pixels, nan_object_point);

  const std::array<Eigen::Vector3d, 4> collinear{
      Eigen::Vector3d(-0.10, 0.0, 0.0), Eigen::Vector3d(-0.03, 0.0, 0.0),
      Eigen::Vector3d(0.03, 0.0, 0.0), Eigen::Vector3d(0.10, 0.0, 0.0)};
  expectRejected("collinear_object_points", pixels, configFor(collinear, kZeroDistortion));

  auto nonplanar = kPlate;
  nonplanar[2].z() = 0.001;
  expectRejected("nonplanar_object_points", pixels, configFor(nonplanar, kZeroDistortion));

  auto beyond_plane_tolerance = kPlate;
  beyond_plane_tolerance[2].z() = 1e-8;
  expectRejected("beyond_plane_tolerance", pixels, configFor(beyond_plane_tolerance, kZeroDistortion));

  auto within_plane_tolerance = kPlate;
  for (auto& point : within_plane_tolerance) point.z() = 1e-12;
  const auto tolerated = companion::solveRmArmorCorners(pixels, configFor(within_plane_tolerance, kZeroDistortion));
  assert(tolerated.valid && (tolerated.position_camera_m - kTrueOriginM).norm() < 1e-6);
  std::cout << "accepted within_plane_tolerance z=1e-12" << std::endl;

  const std::array<Eigen::Vector3d, 4> coincident{
      Eigen::Vector3d(-0.05, 0.0, 0.0), Eigen::Vector3d(-0.05, 0.0, 0.0),
      Eigen::Vector3d(0.05, 0.0, 0.0), Eigen::Vector3d(0.05, 0.0, 0.0)};
  expectRejected("coincident_object_points", pixels, configFor(coincident, kZeroDistortion));

  auto self_cross = pixels;
  std::swap(self_cross[1], self_cross[2]);
  expectRejected("self_cross_pixels", self_cross, config);

  auto duplicate_pixel = pixels;
  duplicate_pixel[3] = duplicate_pixel[0];
  expectRejected("duplicate_pixel", duplicate_pixel, config);

  auto displaced = pixels;
  displaced[0].x() += 25.0;
  expectNoValidSolution("displaced_pixel", displaced, config);
}

// 合成蓝色灯条靶板，与 test_rm_auto_aim.cpp 的渲染一致，用于 legacy 检测数值对比。
companion::PpmImage makeTarget(double range, double tilt_deg) {
  cv::Mat image(480, 640, CV_8UC3, cv::Scalar(15, 15, 15));
  const cv::Matx33d matrix(500, 0, 319.5, 0, 500, 239.5, 0, 0, 1);
  const double tilt = tilt_deg * CV_PI / 180.0;
  const cv::Matx33d tilt_matrix(1, 0, 0, 0, std::cos(tilt), -std::sin(tilt), 0, std::sin(tilt),
                                std::cos(tilt));
  cv::Vec3d rotation;
  cv::Rodrigues(tilt_matrix, rotation);
  const cv::Vec3d translation(0, 0, range);
  for (double side : {-1.0, 1.0}) {
    const std::vector<cv::Point3d> lamp{{side * 0.058 - 0.0025, -0.0275, 0},
                                       {side * 0.058 + 0.0025, -0.0275, 0},
                                       {side * 0.058 + 0.0025, 0.0275, 0},
                                       {side * 0.058 - 0.0025, 0.0275, 0}};
    std::vector<cv::Point2d> projected;
    cv::projectPoints(lamp, rotation, translation, matrix, cv::noArray(), projected);
    std::vector<cv::Point> polygon;
    for (const auto& point : projected) polygon.emplace_back(cvRound(point.x), cvRound(point.y));
    cv::fillConvexPoly(image, polygon, cv::Scalar(0, 15, 255));
  }
  companion::PpmImage ppm;
  ppm.width = image.cols;
  ppm.height = image.rows;
  ppm.rgb.assign(image.data, image.data + image.total() * 3);
  return ppm;
}

void checkLegacyDetectionMatchesHelper() {
  companion::CameraConfig camera;
  camera.fx_px = camera.fy_px = 500;
  camera.cx_px = 319.5;
  camera.cy_px = 239.5;
  camera.strip_center_separation_m = 0.116;
  const auto image = makeTarget(1.0, 25.0);
  const auto legacy = companion::detectRmArmor(image, camera, 0.055, 0.0);
  assert(legacy.valid);
  assert(std::abs(legacy.position_camera_m.z() - 1.0) < 0.15);
  const double w = camera.strip_center_separation_m * 0.5, h = 0.055 * 0.5;
  const std::array<Eigen::Vector3d, 4> model{Eigen::Vector3d(-w, h, 0), Eigen::Vector3d(-w, -h, 0),
                                             Eigen::Vector3d(w, -h, 0), Eigen::Vector3d(w, h, 0)};
  companion::RmCornerPnpConfig config;
  config.camera = camera;
  config.object_points_m = model;
  const auto helper = companion::solveRmArmorCorners(legacy.corners, config);
  assert(helper.valid);
  assert((helper.position_camera_m - legacy.position_camera_m).cwiseAbs().maxCoeff() == 0.0);
  assert(helper.reprojection_error_px == legacy.reprojection_error_px);
  std::cout << "legacy vs helper position=" << legacy.position_camera_m.transpose()
            << " rms=" << legacy.reprojection_error_px << std::endl;
}

}  // namespace

int main() {
  std::cout.precision(12);
  checkUndistortedRecovery();
  checkDistortedRecovery();
  checkObjectFrameOrigin();
  checkDepthScaling();
  checkModelOrderMapping();
  checkRejections();
  checkLegacyDetectionMatchesHelper();
  std::cout << "test_armor_corner_pnp passed" << std::endl;
  return 0;
}
