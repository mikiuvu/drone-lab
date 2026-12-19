/*
 * Adapted from chenjunnn/rm_auto_aim, commit
 * f244d0e296327d73171311ec50bf5f88856077b1:
 * armor_detector/src/detector.cpp and armor_detector/src/pnp_solver.cpp.
 * Uses minAreaRect light endpoints, geometric pairing and four-point IPPE;
 * RGB blue screening and multi-solution reprojection selection are adapted
 * to the companion's image and camera interface.
 *
 * MIT License
 *
 * Copyright (c) 2022 ChenJun
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

#include "companion/rm_auto_aim.hpp"
#include "companion/color_threshold.hpp"

#include <Eigen/LU>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <exception>
#include <vector>

namespace companion {
namespace {

struct Light {
  cv::Point2f center;
  cv::Point2f top;
  cv::Point2f bottom;
  double length;
  double width;
};

bool validPnpInput(const PpmImage& image,const CameraConfig& camera,double strip_height_m){
  return image.width>0&&image.height>0&&
      image.rgb.size()==static_cast<size_t>(image.width)*static_cast<size_t>(image.height)*3&&
      std::isfinite(camera.fx_px)&&std::isfinite(camera.fy_px)&&
      std::isfinite(camera.cx_px)&&std::isfinite(camera.cy_px)&&
      std::isfinite(camera.strip_center_separation_m)&&std::isfinite(strip_height_m)&&
      camera.fx_px>0&&camera.fy_px>0&&camera.strip_center_separation_m>0&&strip_height_m>0;
}

std::vector<Light> findLights(const PpmImage& image,bool trapezoid,std::vector<uint8_t> pixels) {
  cv::Mat mask(image.height,image.width,CV_8UC1,pixels.data());
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
  std::vector<Light> lights;
  for (const auto& contour : contours) {
    if (contour.size() < 4 || cv::contourArea(contour) < 3.0) continue;
    const cv::Rect bounds = cv::boundingRect(contour);
    if (bounds.x <= 0 || bounds.y <= 0 || bounds.br().x >= image.width ||
        bounds.br().y >= image.height) continue;
    const auto rect = cv::minAreaRect(contour);
    cv::Point2f vertices[4];
    rect.points(vertices);
    const double edge0 = cv::norm(vertices[1] - vertices[0]);
    const double edge1 = cv::norm(vertices[2] - vertices[1]);
    // 短边中点给出中心线端点，避免矩形对角线引入灯条宽度偏差。
    cv::Point2f a, b;
    if (edge0 >= edge1) {
      a = (vertices[0] + vertices[3]) * 0.5F;
      b = (vertices[1] + vertices[2]) * 0.5F;
    } else {
      a = (vertices[0] + vertices[1]) * 0.5F;
      b = (vertices[2] + vertices[3]) * 0.5F;
    }
    if (a.y > b.y) std::swap(a, b);
    if(trapezoid){
      std::vector<cv::Point> polygon;
      cv::approxPolyDP(contour,polygon,.025*cv::arcLength(contour,true),true);
      // 四顶点梯形使用上下边中点；其他轮廓保留最小外接矩形的中心线端点。
      if(polygon.size()==4){
        std::sort(polygon.begin(),polygon.end(),[](auto p,auto q){return p.y<q.y;});
        a=(cv::Point2f(polygon[0])+cv::Point2f(polygon[1]))*.5F;
        b=(cv::Point2f(polygon[2])+cv::Point2f(polygon[3]))*.5F;
      }
    }
    const double length = cv::norm(b - a);
    const double width = std::min(edge0, edge1);
    const double tilt = std::atan2(std::abs(b.x - a.x), b.y - a.y);
    if (length < 5.0 || width < 0.5 || width / length < 0.02 ||
        width / length > 0.6 || tilt > 35.0 * CV_PI / 180.0) continue;
    lights.push_back({rect.center, a, b, length, width});
  }
  std::sort(lights.begin(), lights.end(), [](const Light& a, const Light& b) {
    return a.center.x < b.center.x;
  });
  return lights;
}

double pairScore(const std::vector<Light>& lights, size_t i, size_t j, bool trapezoid,
                 double stripHeightM) {
  const auto& left = lights[i];
  const auto& right = lights[j];
  const cv::Point2f delta = right.center - left.center;
  const double ratio = std::min(left.length, right.length) / std::max(left.length, right.length);
  const double average = (left.length + right.length) * 0.5;
  const double gap_ratio = cv::norm(delta) / average;
  const double angle = std::atan2(std::abs(delta.y), delta.x);
  const double parallel = (left.bottom - left.top).dot(right.bottom - right.top) /
                          (left.length * right.length);
  // 小装甲灯条宽约 5 mm。斜视使长边投影缩短，近距离透视也使两条灯条
  // 向消失点收敛；只在宽高比显示明显缩短时允许较大的夹角，PnP 继续筛选。
  const double lampAspect = 0.005 / stripHeightM;
  const double observedAspect =
      0.5 * (left.width / left.length + right.width / right.length);
  const bool stronglyForeshortened = !trapezoid && observedAspect > lampAspect * 1.2;
  const double maxParallelAngle = stronglyForeshortened ? 45.0 :
      (trapezoid ? 60.0 : 20.0);
  if (delta.x < 3.0 || ratio < 0.6 || gap_ratio < 1.0 || gap_ratio > 5.0 ||
      angle > 35.0 * CV_PI / 180.0 ||
      parallel < std::cos(maxParallelAngle * CV_PI / 180.0)) return 0.0;
  // 中间存在另一灯条时不跨条配对。
  const cv::Rect box = cv::boundingRect(std::vector<cv::Point2f>{
      left.top, left.bottom, right.top, right.bottom});
  for (size_t k = i + 1; k < j; ++k) {
    if (box.contains(lights[k].center)) return 0.0;
  }
  return average * ratio * std::cos(angle);
}

constexpr double kMaxReprojectionErrorPx = 3.0;
// 对象点平面容差，m。
constexpr double kObjectPlaneToleranceM = 1e-9;

// 四点按给定顺序构成凸、非退化、非共线、非自交的简单四边形；凸性门限取坐标尺度平方的 1e-9。
bool convexQuadrilateral(const std::array<Eigen::Vector2d, 4>& points) {
  double scale = 0.0;
  for (int i = 0; i < 4; ++i) {
    scale = std::max(scale, (points[(i + 1) % 4] - points[i]).norm());
  }
  const double tolerance = 1e-9 * scale * scale;
  bool positive = false;
  for (int i = 0; i < 4; ++i) {
    const Eigen::Vector2d first = points[(i + 1) % 4] - points[i];
    const Eigen::Vector2d second = points[(i + 2) % 4] - points[(i + 1) % 4];
    const double turn = first.x() * second.y() - first.y() * second.x();
    if (!std::isfinite(turn) || std::abs(turn) <= tolerance) return false;
    if (i == 0) {
      positive = turn > 0.0;
    } else if ((turn > 0.0) != positive) {
      return false;
    }
  }
  return true;
}

// 内参有限且焦距为正，畸变系数有限。
bool validCornerPnpConfig(const RmCornerPnpConfig& config) {
  const CameraConfig& camera = config.camera;
  if (!std::isfinite(camera.fx_px) || !std::isfinite(camera.fy_px) ||
      !std::isfinite(camera.cx_px) || !std::isfinite(camera.cy_px) ||
      !(camera.fx_px > 0.0) || !(camera.fy_px > 0.0)) {
    return false;
  }
  for (double coefficient : config.distortion) {
    if (!std::isfinite(coefficient)) return false;
  }
  return true;
}

// 对象点有限、位于 z=0 平面且构成凸非退化四边形；默认全零几何在此被拒绝。
bool validCornerPnpObjectPoints(const std::array<Eigen::Vector3d, 4>& points) {
  std::array<Eigen::Vector2d, 4> planar;
  for (size_t i = 0; i < 4; ++i) {
    if (!points[i].allFinite() || std::abs(points[i].z()) > kObjectPlaneToleranceM) return false;
    planar[i] = points[i].head<2>();
  }
  return convexQuadrilateral(planar);
}

// 像素有限且按给定顺序构成凸非退化、非自交四边形。
bool validCornerPnpPixels(const std::array<Eigen::Vector2d, 4>& pixels) {
  for (const auto& pixel : pixels) {
    if (!pixel.allFinite()) return false;
  }
  return convexQuadrilateral(pixels);
}

constexpr double kDistortionZeroEps = 1e-15;

bool hasNonZeroDistortion(const std::array<double, 5>& distortion) {
  for (double coeff : distortion) {
    if (std::abs(coeff) > kDistortionZeroEps) return true;
  }
  return false;
}

bool undistortNormalizedPoint(double xd, double yd, const std::array<double, 5>& distortion,
                              bool use_distortion, Eigen::Vector2d& out) {
  if (!use_distortion) {
    out = Eigen::Vector2d(xd, yd);
    return true;
  }
  const double k1 = distortion[0];
  const double k2 = distortion[1];
  const double p1 = distortion[2];
  const double p2 = distortion[3];
  const double k3 = distortion[4];
  double x = xd;
  double y = yd;
  for (int iter = 0; iter < 15; ++iter) {
    const double x2 = x * x;
    const double y2 = y * y;
    const double xy = x * y;
    const double r2 = x2 + y2;
    const double r4 = r2 * r2;
    const double r6 = r4 * r2;
    const double radial = 1.0 + k1 * r2 + k2 * r4 + k3 * r6;
    const double dradial_dr2 = k1 + 2.0 * k2 * r2 + 3.0 * k3 * r4;
    const double fx = x * radial + 2.0 * p1 * xy + p2 * (r2 + 2.0 * x2) - xd;
    const double fy = y * radial + p1 * (r2 + 2.0 * y2) + 2.0 * p2 * xy - yd;
    if (fx * fx + fy * fy < 1e-26) {
      out = Eigen::Vector2d(x, y);
      return out.allFinite();
    }
    const double j00 = radial + 2.0 * x2 * dradial_dr2 + 2.0 * p1 * y + 6.0 * p2 * x;
    const double j01 = 2.0 * xy * dradial_dr2 + 2.0 * p1 * x + 2.0 * p2 * y;
    const double j10 = j01;
    const double j11 = radial + 2.0 * y2 * dradial_dr2 + 6.0 * p1 * y + 2.0 * p2 * x;
    const double det = j00 * j11 - j01 * j10;
    if (!std::isfinite(det) || std::abs(det) < 1e-12) return false;
    const double dx = (j11 * fx - j01 * fy) / det;
    const double dy = (-j10 * fx + j00 * fy) / det;
    x -= dx;
    y -= dy;
    if (!std::isfinite(x) || !std::isfinite(y)) return false;
    if (dx * dx + dy * dy < 1e-26) break;
  }
  const double r2 = x * x + y * y;
  const double r4 = r2 * r2;
  const double radial = 1.0 + k1 * r2 + k2 * r4 + k3 * r4 * r2;
  const double rx = x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x) - xd;
  const double ry = y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y - yd;
  if (!std::isfinite(rx) || !std::isfinite(ry) || rx * rx + ry * ry > 1e-16) return false;
  out = Eigen::Vector2d(x, y);
  return true;
}

bool solveTranslationGivenRotation(const std::array<Eigen::Vector2d, 4>& centered_obj,
                                   const std::array<Eigen::Vector2d, 4>& norm_pts,
                                   const Eigen::Matrix3d& rotation, Eigen::Vector3d& translation) {
  double sum_x = 0.0;
  double sum_y = 0.0;
  double sum_r2 = 0.0;
  double rhs_x = 0.0;
  double rhs_y = 0.0;
  double rhs_z = 0.0;
  for (size_t i = 0; i < 4; ++i) {
    const double ox = centered_obj[i].x();
    const double oy = centered_obj[i].y();
    const double px = rotation(0, 0) * ox + rotation(0, 1) * oy;
    const double py = rotation(1, 0) * ox + rotation(1, 1) * oy;
    const double pz = rotation(2, 0) * ox + rotation(2, 1) * oy;
    const double xn = norm_pts[i].x();
    const double yn = norm_pts[i].y();
    const double bx = xn * pz - px;
    const double by = yn * pz - py;
    sum_x += xn;
    sum_y += yn;
    sum_r2 += xn * xn + yn * yn;
    rhs_x += bx;
    rhs_y += by;
    rhs_z -= xn * bx + yn * by;
  }
  const double denom = 4.0 * sum_r2 - sum_x * sum_x - sum_y * sum_y;
  if (!std::isfinite(denom) || !(denom > 1e-12)) return false;
  const double tz = (4.0 * rhs_z + sum_x * rhs_x + sum_y * rhs_y) / denom;
  const double tx = (rhs_x + sum_x * tz) * 0.25;
  const double ty = (rhs_y + sum_y * tz) * 0.25;
  translation = Eigen::Vector3d(tx, ty, tz);
  return translation.allFinite();
}

// 解析平面四点 IPPE：中心化单应 + 闭式 2×2 SVD 双解 + 闭式 3×3 平移，异常退化回退 OpenCV。
bool solveIppeAnalytical(const std::array<Eigen::Vector3d, 4>& object_points_m,
                         const std::array<Eigen::Vector2d, 4>& pixels_px,
                         const CameraConfig& camera, const std::array<double, 5>& distortion,
                         RmArmorDetection& out) {
  const bool use_distortion = hasNonZeroDistortion(distortion);
  std::array<Eigen::Vector2d, 4> norm_pts;
  for (size_t i = 0; i < 4; ++i) {
    const double xd = (pixels_px[i].x() - camera.cx_px) / camera.fx_px;
    const double yd = (pixels_px[i].y() - camera.cy_px) / camera.fy_px;
    if (!undistortNormalizedPoint(xd, yd, distortion, use_distortion, norm_pts[i])) {
      return false;
    }
  }

  Eigen::Vector2d centroid = Eigen::Vector2d::Zero();
  for (size_t i = 0; i < 4; ++i) centroid += object_points_m[i].head<2>();
  centroid *= 0.25;

  std::array<Eigen::Vector2d, 4> centered_obj;
  double rms_sq = 0.0;
  for (size_t i = 0; i < 4; ++i) {
    centered_obj[i] = object_points_m[i].head<2>() - centroid;
    rms_sq += centered_obj[i].squaredNorm();
  }
  const double obj_scale = std::sqrt(rms_sq * 0.25);
  if (!std::isfinite(obj_scale) || !(obj_scale > 1e-12)) return false;

  Eigen::Matrix<double, 8, 8> linear_a = Eigen::Matrix<double, 8, 8>::Zero();
  Eigen::Matrix<double, 8, 1> linear_b;
  for (size_t i = 0; i < 4; ++i) {
    const double u = centered_obj[i].x() / obj_scale;
    const double v = centered_obj[i].y() / obj_scale;
    const double x = norm_pts[i].x();
    const double y = norm_pts[i].y();
    const int r0 = static_cast<int>(i * 2);
    const int r1 = r0 + 1;
    linear_a(r0, 0) = u;
    linear_a(r0, 1) = v;
    linear_a(r0, 2) = 1.0;
    linear_a(r0, 6) = -u * x;
    linear_a(r0, 7) = -v * x;
    linear_b(r0) = x;

    linear_a(r1, 3) = u;
    linear_a(r1, 4) = v;
    linear_a(r1, 5) = 1.0;
    linear_a(r1, 6) = -u * y;
    linear_a(r1, 7) = -v * y;
    linear_b(r1) = y;
  }
  const Eigen::FullPivLU<Eigen::Matrix<double, 8, 8>> lu(linear_a);
  if (!lu.isInvertible()) return false;
  const Eigen::Matrix<double, 8, 1> h = lu.solve(linear_b);
  if (!h.allFinite()) return false;

  const double vx = h(2);
  const double vy = h(5);
  Eigen::Matrix2d jac;
  jac(0, 0) = h(0) - h(6) * vx;
  jac(0, 1) = h(1) - h(7) * vx;
  jac(1, 0) = h(3) - h(6) * vy;
  jac(1, 1) = h(4) - h(7) * vy;
  if (!jac.allFinite()) return false;

  const double ray_norm = std::sqrt(vx * vx + vy * vy + 1.0);
  const double nx = vx / ray_norm;
  const double ny = vy / ray_norm;
  const double nz = 1.0 / ray_norm;
  const double inv_one_plus_nz = 1.0 / (1.0 + nz);
  Eigen::Matrix3d rv;
  rv << 1.0 - nx * nx * inv_one_plus_nz, -nx * ny * inv_one_plus_nz, -nx,
        -nx * ny * inv_one_plus_nz, 1.0 - ny * ny * inv_one_plus_nz, -ny,
        nx, ny, nz;

  Eigen::Matrix<double, 2, 3> proj_m;
  proj_m << 1.0, 0.0, -vx,
            0.0, 1.0, -vy;
  const Eigen::Matrix2d a_mat = (proj_m * rv.transpose()).leftCols<2>();
  const double det_a = a_mat.determinant();
  if (!std::isfinite(det_a) || std::abs(det_a) < 1e-12) return false;
  const Eigen::Matrix2d b_mat = a_mat.inverse() * jac;
  if (!b_mat.allFinite()) return false;

  const double e = 0.5 * (b_mat(0, 0) + b_mat(1, 1));
  const double f = 0.5 * (b_mat(0, 0) - b_mat(1, 1));
  const double g = 0.5 * (b_mat(1, 0) + b_mat(0, 1));
  const double h_skew = 0.5 * (b_mat(1, 0) - b_mat(0, 1));
  const double q_norm = std::hypot(e, h_skew);
  const double r_norm = std::hypot(f, g);
  const double sigma1 = q_norm + r_norm;
  const double sigma2 = q_norm - r_norm;
  if (!std::isfinite(sigma1) || !(sigma1 > 1e-12)) return false;
  const double a1 = std::atan2(g, f);
  const double a2 = std::atan2(h_skew, e);
  const double phi = 0.5 * (a1 + a2);
  const double theta = 0.5 * (a1 - a2);
  const double cp = std::cos(phi);
  const double sp = std::sin(phi);
  const double ct = std::cos(theta);
  const double st = std::sin(theta);
  const double ratio = std::clamp(sigma2 / sigma1, -1.0, 1.0);
  const double sin_tilt = std::sqrt(std::max(0.0, 1.0 - ratio * ratio));

  Eigen::Matrix3d u3 = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d vt3 = Eigen::Matrix3d::Identity();
  u3(0, 0) = cp;
  u3(0, 1) = -sp;
  u3(1, 0) = sp;
  u3(1, 1) = cp;
  vt3(0, 0) = ct;
  vt3(0, 1) = st;
  vt3(1, 0) = -st;
  vt3(1, 1) = ct;

  RmArmorDetection best;
  const double k1 = distortion[0];
  const double k2 = distortion[1];
  const double p1 = distortion[2];
  const double p2 = distortion[3];
  const double k3 = distortion[4];
  const Eigen::Vector3d centroid3(centroid.x(), centroid.y(), 0.0);

  for (int sign : {1, -1}) {
    Eigen::Matrix3d mid = Eigen::Matrix3d::Identity();
    mid(1, 1) = ratio;
    mid(1, 2) = -sign * sin_tilt;
    mid(2, 1) = sign * sin_tilt;
    mid(2, 2) = ratio;
    const Eigen::Matrix3d rotation = rv.transpose() * (u3 * mid * vt3);
    Eigen::Vector3d translation_centered;
    if (!solveTranslationGivenRotation(centered_obj, norm_pts, rotation, translation_centered)) {
      continue;
    }
    if (translation_centered.z() <= 0.0) continue;
    const Eigen::Vector3d translation = translation_centered - rotation * centroid3;
    if (!translation.allFinite() || !(translation.z() > 0.0)) continue;

    bool in_front = true;
    double squared_error = 0.0;
    for (size_t k = 0; k < 4; ++k) {
      const Eigen::Vector3d q = rotation * object_points_m[k] + translation;
      if (!q.allFinite() || !(q.z() > 0.0)) {
        in_front = false;
        break;
      }
      const double x = q.x() / q.z();
      const double y = q.y() / q.z();
      double xd = x;
      double yd = y;
      if (use_distortion) {
        const double r2 = x * x + y * y;
        const double r4 = r2 * r2;
        const double radial = 1.0 + k1 * r2 + k2 * r4 + k3 * r4 * r2;
        xd = x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x);
        yd = y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y;
      }
      const double du = camera.fx_px * xd + camera.cx_px - pixels_px[k].x();
      const double dv = camera.fy_px * yd + camera.cy_px - pixels_px[k].y();
      squared_error += du * du + dv * dv;
    }
    if (!in_front) continue;
    const double error = std::sqrt(squared_error * 0.25);
    if (!std::isfinite(error) || error >= best.reprojection_error_px) continue;
    best.reprojection_error_px = error;
    best.position_camera_m = translation;
    best.corners = pixels_px;
  }

  best.valid = best.position_camera_m.allFinite() && best.position_camera_m.z() > 0.0 &&
               best.reprojection_error_px <= kMaxReprojectionErrorPx;
  out = best;
  return true;
}

// IPPE 双解筛选：保留全部对象点正深度且重投影 RMS 最小的解。
RmArmorDetection solveIppeMinimumRms(const std::array<Eigen::Vector3d, 4>& object_points_m,
                                     const std::array<Eigen::Vector2d, 4>& pixels_px,
                                     const cv::Matx33d& intrinsics, cv::InputArray distortion) {
  RmArmorDetection result;
  alignas(cv::Point3d) std::array<cv::Point3d, 4> model_storage;
  alignas(cv::Point2d) std::array<cv::Point2d, 4> pixel_storage;
  for (size_t k = 0; k < 4; ++k) {
    model_storage[k] =
        cv::Point3d(object_points_m[k].x(), object_points_m[k].y(), object_points_m[k].z());
    pixel_storage[k] = cv::Point2d(pixels_px[k].x(), pixels_px[k].y());
  }
  const cv::Mat model(4, 1, CV_64FC3, model_storage.data());
  const cv::Mat pixels(4, 1, CV_64FC2, pixel_storage.data());
  std::vector<cv::Mat> rotations, translations;
  cv::solvePnPGeneric(model, pixels, intrinsics, distortion, rotations, translations,
                      false, cv::SOLVEPNP_IPPE);
  for (size_t i = 0; i < translations.size(); ++i) {
    if (!cv::checkRange(translations[i]) || !cv::checkRange(rotations[i])) continue;
    const cv::Vec3d t = translations[i];
    cv::Matx33d rotation;
    cv::Rodrigues(rotations[i], rotation);
    bool in_front = t[2] > 0;
    for (const auto& point : model_storage) {
      const cv::Vec3d transformed = rotation * cv::Vec3d(point.x, point.y, point.z) + t;
      in_front = in_front && transformed[2] > 0;
    }
    if (!in_front) continue;
    alignas(cv::Point2d) std::array<cv::Point2d, 4> projected_storage;
    cv::Mat projected(4, 1, CV_64FC2, projected_storage.data());
    cv::projectPoints(model, rotations[i], translations[i], intrinsics, distortion, projected);
    double squared_error = 0.0;
    for (size_t k = 0; k < pixel_storage.size(); ++k) {
      const auto difference =
          projected.at<cv::Point2d>(static_cast<int>(k)) - pixel_storage[k];
      squared_error += difference.dot(difference);
    }
    const double error = std::sqrt(squared_error / pixel_storage.size());
    if (!std::isfinite(error) || error >= result.reprojection_error_px) continue;
    result.reprojection_error_px = error;
    result.position_camera_m = Eigen::Vector3d(t[0], t[1], t[2]);
    for (size_t k = 0; k < pixel_storage.size(); ++k) {
      result.corners[k] = Eigen::Vector2d(pixel_storage[k].x, pixel_storage[k].y);
    }
  }
  result.valid = result.position_camera_m.allFinite() && result.position_camera_m.z() > 0 &&
                 result.reprojection_error_px <= kMaxReprojectionErrorPx;
  return result;
}

RmArmorDetection solvePair(const Light& left, const Light& right,
                          const CameraConfig& camera, double height, double bottom) {
  const double w = camera.strip_center_separation_m * 0.5, h = height * 0.5;
  // 局部板坐标 x 向右、y 向下；原点在板中心，z=0 为板平面。
  const double lower=bottom>0?bottom*.5:w;
  const std::array<Eigen::Vector3d, 4> model{Eigen::Vector3d(-lower, h, 0),
                                            Eigen::Vector3d(-w, -h, 0),
                                            Eigen::Vector3d(w, -h, 0),
                                            Eigen::Vector3d(lower, h, 0)};
  const std::array<Eigen::Vector2d, 4> pixels{
      Eigen::Vector2d(left.bottom.x, left.bottom.y), Eigen::Vector2d(left.top.x, left.top.y),
      Eigen::Vector2d(right.top.x, right.top.y), Eigen::Vector2d(right.bottom.x, right.bottom.y)};
  constexpr std::array<double, 5> kZeroDistortion{0.0, 0.0, 0.0, 0.0, 0.0};
  RmArmorDetection analytical;
  if (solveIppeAnalytical(model, pixels, camera, kZeroDistortion, analytical)) {
    return analytical;
  }
  const cv::Matx33d intrinsics(camera.fx_px, 0, camera.cx_px, 0, camera.fy_px,
                             camera.cy_px, 0, 0, 1);
  return solveIppeMinimumRms(model, pixels, intrinsics, cv::noArray());
}

}  // namespace

RmArmorDetection detectRmArmor(const PpmImage& image, const CameraConfig& camera,
                               double strip_height_m, double bottom_separation_m) {
  if(!validPnpInput(image,camera,strip_height_m))return {};
  std::vector<uint8_t> mask(static_cast<size_t>(image.width)*image.height);
  for(size_t i=0;i<mask.size();++i){
    const auto* rgb=image.rgb.data()+i*3;
    mask[i]=detail::pnpBluePixel(rgb[0],rgb[1],rgb[2])?255:0;
  }
  return detectRmArmor(image,camera,strip_height_m,bottom_separation_m,std::move(mask));
}

RmArmorDetection detectRmArmor(const PpmImage& image,const CameraConfig& camera,
    double strip_height_m,double bottom_separation_m,std::vector<uint8_t> mask){
  RmArmorDetection result;
  if(!validPnpInput(image,camera,strip_height_m)||mask.size()!=static_cast<size_t>(image.width)*image.height)return result;
  const auto lights = findLights(image,bottom_separation_m>0,std::move(mask));
  double best_score = 0;
  for (size_t i = 0; i < lights.size(); ++i) {
    for (size_t j = i + 1; j < lights.size(); ++j) {
      const double geometry_score = pairScore(
          lights, i, j, bottom_separation_m > 0, strip_height_m);
      if (geometry_score <= 0) continue;
      const auto candidate = solvePair(lights[i], lights[j], camera, strip_height_m, bottom_separation_m);
      const double score = geometry_score / (1.0 + candidate.reprojection_error_px);
      if (candidate.valid && score > best_score) {
        best_score = score;
        result = candidate;
      }
    }
  }
  return result;
}

RmArmorDetection solveRmArmorCorners(const std::array<Eigen::Vector2d, 4>& pixels_px,
                                     const RmCornerPnpConfig& config) {
  if (!validCornerPnpConfig(config) || !validCornerPnpObjectPoints(config.object_points_m) ||
      !validCornerPnpPixels(pixels_px)) {
    return {};
  }
  RmArmorDetection analytical;
  if (solveIppeAnalytical(config.object_points_m, pixels_px, config.camera, config.distortion,
                          analytical)) {
    return analytical;
  }
  try {
    const cv::Matx33d intrinsics(config.camera.fx_px, 0, config.camera.cx_px, 0, config.camera.fy_px,
                                 config.camera.cy_px, 0, 0, 1);
    const cv::Matx<double, 1, 5> distortion(config.distortion[0], config.distortion[1],
                                            config.distortion[2], config.distortion[3],
                                            config.distortion[4]);
    return solveIppeMinimumRms(config.object_points_m, pixels_px, intrinsics, distortion);
  } catch (const cv::Exception&) {
    // 退化几何触发 OpenCV 断言时在入口内收敛为无效结果，不向调用方传播。
    return {};
  } catch (const std::exception&) {
    return {};
  }
}

}  // namespace companion
