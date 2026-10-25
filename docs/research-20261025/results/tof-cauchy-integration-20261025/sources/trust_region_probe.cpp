// 复现 test_tof_bounded_recovery.cpp 的四个场景，打印信任域与恢复门限的完整报告字段，
// 用于比较 Huber 基线与 Cauchy 候选在同一次匹配中的位移与门限结果。
#include "companion/estimator.hpp"
#include "companion/terrain.hpp"
#include <cmath>
#include <cstdio>

using namespace companion;

namespace {

EstimatorConfig corner() {
  using T = TerrainMap::Triangle;
  EstimatorConfig c;
  c.initial_pose.x_m = .16;
  c.initial_pose.y_m = 0;
  c.initial_covariance *= .02;
  c.terrain = std::make_shared<TerrainMap>(std::vector<T>{
      T{Eigen::Vector3f(2, -3, -2), Eigen::Vector3f(2, 3, -2), Eigen::Vector3f(2, 3, 2)},
      T{Eigen::Vector3f(2, -3, -2), Eigen::Vector3f(2, 3, 2), Eigen::Vector3f(2, -3, 2)},
      T{Eigen::Vector3f(0, .3, -2), Eigen::Vector3f(3, .3, -2), Eigen::Vector3f(3, .3, 2)},
      T{Eigen::Vector3f(0, .3, -2), Eigen::Vector3f(3, .3, 2), Eigen::Vector3f(0, .3, 2)}});
  c.tof_mounts[0].horizontal_fov_rad = c.tof_mounts[0].vertical_fov_rad = kPi / 4;
  return c;
}

TofFrame frameAt(const EstimatorConfig& config, const Eigen::Vector3d& actual, uint64_t stamp) {
  TofFrame frame;
  frame.sensor_index = 0;
  frame.sim_time_us = stamp;
  for (int cell = 0; cell < 64; ++cell) {
    TerrainMap::Hit hit;
    if (config.terrain->raycast(actual, Estimator::tofRayBody(config.tof_mounts[0], cell / 8, cell % 8), 4, hit)) {
      frame.valid[cell] = 1;
      frame.distance_m[cell] = hit.depth_m;
    }
  }
  return frame;
}

void printReport(const char* tag, const FusionReport& r) {
  std::printf(
      "%s accepted=%d stale=%d gated=%d degenerate=%d inliers=%d rms=%.9f rank=%d translation=%.9f yaw=%.9f "
      "dx=%.9f dy=%.9f support=%d/%d recovery_gate=%s reason=%s\n",
      tag, r.accepted ? 1 : 0, r.stale ? 1 : 0, r.gated ? 1 : 0, r.degenerate ? 1 : 0, r.inliers, r.innovation_norm,
      r.fit_rank, r.fit_translation_m, r.fit_yaw_rad, r.fit_dx_m, r.fit_dy_m, r.support_retained, r.support_initial,
      r.recovery_gate.c_str(), r.reason.c_str());
}

void printPose(const char* tag, const Estimator& e) {
  const auto s = e.estimate();
  std::printf("%s pose=(%.9f,%.9f) yaw=%.9f xy_structural_valid=%d\n", tag, s.pose.x_m, s.pose.y_m, s.pose.yaw_rad,
              s.xy_structural_valid ? 1 : 0);
}

// 在先验位姿上逐 cell 复算点到面残差分布，说明权重随残差衰减的实际输入。
void printResidualHistogram(const char* tag, const EstimatorConfig& config, const TofFrame& frame) {
  const auto& mount = config.tof_mounts[0];
  const Eigen::Vector3d origin(config.initial_pose.x_m, config.initial_pose.y_m, config.initial_pose.z_m);
  int small = 0, medium = 0, large = 0;
  double max_abs = 0;
  for (int cell = 0; cell < 64; ++cell) {
    if (!frame.valid[cell]) continue;
    const double d = frame.distance_m[cell];
    const Eigen::Vector3d ray = Estimator::tofRayBody(mount, cell / 8, cell % 8);
    TerrainMap::Hit hit;
    if (!config.terrain->raycast(origin, ray, d + config.terrain_range_gate_m, hit)) continue;
    const double residual = hit.normal.dot(origin + d * ray - hit.point);
    if (std::abs(residual) <= config.tof_sigma_m) ++small;
    else if (std::abs(residual) <= 3 * config.tof_sigma_m) ++medium;
    else ++large;
    max_abs = std::max(max_abs, std::abs(residual));
  }
  std::printf("%s residual_cells<=sigma=%d (sigma,3sigma]=%d >3sigma=%d max_abs=%.9f\n", tag, small, medium, large,
              max_abs);
}

}  // namespace

int main() {
  const Eigen::Vector3d origin = Eigen::Vector3d::Zero();

  // A：严格信任域，先验 x 偏 +0.16 m，实际位姿在原点。
  {
    auto c = corner();
    const auto frame = frameAt(c, origin, 1000000);
    printResidualHistogram("A-hist", c, frame);
    Estimator strict(c);
    printReport("A-strict", strict.fuseTof(frame));
  }
  // B：bounded recovery 序列，同一帧三次曝光。
  {
    auto c = corner();
    Estimator estimator(c);
    printReport("B-1", estimator.fuseTof(frameAt(c, origin, 1000000), true));
    printReport("B-2", estimator.fuseTof(frameAt(c, origin, 1020000), true));
    printReport("B-3", estimator.fuseTof(frameAt(c, origin, 1060000), true));
    printPose("B-final", estimator);
  }
  // C：0.3 m 大跳变，先验偏 (+0.3,-0.3)。
  {
    auto c = corner();
    c.initial_pose.x_m = .3;
    c.initial_pose.y_m = -.3;
    Estimator estimator(c);
    for (uint64_t stamp : {1000000u, 1060000u, 1120000u}) printReport("C", estimator.fuseTof(frameAt(c, origin, stamp), true));
    printPose("C-final", estimator);
  }
  // D：候选变化与退出恢复。
  {
    auto c = corner();
    Estimator estimator(c);
    printReport("D-1", estimator.fuseTof(frameAt(c, origin, 1000000), true));
    printReport("D-2", estimator.fuseTof(frameAt(c, {-0.06, 0, 0}, 1060000), true));
    printReport("D-3", estimator.fuseTof(frameAt(c, origin, 1080000), true));
    printReport("D-4", estimator.fuseTof(frameAt(c, origin, 1100000), false));
    printReport("D-5", estimator.fuseTof(frameAt(c, origin, 1160000), true));
    printReport("D-6", estimator.fuseTof(frameAt(c, origin, 1220000), true));
  }
  return 0;
}
