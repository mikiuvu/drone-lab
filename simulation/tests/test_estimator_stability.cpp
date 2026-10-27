#include <cassert>
#include <cmath>
#include <Eigen/Eigenvalues>
#include "companion/estimator.hpp"

using namespace companion;

static EstimatorConfig config() {
  EstimatorConfig c;
  c.initial_covariance.setIdentity();
  c.initial_covariance *= 0.02;
  c.initial_pose.z_m = 0.2;
  return c;
}

// 协方差必须半正定：非 PSD 的初值会造出物理上不存在的相关性，用它验证滤波行为没有意义。
static void assertPsd(const Eigen::Matrix<double,7,7>& covariance,double tolerance=1e-9) {
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double,7,7>> solver(covariance);
  assert(solver.info()==Eigen::Success);
  assert(solver.eigenvalues().minCoeff()>-tolerance);
}

// 初值沿用 run_20261027_084803 车辆 3 在 55.701 s 记录的 P(x,x)=0.156123、P(x,vz)=0.966435、
// P(vz,vz)=8.09673，构成半正定块：P(x,vz)²=0.934 小于 P(x,x)·P(vz,vz)=1.264。
static EstimatorConfig heightConfig() {
  EstimatorConfig c;
  c.initial_pose.z_m = 1.0;
  c.initial_covariance.setZero();
  c.initial_covariance(0, 0) = c.initial_covariance(1, 1) = 0.156123;
  c.initial_covariance(2, 2) = 1e-4;
  c.initial_covariance(3, 3) = 1e-6;
  c.initial_covariance(4, 4) = c.initial_covariance(5, 5) = 0.011;
  c.initial_covariance(6, 6) = 8.09673;
  c.initial_covariance(0, 6) = c.initial_covariance(6, 0) = 0.966435;
  return c;
}

static Eigen::Matrix3d bodyRotation(const Pose3& pose) {
  return (Eigen::AngleAxisd(pose.yaw_rad, Eigen::Vector3d::UnitZ()) *
          Eigen::AngleAxisd(pose.pitch_rad, Eigen::Vector3d::UnitY()) *
          Eigen::AngleAxisd(pose.roll_rad, Eigen::Vector3d::UnitX())).toRotationMatrix();
}

// 两帧高度辅助把 vz 改写为差商后，紧接着一条正常二维光流（新息 9.7 mm/s）：
// 旧实现保留 P(x,vz)=0.966 与 P(vz,vz)=8.10，水平位置被拉动约 1 cm。
static void heightAssistTiltedFlow() {
  Estimator estimator(heightConfig());
  estimator.reset(1000000);
  assertPsd(estimator.estimate().covariance);
  ImuSample imu;
  imu.sim_time_us = 1000000;
  imu.attitude_valid = true;
  imu.pitch_flu_rad = 0.01536;
  imu.acceleration_valid = true;
  imu.acceleration_enu_mps2 = Eigen::Vector3d::Zero();
  estimator.predict(imu);
  assert(estimator.fuseHeightAssist({1000000, 1.0, "SIM_HEIGHT_ASSIST"}).accepted);
  assert(estimator.fuseHeightAssist({1020000, 1.0002, "SIM_HEIGHT_ASSIST"}).accepted);
  const auto before = estimator.estimate();
  assertPsd(before.covariance);
  assert(std::abs(before.velocity_enu_mps.z() - 0.01) < 1e-9);
  assert(before.vz_derived_from_height);
  const Eigen::Vector2d body =
      (bodyRotation(before.pose).transpose() * before.velocity_enu_mps).head<2>();
  const auto report =
      estimator.fuseOpticalFlow({1020000, body.x() + 0.0097, body.y(), 0.95, 0.0004});
  assert(report.accepted);
  const auto after = estimator.estimate();
  assertPsd(after.covariance);
  assert(std::abs(after.pose.x_m - before.pose.x_m) < 1e-3);
  assert(std::abs(after.pose.y_m - before.pose.y_m) < 1e-6);
  assert(std::abs(after.velocity_enu_mps.z() - before.velocity_enu_mps.z()) < 0.04);
}

// vz 由相邻高度差商决定，误差只来自两次独立高度噪声：Var(vz)=2σh²/dt²，
// 与最新高度共用 Cov(z,vz)=σh²/dt；与其余状态不相关。
static void heightAssistCovariance() {
  Estimator estimator(heightConfig());
  estimator.reset(1000000);
  assertPsd(estimator.estimate().covariance);
  assert(estimator.fuseHeightAssist({1000000, 1.0, "SIM_HEIGHT_ASSIST"}).accepted);
  assertPsd(estimator.estimate().covariance);
  assert(estimator.fuseHeightAssist({1020000, 1.02, "SIM_HEIGHT_ASSIST"}).accepted);
  const auto estimate = estimator.estimate();
  assertPsd(estimate.covariance);
  const double sigma2 = estimator.config().height_sigma_m * estimator.config().height_sigma_m;
  const double dt = 0.02;
  assert(std::abs(estimate.covariance(6, 6) - 2.0 * sigma2 / (dt * dt)) < 1e-9);
  assert(std::abs(estimate.covariance(2, 6) - sigma2 / dt) < 1e-9);
  assert(std::abs(estimate.covariance(2, 2) - sigma2) < 1e-12);
  assert(std::abs(estimate.covariance(0, 6)) < 1e-12);
  assert(std::abs(estimate.covariance(1, 6)) < 1e-12);
  assert(std::abs(estimate.covariance(4, 6)) < 1e-12);
  assert(estimate.covariance.allFinite());
  for (int i = 0; i < 7; ++i)
    for (int j = 0; j < 7; ++j)
      assert(std::abs(estimate.covariance(i, j) - estimate.covariance(j, i)) < 1e-12);
  assert(std::abs(estimate.velocity_enu_mps.z() - 1.0) < 1e-9);
}

int main() {
  Estimator estimator(config());
  estimator.reset(1000000);
  const auto initial = estimator.estimate();
  assert(!initial.xy_valid);
  assert(initial.localization_mode == "INITIALIZING");
  assert(std::abs(initial.xy_uncertainty_m - 0.2) < 1e-12);
  assert(std::abs(initial.position_confidence - std::exp(-0.02)) < 1e-12);

  ImuSample imu;
  imu.sim_time_us = 1000000;
  imu.acceleration_valid = true;
  imu.acceleration_enu_mps2 = Eigen::Vector3d(0.8, -0.3, 0.0);
  estimator.predict(imu);
  estimator.advanceTo(2000000);
  const auto before = estimator.estimate();
  assert(before.velocity_enu_mps.head<2>().norm() > 0.1);

  const auto xy_before = before.pose;
  estimator.resetInertialVelocityWhileLanded(2100000);
  const auto landed = estimator.estimate();
  assert(landed.velocity_enu_mps.norm() == 0.0);
  assert(landed.pose.x_m == xy_before.x_m);
  assert(landed.pose.y_m == xy_before.y_m);
  assert(landed.pose.z_m == xy_before.z_m);

  estimator.advanceTo(3000000);
  const auto after = estimator.estimate();
  assert(after.velocity_enu_mps.norm() == 0.0);
  assert(std::abs(after.pose.x_m - landed.pose.x_m) < 1e-12);
  assert(std::abs(after.pose.y_m - landed.pose.y_m) < 1e-12);
  assert(after.covariance.allFinite());
  imu.sim_time_us = 3010000;
  estimator.predict(imu);
  estimator.advanceTo(3030000);
  assert(estimator.estimate().velocity_enu_mps.x() > 0.0);
  estimator.resetInertialVelocityWhileLanded(3000000);
  assert(estimator.estimate().velocity_enu_mps.x() > 0.0);
  estimator.resetInertialVelocityWhileLanded();
  assert(estimator.estimate().velocity_enu_mps.norm() == 0.0);
  const auto pre_contact=estimator.estimate();
  assert(estimator.fuseMapContact(pre_contact.sim_time_us,Eigen::Vector3d::UnitX(),pre_contact.pose.x_m+.05).accepted);
  const auto contact=estimator.estimate();
  assert(contact.pose.x_m>pre_contact.pose.x_m);
  assert(contact.pose.y_m==pre_contact.pose.y_m);
  assert(contact.pose.yaw_rad==pre_contact.pose.yaw_rad);
  assert(!estimator.fuseMapContact(pre_contact.sim_time_us,Eigen::Vector3d(2,0,0),1).accepted);
  heightAssistTiltedFlow();
  heightAssistCovariance();
  return 0;
}
