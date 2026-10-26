// 验证 IMU 加速度中“随估计航向旋转的分量”这一模型的观测行为：
// 均值按当前航向旋转该分量、F 的航向列与均值的数值导数一致、固定世界重力/偏置不旋转、
// 不带该分量时保持独立 ENU 旧行为，以及无效/过期/清除路径安全。
// 断言基于物理模型与实测数值差分，不复制实现公式。
#include <cassert>
#include <cmath>
#include <limits>
#include <Eigen/Eigenvalues>
#include "companion/estimator.hpp"

using namespace companion;

namespace {
constexpr uint64_t kT0 = 1000000;
constexpr double kDt = 0.02;
// 参考航向、参考航向下随航向旋转的 ENU 分量、固定世界向量（重力与偏置之和）。
constexpr double kRefYaw = 0.40;
const Eigen::Vector3d kRotatingRef(0.52, -0.31, 0.07);
const Eigen::Vector3d kFixedWorld(0.05, -0.02, -9.80665);
const Eigen::Vector3d kNetRef = kRotatingRef + kFixedWorld;

Eigen::Vector3d rotZ(double angle, const Eigen::Vector3d& v) {
  const double c = std::cos(angle), s = std::sin(angle);
  return Eigen::Vector3d(c * v.x() - s * v.y(), s * v.x() + c * v.y(), v.z());
}

// 物理模型：估计航向为 yaw 时的净加速度 = Rz(yaw-ref)*rot + 固定世界向量。
Eigen::Vector3d modelAccel(double yaw) { return rotZ(yaw - kRefYaw, kRotatingRef) + kFixedWorld; }

EstimatorConfig baseConfig(double yaw) {
  EstimatorConfig c; c.vehicle_id = 0;
  c.initial_pose.x_m = 1.5; c.initial_pose.y_m = -0.7; c.initial_pose.z_m = 0.25;
  c.initial_pose.roll_rad = 0; c.initial_pose.pitch_rad = 0; c.initial_pose.yaw_rad = yaw;
  c.initial_covariance = Eigen::Matrix<double, 7, 7>::Zero();
  c.use_baro_fallback = false;
  return c;
}

ImuSample imuAt(uint64_t t, double yaw, bool yaw_dependent) {
  ImuSample s; s.sim_time_us = t; s.attitude_valid = true;
  s.roll_flu_rad = 0; s.pitch_flu_rad = 0; s.yaw_enu_rad = yaw;
  s.acceleration_valid = true; s.acceleration_enu_mps2 = kNetRef;
  if (yaw_dependent) s.acceleration_yaw_dependence = YawDependentAcceleration{kRefYaw, kRotatingRef};
  return s;
}

struct Run { Eigen::Vector3d p, v; Eigen::Matrix<double, 7, 7> P; };

// 以给定初始航向与协方差 prime 一条初始 IMU 后推进 kDt。
Run step(double yaw, const Eigen::Matrix<double, 7, 7>& P0, bool yaw_dependent) {
  EstimatorConfig c = baseConfig(yaw); c.initial_covariance = P0;
  Estimator est(c); est.reset(kT0);
  est.predict(imuAt(kT0, yaw, yaw_dependent));
  est.advanceTo(kT0 + static_cast<uint64_t>(std::llround(kDt * 1e6)));
  const auto e = est.estimate();
  Run r; r.p = Eigen::Vector3d(e.pose.x_m, e.pose.y_m, e.pose.z_m); r.v = e.velocity_enu_mps; r.P = e.covariance;
  return r;
}

Eigen::Matrix<double, 7, 7> yawOnlyCovariance(double yaw_variance) {
  Eigen::Matrix<double, 7, 7> P = Eigen::Matrix<double, 7, 7>::Zero();
  P(3, 3) = yaw_variance;
  return P;
}
}

int main() {
  const double dt2 = 0.5 * kDt * kDt;
  const Eigen::Vector3d p0(1.5, -0.7, 0.25);

  // 1) 不带旋转分量：加速度为固定 ENU，均值与航向无关，F 无航向耦合。
  {
    const Run a = step(kRefYaw, yawOnlyCovariance(1.0), false);
    const Run b = step(kRefYaw + 0.5, yawOnlyCovariance(1.0), false);
    assert((a.v - kNetRef * kDt).norm() < 1e-12);
    assert((b.v - a.v).norm() == 0.0);
    assert((b.p - a.p).norm() == 0.0);
    for (int i = 0; i < 7; ++i)
      if (i != 3) { assert(std::abs(a.P(i, 3)) < 1e-15); assert(std::abs(a.P(3, i)) < 1e-15); }
  }

  // 2) 带旋转分量且参考航向≠当前航向：均值等于物理模型。
  {
    const double yaw = kRefYaw + 0.5;
    const Run r = step(yaw, yawOnlyCovariance(1.0), true);
    const Eigen::Vector3d a = modelAccel(yaw);
    assert((r.v - a * kDt).norm() < 1e-12);
    assert((r.p - (p0 + a * dt2)).norm() < 1e-12);
  }

  // 3) 固定世界重力/偏置不随航向旋转：两个航向之差只含旋转分量的差。
  {
    const double y1 = kRefYaw + 0.5, y2 = kRefYaw - 0.3;
    const Run a = step(y1, yawOnlyCovariance(1.0), true);
    const Run b = step(y2, yawOnlyCovariance(1.0), true);
    const Eigen::Vector3d expected = (rotZ(y1 - kRefYaw, kRotatingRef) - rotZ(y2 - kRefYaw, kRotatingRef)) * kDt;
    assert((a.v - b.v - expected).norm() < 1e-12);
  }

  // 4) 协方差航向交叉项 == 航向方差 × 均值的实测数值导数。
  {
    const double yaw = kRefYaw + 0.5, h = 1e-5, var = 1.0;
    const Run plus = step(yaw + h, yawOnlyCovariance(var), true);
    const Run minus = step(yaw - h, yawOnlyCovariance(var), true);
    const Run mid = step(yaw, yawOnlyCovariance(var), true);
    const Eigen::Vector3d dp_dyaw = (plus.p - minus.p) / (2 * h);
    const Eigen::Vector3d dv_dyaw = (plus.v - minus.v) / (2 * h);
    for (int i = 0; i < 3; ++i) {
      assert(std::abs(mid.P(i, 3) - var * dp_dyaw(i)) < 1e-10);
      assert(std::abs(mid.P(4 + i, 3) - var * dv_dyaw(i)) < 1e-10);
      assert(std::abs(mid.P(3, i) - mid.P(i, 3)) < 1e-15);
      assert(std::abs(mid.P(3, 4 + i) - mid.P(4 + i, 3)) < 1e-15);
    }
    assert(std::abs(mid.P(2, 3)) < 1e-15 && std::abs(mid.P(6, 3)) < 1e-15);
    assert(dp_dyaw.head<2>().norm() > 1e-5 && dv_dyaw.head<2>().norm() > 1e-3);
  }

  // 5) 一般协方差下传播后仍对称、PSD。
  {
    Eigen::Matrix<double, 7, 7> P = Eigen::Matrix<double, 7, 7>::Zero();
    P.diagonal() << 0.04, 0.04, 0.01, 0.09, 0.25, 0.25, 0.04;
    P(0, 3) = P(3, 0) = 0.01; P(4, 3) = P(3, 4) = -0.02;
    const Run r = step(kRefYaw + 0.4, P, true);
    assert(r.P.allFinite());
    assert((r.P - r.P.transpose()).norm() < 1e-12);
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 7, 7>> solver(r.P);
    assert(solver.eigenvalues().minCoeff() > -1e-9);
  }

  // 6) 无效加速度、非有限元数据、运行时非有限保护、过期加速度与清除路径。
  {
    // 无效加速度：丢弃本条加速度，不推进速度。
    Estimator est(baseConfig(kRefYaw + 0.5)); est.reset(kT0);
    ImuSample s = imuAt(kT0, kRefYaw + 0.5, true); s.acceleration_valid = false;
    est.predict(s); est.advanceTo(kT0 + 20000);
    assert(est.estimate().velocity_enu_mps.norm() == 0.0);

    // 非有限元数据（NaN/Inf 参考航向、Inf 旋转分量）：丢弃本条加速度并清空耦合，姿态/陀螺仍更新航向。
    for (int mode = 0; mode < 3; ++mode) {
      Estimator bad(baseConfig(kRefYaw)); bad.reset(kT0);
      bad.predict(imuAt(kT0, kRefYaw, true));
      bad.advanceTo(kT0 + 20000);
      assert(bad.estimate().velocity_enu_mps.norm() > 1e-6);
      ImuSample b = imuAt(kT0 + 20000, kRefYaw + 0.1, true);
      if (mode == 0) b.acceleration_yaw_dependence->reference_yaw_rad = std::nan("");
      else if (mode == 1) b.acceleration_yaw_dependence->reference_yaw_rad = std::numeric_limits<double>::infinity();
      else b.acceleration_yaw_dependence->rotating_enu_mps2 = Eigen::Vector3d(1, 2, std::numeric_limits<double>::infinity());
      bad.predict(b);
      const auto e = bad.estimate();
      assert(e.covariance.allFinite());
      assert(std::abs(e.pose.yaw_rad - (kRefYaw + 0.1)) < 1e-12);
      bad.advanceTo(kT0 + 40000);
      assert((bad.estimate().velocity_enu_mps - e.velocity_enu_mps).norm() == 0.0);
    }

    // 运行时非有限保护：有限但极端的分量使本步均值溢出时拒用加速度，协方差保持有限。
    Estimator guard(baseConfig(kRefYaw)); guard.reset(kT0);
    ImuSample g; g.sim_time_us = kT0; g.attitude_valid = true; g.yaw_enu_rad = kRefYaw;
    g.acceleration_valid = true; g.acceleration_enu_mps2 = kNetRef;
    g.acceleration_yaw_dependence = YawDependentAcceleration{kRefYaw + 3.141592653589793, Eigen::Vector3d(1e308, 0, 0)};
    guard.predict(g); guard.advanceTo(kT0 + 20000);
    assert(guard.estimate().velocity_enu_mps.norm() == 0.0);
    assert(guard.estimate().covariance.allFinite());

    // 过期加速度：超过 100 ms 未更新后不再使用（速度不再增长）。
    Estimator stale(baseConfig(kRefYaw + 0.5)); stale.reset(kT0);
    stale.predict(imuAt(kT0, kRefYaw + 0.5, true));
    stale.advanceTo(kT0 + 200000);
    const double v_stale = stale.estimate().velocity_enu_mps.norm();
    assert(v_stale > 0.0);
    stale.advanceTo(kT0 + 400000);
    assert(stale.estimate().velocity_enu_mps.norm() == v_stale);

    // reset / 着陆清除 / 接触清除：保持加速度与旋转分量一起清空，随后不再产生速度。
    Estimator rst(baseConfig(kRefYaw + 0.5)); rst.reset(kT0);
    rst.predict(imuAt(kT0, kRefYaw + 0.5, true));
    rst.reset(kT0); rst.advanceTo(kT0 + 20000);
    assert(rst.estimate().velocity_enu_mps.norm() == 0.0);

    Estimator land(baseConfig(kRefYaw + 0.5)); land.reset(kT0);
    land.predict(imuAt(kT0, kRefYaw + 0.5, true));
    land.advanceTo(kT0 + 20000);
    land.resetInertialVelocityWhileLanded(kT0 + 20000);
    land.advanceTo(kT0 + 40000);
    assert(land.estimate().velocity_enu_mps.norm() == 0.0);

    Estimator contact(baseConfig(kRefYaw + 0.5)); contact.reset(kT0);
    contact.predict(imuAt(kT0, kRefYaw + 0.5, true));
    contact.advanceTo(kT0 + 20000);
    const auto pre = contact.estimate();
    assert(contact.fuseMapContact(pre.sim_time_us, Eigen::Vector3d::UnitX(), pre.pose.x_m + 0.02).accepted);
    const auto at_contact = contact.estimate();
    contact.advanceTo(at_contact.sim_time_us + 20000);
    assert((contact.estimate().velocity_enu_mps - at_contact.velocity_enu_mps).norm() == 0.0);

    // 长时间缺口：放弃旧加速度并扩大协方差，状态保持有限。
    Estimator gap(baseConfig(kRefYaw + 0.5)); gap.reset(kT0);
    gap.predict(imuAt(kT0, kRefYaw + 0.5, true));
    gap.advanceTo(kT0 + 3000000);
    gap.advanceTo(kT0 + 3020000);
    assert(gap.estimate().velocity_enu_mps.norm() == 0.0);
    assert(gap.estimate().covariance.allFinite());
  }

  // 7) 新耦合分支的预测溢出保护：均值 a 与雅可比 da 都有限，但 F P Fᵀ 溢出时（此处 f(5,3)=1e200*0.02=2e198，
  //    P_yaw=1 → f(5,3)²=4e396 > double 上限），丢弃保持加速度与耦合后按 a=0、da=0 重算本步。
  {
    EstimatorConfig c = baseConfig(0.0);
    c.initial_covariance = yawOnlyCovariance(1.0);
    Estimator est(c); est.reset(kT0);
    ImuSample s; s.sim_time_us = kT0; s.attitude_valid = true;
    s.roll_flu_rad = 0; s.pitch_flu_rad = 0; s.yaw_enu_rad = 0.0;
    s.acceleration_valid = true; s.acceleration_enu_mps2 = Eigen::Vector3d::Zero();
    s.acceleration_yaw_dependence = YawDependentAcceleration{0.0, Eigen::Vector3d(1e200, 0, 0)};
    est.predict(s); est.advanceTo(kT0 + 20000);
    const auto e = est.estimate();
    assert(e.covariance.allFinite());
    assert(e.velocity_enu_mps.norm() == 0.0);
    assert(std::abs(e.pose.x_m - 1.5) < 1e-12 && std::abs(e.pose.y_m + 0.7) < 1e-12);
    est.advanceTo(kT0 + 40000);
    assert(est.estimate().covariance.allFinite());
    assert(est.estimate().velocity_enu_mps.norm() == 0.0);
  }
  return 0;
}
