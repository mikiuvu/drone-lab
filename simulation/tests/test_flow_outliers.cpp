// 光流协方差感知新息门的定向回归：拒绝明显不一致的单帧，同时保留正常启动、
// 合法加速、延迟姿态，并核对拒绝帧不刷新时效、超时失效与随后的正常恢复。
#include <cassert>
#include <cmath>
#include <Eigen/Geometry>

#include "companion/estimator.hpp"

namespace {
using namespace companion;

EstimatorConfig config(int id) {
  EstimatorConfig c;
  c.vehicle_id = id;
  c.initial_covariance.setIdentity();
  c.initial_pose.z_m = 1.0;
  return c;
}

void stepImu(Estimator& e, uint64_t t, const Eigen::Vector3d& accel) {
  ImuSample imu;
  imu.sim_time_us = t;
  imu.attitude_valid = true;
  imu.acceleration_valid = true;
  imu.acceleration_enu_mps2 = accel;
  e.predict(imu);
}

// 以恒定机体前向速度驱动 50 Hz 光流，使速度与协方差收敛到稳态；每一步都应接受。
void warmup(Estimator& e, uint64_t t0, int steps, double vx) {
  for (int i = 0; i < steps; ++i) {
    const uint64_t t = t0 + static_cast<uint64_t>(i) * 20000;
    stepImu(e, t, Eigen::Vector3d::Zero());
    e.fuseHeightAssist({t, 1.0, "SIM_HEIGHT_ASSIST"});
    assert(e.fuseOpticalFlow({t, vx, 0.0, 0.95, 4e-4}).accepted);
  }
}

// 单帧高 quality、各方向明显错误的速度必须被门拒绝，且不改变状态、不刷新光流时效。
void singleFrameOutliersRejected() {
  const Eigen::Vector2d deltas[] = {{3, 0}, {-3, 0}, {0, 3}, {0, -3}, {4, 4}};
  for (const auto& delta : deltas) {
    Estimator e(config(1));
    warmup(e, 1000000, 200, 0.5);
    const uint64_t t = 1000000 + 200 * 20000;
    stepImu(e, t, Eigen::Vector3d::Zero());
    e.fuseHeightAssist({t, 1.0, "SIM_HEIGHT_ASSIST"});
    const auto before = e.estimate();
    const auto report = e.fuseOpticalFlow({t, 0.5 + delta.x(), delta.y(), 0.95, 4e-4});
    assert(report.gated && !report.accepted && report.reason == "flow_innovation_gated");
    const auto after = e.estimate();
    // 拒绝帧不执行测量更新：同一时刻的位置、速度、协方差与航向都保持预测后的值。
    assert(after.pose.x_m == before.pose.x_m);
    assert(after.pose.y_m == before.pose.y_m);
    assert(after.pose.z_m == before.pose.z_m);
    assert((after.velocity_enu_mps - before.velocity_enu_mps).norm() == 0);
    assert((after.covariance - before.covariance).norm() == 0);
    assert(std::abs(wrapAngle(after.pose.yaw_rad - before.pose.yaw_rad)) == 0);
    // 拒绝报告仍给出真实新息幅度，便于日志定位异常帧。
    assert(std::abs(report.innovation_norm - delta.norm()) < 1e-6);
    assert(after.xy_valid && after.flow_valid);
    // 紧随其后的正常帧仍被接受。
    const uint64_t next = t + 20000;
    stepImu(e, next, Eigen::Vector3d::Zero());
    e.fuseHeightAssist({next, 1.0, "SIM_HEIGHT_ASSIST"});
    assert(e.fuseOpticalFlow({next, 0.5, 0.0, 0.95, 4e-4}).accepted);
  }
}

// 正常启动与合法加速不应被误拒。
void consistentDynamicsAccepted() {
  // 复刻既有启动帧：小协方差下 0.447 m/s 的速度新息（Mahalanobis ≈ 9.95）必须接受。
  {
    EstimatorConfig c = config(2);
    c.initial_covariance.setIdentity();
    c.initial_covariance *= 0.02;
    c.initial_covariance(3, 3) = 0.01;
    c.initial_pose.roll_rad = 0.2;
    c.initial_pose.pitch_rad = -0.15;
    c.initial_pose.yaw_rad = 0.4;
    Estimator e(c);
    const Eigen::Matrix3d r = (Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(-0.15, Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitX())).toRotationMatrix();
    const Eigen::Vector3d body = r.transpose() * Eigen::Vector3d(0.4, 0.2, 0);
    assert(e.fuseOpticalFlow({900000, body.x(), body.y(), 1.0, 1e-4}).accepted);
  }
  // 2 m/s² 加速：模型由 IMU 积分，光流给出一致速度，全程接受。
  {
    Estimator e(config(3));
    double v = 0.0;
    uint64_t t = 1000000;
    int gated = 0;
    for (int i = 0; i < 200; ++i) {
      stepImu(e, t, Eigen::Vector3d(2, 0, 0));
      e.fuseHeightAssist({t, 1.0, "SIM_HEIGHT_ASSIST"});
      if (!e.fuseOpticalFlow({t, v, 0.0, 0.95, 4e-4}).accepted) ++gated;
      v += 2.0 * 0.02;
      t += 20000;
    }
    assert(gated == 0);
  }
}

// 延迟姿态：光流曝光早于最新 IMU，用历史姿态插值，残差近零，必须接受。
void delayedAttitudeAccepted() {
  const auto rotate = [](double roll, double pitch, double yaw) {
    return (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX())).toRotationMatrix();
  };
  for (const double turn : {-0.8, 0.8}) {
    EstimatorConfig c = config(4);
    c.initial_pose.yaw_rad = 0.4;
    c.initial_pose.roll_rad = 0.2;
    c.initial_pose.pitch_rad = -0.15;
    c.initial_covariance(3, 3) = 1e-12;
    Estimator e(c);
    const Eigen::Vector3d seed = rotate(0.2, -0.15, 0.4).transpose() * Eigen::Vector3d(0.6, -0.3, 0);
    assert(e.fuseOpticalFlow({900000, seed.x(), seed.y(), 1.0, 1e-4}).accepted);
    ImuSample imu;
    imu.sim_time_us = 1000000;
    imu.attitude_valid = true;
    imu.roll_flu_rad = 0.2;
    imu.pitch_flu_rad = -0.15;
    imu.yaw_enu_rad = -0.7;
    imu.acceleration_valid = true;
    imu.acceleration_enu_mps2 = Eigen::Vector3d::Zero();
    e.predict(imu);
    imu.sim_time_us = 1100000;
    imu.yaw_enu_rad += turn;
    e.predict(imu);
    const auto before = e.estimate();
    const Eigen::Vector3d exposure = rotate(0.2, -0.15, 0.4 + turn * 0.5).transpose() *
        before.velocity_enu_mps;
    const auto fused = e.fuseOpticalFlow({1050000, exposure.x(), exposure.y(), 1.0, 1e-4});
    assert(fused.accepted && fused.innovation_norm < 1e-9);
  }
}

// 拒绝帧不刷新光流时效：越过 flow_timeout_us 后 flow_valid 失效，随后正常帧恢复。
void rejectedFrameTimesOutThenRecovers() {
  Estimator e(config(5));
  warmup(e, 1000000, 200, 0.5);
  const uint64_t last_accepted = 1000000 + 199 * 20000;
  const uint64_t t = last_accepted + 20000;
  stepImu(e, t, Eigen::Vector3d::Zero());
  e.fuseHeightAssist({t, 1.0, "SIM_HEIGHT_ASSIST"});
  assert(e.fuseOpticalFlow({t, 3.5, 0.0, 0.95, 4e-4}).gated);
  assert(e.estimate().flow_valid);                 // 仍由此前接受的帧维持
  const uint64_t later = last_accepted + 500001;   // 越过光流超时
  e.advanceTo(later);
  assert(!e.estimate().flow_valid);
  stepImu(e, later, Eigen::Vector3d::Zero());
  e.fuseHeightAssist({later, 1.0, "SIM_HEIGHT_ASSIST"});
  assert(e.fuseOpticalFlow({later, 0.5, 0.0, 0.95, 4e-4}).accepted);
  assert(e.estimate().flow_valid);
}

}  // namespace

int main() {
  singleFrameOutliersRejected();
  consistentDynamicsAccepted();
  delayedAttitudeAccepted();
  rejectedFrameTimesOutThenRecovers();
  return 0;
}
