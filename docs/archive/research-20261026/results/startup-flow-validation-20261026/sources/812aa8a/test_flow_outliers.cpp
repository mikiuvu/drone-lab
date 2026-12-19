// 光流协方差感知新息门的定向回归：拒绝明显不一致的单帧，同时保留正常启动、
// 合法加速、延迟姿态，并核对拒绝帧不刷新时效、超时失效与随后的正常恢复。
#include <cassert>
#include <cmath>
#include <Eigen/Eigenvalues>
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
    const auto report = e.fuseOpticalFlow({t, vx, 0.0, 0.95, 4e-4});
    assert(report.accepted && report.innovation_nis.has_value());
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
    // 拒绝报告仍给出真实新息幅度与 NIS，便于日志定位异常帧。
    assert(std::abs(report.innovation_norm - delta.norm()) < 1e-6);
    assert(report.innovation_nis.has_value() && *report.innovation_nis > 13.816);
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

// 已确认接触冲量事件：IMU 加速度不可信的 400 ms 窗口内，真实减速/反向仍应融合，位置相对真值
// 不出现米级漂移；无事件时同样的减速会被门拒绝（对照）。
void contactImpulseWindowFusesDeceleration() {
  struct Outcome { int gated; double pos_error; };
  const auto run = [](bool with_event) -> Outcome {
    Estimator e(config(6));
    const double dt = 0.02;
    double truth_x = 0.0;  // 真值位置按采样时间定义：t0 为 0，之后对分段线性速度梯形积分
    double v_prev = 1.5;
    uint64_t t = 1000000;
    // 1.5 m/s 稳态预热，建立速度与位置估计。
    for (int i = 0; i < 200; ++i) {
      if (i > 0) truth_x += 0.5 * (v_prev + 1.5) * dt;
      v_prev = 1.5;
      stepImu(e, t, Eigen::Vector3d::Zero());
      e.fuseHeightAssist({t, 1.0, "SIM_HEIGHT_ASSIST"});
      assert(e.fuseOpticalFlow({t, 1.5, 0.0, 0.95, 4e-4}).accepted);
      t += 20000;
    }
    // 接触后 400 ms：加速度无效，真实速度在 100 ms 内由 1.5 降到 -0.3 并保持。
    const uint64_t contact = t;
    int gated = 0;
    for (int i = 0; i < 20; ++i) {
      const double k = static_cast<double>(i);
      const double v = k < 5 ? 1.5 + (-0.3 - 1.5) * (k + 1) / 5.0 : -0.3;
      truth_x += 0.5 * (v_prev + v) * dt;
      v_prev = v;
      ImuSample imu;
      imu.sim_time_us = t;
      imu.attitude_valid = true;
      imu.acceleration_valid = false;
      imu.acceleration_enu_mps2 = Eigen::Vector3d::Zero();
      if (with_event) { imu.impulse_time_us = contact; imu.impulse_uncertainty_mps = 1.5; }
      e.predict(imu);
      e.fuseHeightAssist({t, 1.0, "SIM_HEIGHT_ASSIST"});
      const auto r = e.fuseOpticalFlow({t, v, 0.0, 0.95, 4e-4});
      assert(r.innovation_nis.has_value());
      if (!r.accepted) ++gated;
      t += 20000;
    }
    return Outcome{gated, std::abs(e.estimate().pose.x_m - truth_x)};
  };

  const Outcome with_event = run(true);
  assert(with_event.gated == 0);        // 事件窗口内真实减速全部融合
  assert(with_event.pos_error < 0.15);  // 位置相对真值无米级漂移
  const Outcome without_event = run(false);
  assert(without_event.gated > 0);      // 无事件时同样的减速被门拒绝
  assert(without_event.pos_error > 0.3);// 且留下明显位置偏移
}

// 事件窗口的连续白加速度过程噪声必须与积分步长无关：同一时长按 10 ms 与 20 ms 推进（无观测），
// 协方差近等，且保持对称半正定。
void impulseWindowNoiseIsStepSizeInvariant() {
  const auto covariance_after = [](uint64_t step_us) {
    Estimator e(config(7));
    ImuSample imu;
    imu.sim_time_us = 1000000;
    imu.attitude_valid = true;
    imu.acceleration_valid = true;
    imu.acceleration_enu_mps2 = Eigen::Vector3d::Zero();
    imu.impulse_time_us = 1000000;
    imu.impulse_uncertainty_mps = 3.0;
    e.predict(imu);
    for (uint64_t t = 1000000 + step_us; t <= 1000000 + 400000; t += step_us) e.advanceTo(t);
    return e.estimate().covariance;
  };
  const auto c10 = covariance_after(10000);
  const auto c20 = covariance_after(20000);
  assert((c10 - c20).norm() < 1e-9);
  for (const auto& c : {c10, c20}) {
    assert((c - c.transpose()).norm() < 1e-12);
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 7, 7>> solver(c);
    assert(solver.info() == Eigen::Success && solver.eigenvalues().minCoeff() > -1e-9);
  }
}

// 事件消费校验：同一事件时间重复注解只消费一次，乱序（更旧）与未来事件不消费，
// 事件窗口过期后不消费，reset 清空事件状态后同一事件时间可再次消费。
void impulseEventValidation() {
  const uint64_t t1 = 1000000;
  const auto seed = []() {
    Estimator e(config(8));
    ImuSample s;
    s.sim_time_us = 1000000;
    s.attitude_valid = true;
    s.acceleration_valid = true;
    s.acceleration_enu_mps2 = Eigen::Vector3d::Zero();
    e.predict(s);
    return e;
  };
  const auto sample_at = [](uint64_t t) {
    ImuSample s;
    s.sim_time_us = t;
    s.attitude_valid = true;
    s.acceleration_valid = true;
    s.acceleration_enu_mps2 = Eigen::Vector3d::Zero();
    return s;
  };

  // 重复注解只消费一次；乱序（更旧）事件被忽略。
  {
    Estimator e = seed();
    const double pvv0 = e.estimate().covariance(4, 4);
    ImuSample first = sample_at(t1 + 20000);
    first.impulse_time_us = t1; first.impulse_uncertainty_mps = 1.5;
    e.predict(first);
    const double pvv1 = e.estimate().covariance(4, 4);
    assert(pvv1 - pvv0 > 2.0);                 // 首次消费：注入约 Δv²=2.25
    ImuSample repeat = sample_at(t1 + 40000);
    repeat.impulse_time_us = t1; repeat.impulse_uncertainty_mps = 1.5;
    e.predict(repeat);
    const double pvv2 = e.estimate().covariance(4, 4);
    assert(pvv2 - pvv1 < 1.0);                 // 同一事件不重复注入冲量
    ImuSample older = sample_at(t1 + 60000);
    older.impulse_time_us = t1 - 1000; older.impulse_uncertainty_mps = 1.5;
    e.predict(older);
    assert(e.estimate().covariance(4, 4) - pvv2 < 1.0);  // 更旧事件被忽略
  }

  // 未来事件（事件时间晚于样本时间）不消费；到达该时间后同一事件可再处理。
  {
    Estimator e = seed();
    const double pvv0 = e.estimate().covariance(4, 4);
    ImuSample future = sample_at(t1 + 20000);
    future.impulse_time_us = t1 + 40000; future.impulse_uncertainty_mps = 1.5;
    e.predict(future);
    const double pvv1 = e.estimate().covariance(4, 4);
    assert(pvv1 - pvv0 < 1.0);                 // 未来事件未注入冲量
    ImuSample arrives = sample_at(t1 + 40000);
    arrives.impulse_time_us = t1 + 40000; arrives.impulse_uncertainty_mps = 1.5;
    e.predict(arrives);
    assert(e.estimate().covariance(4, 4) - pvv1 > 2.0);  // 到期后可消费
  }

  // 窗口过期事件不消费，且不锁死其后合法事件；reset 后同一事件时间可再次消费。
  {
    Estimator e = seed();
    ImuSample stale = sample_at(t1 + 500000);
    stale.impulse_time_us = t1; stale.impulse_uncertainty_mps = 1.5;
    e.predict(stale);
    const double pvv_stale = e.estimate().covariance(4, 4);
    ImuSample fresh = sample_at(t1 + 520000);
    fresh.impulse_time_us = t1 + 510000; fresh.impulse_uncertainty_mps = 1.5;
    e.predict(fresh);
    assert(e.estimate().covariance(4, 4) - pvv_stale > 2.0);  // 过期事件未锁死新事件
    e.reset(t1 + 520000);
    ImuSample again = sample_at(t1 + 520000);
    again.impulse_time_us = t1 + 510000; again.impulse_uncertainty_mps = 1.5;
    e.predict(again);
    assert(e.estimate().covariance(4, 4) - 1.0 > 2.0);        // reset 后同一事件时间可再消费
  }
}

// 事件窗在 20 ms 步中途结束时必须在窗口终点真实拆步：先推进 13 ms，再一次跨过 400 ms 终点，
// 与显式在终点拆分的路径协方差一致（F、均值传播与 Q 都用拆后的 dt）。
void impulseWindowSplitsAtEnd() {
  const uint64_t t_e = 1000000;
  const auto seed_event = []() {
    Estimator e(config(9));
    ImuSample s;
    s.sim_time_us = 1000000;
    s.attitude_valid = true;
    s.acceleration_valid = true;
    s.acceleration_enu_mps2 = Eigen::Vector3d::Zero();
    s.impulse_time_us = 1000000;
    s.impulse_uncertainty_mps = 1.5;
    e.predict(s);
    return e;
  };
  Estimator one = seed_event();    // 一次跨过窗口终点
  one.advanceTo(t_e + 13000);
  one.advanceTo(t_e + 407000);
  Estimator split = seed_event();  // 显式在窗口终点拆分
  split.advanceTo(t_e + 13000);
  split.advanceTo(t_e + 400000);
  split.advanceTo(t_e + 407000);
  const auto c1 = one.estimate().covariance;
  const auto c2 = split.estimate().covariance;
  assert((c1 - c2).norm() < 1e-9);
  for (const auto& c : {c1, c2}) {
    assert((c - c.transpose()).norm() < 1e-12);
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 7, 7>> solver(c);
    assert(solver.info() == Eigen::Success && solver.eigenvalues().minCoeff() > -1e-9);
  }
}

// 晚到事件：无观测下“准时事件再推进 100 ms”与“100 ms 后同事件晚到”协方差一致，
// 且事件引起的协方差增量对称半正定。
void impulseLateEventMatchesOnTime() {
  const uint64_t t_e = 1000000;
  const auto seed = [](bool with_event) {
    Estimator e(config(10));
    ImuSample s;
    s.sim_time_us = 1000000;
    s.attitude_valid = true;
    s.acceleration_valid = true;
    s.acceleration_enu_mps2 = Eigen::Vector3d::Zero();
    if (with_event) { s.impulse_time_us = 1000000; s.impulse_uncertainty_mps = 1.5; }
    e.predict(s);
    return e;
  };
  Estimator on_time = seed(true);
  on_time.advanceTo(t_e + 100000);
  Estimator late = seed(false);
  late.advanceTo(t_e + 100000);
  ImuSample s;
  s.sim_time_us = t_e + 100000;
  s.attitude_valid = true;
  s.acceleration_valid = true;
  s.acceleration_enu_mps2 = Eigen::Vector3d::Zero();
  s.impulse_time_us = t_e;
  s.impulse_uncertainty_mps = 1.5;
  const auto before = late.estimate().covariance;
  late.predict(s);
  const auto after = late.estimate().covariance;
  assert((on_time.estimate().covariance - after).norm() < 1e-9);
  assert((after - after.transpose()).norm() < 1e-12);
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 7, 7>> solver(after - before);
  assert(solver.info() == Eigen::Success && solver.eigenvalues().minCoeff() > -1e-9);
}

}  // namespace
int main() {
  singleFrameOutliersRejected();
  consistentDynamicsAccepted();
  delayedAttitudeAccepted();
  rejectedFrameTimesOutThenRecovers();
  contactImpulseWindowFusesDeceleration();
  impulseWindowNoiseIsStepSizeInvariant();
  impulseEventValidation();
  impulseWindowSplitsAtEnd();
  impulseLateEventMatchesOnTime();
  return 0;
}
