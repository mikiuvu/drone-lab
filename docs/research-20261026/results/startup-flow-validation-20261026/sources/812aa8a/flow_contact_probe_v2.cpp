// 离线最小反例（v2）：与 v1 相同的物理轨迹与观测，但真值位置按采样时间定义——x(t0)=0，之后
// 对分段线性速度用梯形积分（对本题的线性斜坡是精确的），消除 v1 中 truth 比滤波状态超前一个
// 采样步造成的固定偏置（v1 control 的 0.024 m 主要来自该偏置，不是滤波精度）。
// 估计器位置按自身零阶保持速度积分，故斜坡段仍有 O(0.5*|Δv|*dt) 的积分约定差，报告中单列。
// 事件注解由 -DIMPULSE_EVENT 控制：before 用 059a576 匹配头/库编译时不定义；after 用当前头/库
// 编译时定义，仅在接触用例设置 ImuSample.impulse_time_us/impulse_uncertainty_mps。
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>
#include <algorithm>

#include <Eigen/Core>

#include "companion/estimator.hpp"

using namespace companion;

namespace {

constexpr uint64_t kT0 = 1000000;
constexpr uint64_t kDt = 20000;   // 20 ms, 与飞行光流间隔一致
constexpr int kSteps = 250;       // 5 s
constexpr int kContact = 100;     // 3.0 s 处接触
constexpr int kSuppressSteps = 20; // 400 ms IMU 无效
constexpr int kRampSteps = 5;     // 100 ms 内完成减速/反弹
constexpr double kQuality = 0.95;
constexpr double kVariance = 4e-4;

enum class Truth { kConstant, kStop, kReverse };

struct Row {
  int step;
  double truth_v, truth_x;
  double est_x, est_vx, est_y;
  bool accepted, gated, stale;
  std::string reason;
  bool xy_valid, flow_valid;
};

EstimatorConfig makeConfig(int id) {
  EstimatorConfig c;
  c.vehicle_id = id;
  c.initial_pose.z_m = 1.0;
  c.initial_covariance = Eigen::Matrix<double, 7, 7>::Identity() * 0.25;
  return c;
}

double truthVelocity(Truth mode, double v0, int i) {
  if (mode == Truth::kConstant) return v0;
  const int k = i - kContact;
  const double target = (mode == Truth::kStop) ? 0.0 : -0.3;
  if (k < 0) return v0;
  if (k < kRampSteps) return v0 + (target - v0) * (k + 1) / static_cast<double>(kRampSteps);
  return target;
}

std::vector<Row> run(Truth mode, double v0, bool suppress_imu, bool inject_bad_frame, int id) {
  Estimator est(makeConfig(id));
  std::vector<Row> rows;
  double truth_x = 0.0;   // 位置在 t0
  double v_prev = 0.0;
  for (int i = 0; i < kSteps; ++i) {
    const uint64_t t = kT0 + static_cast<uint64_t>(i) * kDt;
    const double v = truthVelocity(mode, v0, i);
    if (i > 0) truth_x += 0.5 * (v_prev + v) * (kDt * 1e-6);  // 梯形积分到 t_i
    v_prev = v;
    ImuSample imu;
    imu.sim_time_us = t;
    imu.attitude_valid = true;
    imu.roll_flu_rad = 0.0;
    imu.pitch_flu_rad = 0.0;
    imu.yaw_enu_rad = 0.0;
    const bool suppressed = suppress_imu && i >= kContact && i < kContact + kSuppressSteps;
    imu.acceleration_valid = !suppressed;
    imu.acceleration_enu_mps2 = Eigen::Vector3d::Zero();
#ifdef IMPULSE_EVENT
    if (suppress_imu && i >= kContact) {
      imu.impulse_time_us = kT0 + static_cast<uint64_t>(kContact) * kDt;
      imu.impulse_uncertainty_mps = v0;
    }
#endif
    est.predict(imu);
    est.fuseHeightAssist(HeightAssistSample{t, 1.0, "SIM_HEIGHT_ASSIST"});
    double flow_vx = v;
    if (inject_bad_frame && i == kContact) flow_vx = v + 3.0;
    const FusionReport r = est.fuseOpticalFlow(FlowSample{t, flow_vx, 0.0, kQuality, kVariance});
    const Estimate e = est.estimate();
    rows.push_back(Row{i, v, truth_x, e.pose.x_m, e.velocity_enu_mps.x(), e.pose.y_m,
                       r.accepted, r.gated, r.stale, r.reason, e.xy_valid, e.flow_valid});
  }
  return rows;
}

struct Summary {
  int accepted{0}, gated_innovation{0}, gated_quality{0}, stale{0};
  int flow_valid_steps{0}, xy_valid_steps{0};
  double max_pos_error{0.0};
  double final_pos_error{0.0};
  double final_est_vx{0.0};
  double final_truth_v{0.0};
};

Summary summarize(const std::vector<Row>& rows) {
  Summary s;
  for (const auto& r : rows) {
    if (r.accepted) ++s.accepted;
    else if (r.reason == "flow_innovation_gated") ++s.gated_innovation;
    else if (r.reason == "flow_quality_gate") ++s.gated_quality;
    else if (r.stale) ++s.stale;
    if (r.flow_valid) ++s.flow_valid_steps;
    if (r.xy_valid) ++s.xy_valid_steps;
    s.max_pos_error = std::max(s.max_pos_error, std::abs(r.truth_x - r.est_x));
  }
  const Row& last = rows.back();
  s.final_pos_error = last.truth_x - last.est_x;
  s.final_est_vx = last.est_vx;
  s.final_truth_v = last.truth_v;
  return s;
}

}  // namespace

int main(int argc, char** argv) {
  const std::string out_path = (argc > 1) ? argv[1] : "";
  struct Case { const char* name; Truth mode; double v0; bool suppress; bool bad; };
  const Case cases[] = {
      {"control_1p2", Truth::kConstant, 1.2, false, false},
      {"contact_stop_1p2", Truth::kStop, 1.2, true, false},
      {"contact_reverse_1p2", Truth::kReverse, 1.2, true, false},
      {"contact_stop_1p5", Truth::kStop, 1.5, true, false},
      {"single_bad_frame_1p2", Truth::kConstant, 1.2, false, true},
  };

  FILE* f = out_path.empty() ? stdout : std::fopen(out_path.c_str(), "w");
  if (!f) { std::fprintf(stderr, "cannot open %s\n", out_path.c_str()); return 1; }
  auto P = [&](const char* fmt, ...) { va_list ap; va_start(ap, fmt); std::vfprintf(f, fmt, ap); va_end(ap); };

  P("{\n  \"probe\": \"flow_contact_probe_v2\",\n");
#ifdef IMPULSE_EVENT
  P("  \"event_annotation\": true,\n");
#else
  P("  \"event_annotation\": false,\n");
#endif
  P("  \"truth_position\": \"sample-time defined; x(t0)=0; trapezoidal over piecewise-linear velocity\",\n");
  P("  \"estimator_position_integration\": \"zero-order hold of state velocity per step\",\n");
  P("  \"config\": {\"rate_hz\": 50, \"dt_us\": %llu, \"steps\": %d, \"contact_step\": %d, \"imu_invalid_steps\": %d, \"flow_quality\": %.2f, \"flow_variance_m2s2\": %.4f},\n",
    static_cast<unsigned long long>(kDt), kSteps, kContact, kSuppressSteps, kQuality, kVariance);
  P("  \"cases\": [\n");
  int id = 20;
  for (std::size_t c = 0; c < sizeof(cases) / sizeof(cases[0]); ++c) {
    const auto rows = run(cases[c].mode, cases[c].v0, cases[c].suppress, cases[c].bad, id++);
    const Summary s = summarize(rows);
    P("    {\"name\": \"%s\", \"v0_mps\": %.2f, \"imu_invalid_400ms\": %s, \"single_bad_frame\": %s,\n",
      cases[c].name, cases[c].v0, cases[c].suppress ? "true" : "false", cases[c].bad ? "true" : "false");
    P("     \"accepted\": %d, \"gated_innovation\": %d, \"gated_quality\": %d, \"stale\": %d,\n",
      s.accepted, s.gated_innovation, s.gated_quality, s.stale);
    P("     \"flow_valid_steps\": %d, \"xy_valid_steps\": %d, \"steps\": %d,\n", s.flow_valid_steps, s.xy_valid_steps, kSteps);
    P("     \"max_pos_error_m\": %.6f, \"final_pos_error_m\": %.6f, \"final_est_vx_mps\": %.6f, \"final_truth_v_mps\": %.6f}%s\n",
      s.max_pos_error, s.final_pos_error, s.final_est_vx, s.final_truth_v,
      (c + 1 < sizeof(cases) / sizeof(cases[0])) ? "," : "");
  }
  P("  ]\n}\n");
  if (f != stdout) std::fclose(f);
  std::printf("wrote %s\n", out_path.c_str());
  return 0;
}