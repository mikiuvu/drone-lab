// 离线最小反例：真实 companion::Estimator 在已知接触下，按 runner.cpp:747-748 的行为把
// IMU 加速度置为无效 400 ms（速度被冻结），同时光流给出真实的减速/反弹速度。
// 与“单帧错误光流”对照，观察接受数、有效性、位置相对真实轨迹的偏差。
// 只链接仓库既有 Estimator，不修改生产源码。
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

// suppress_imu: 接触后 400 ms 内把 IMU 加速度置无效（runner.cpp:748）
// inject_bad_frame: 在 kContact 处注入单帧错误光流（+3 m/s），IMU 不抑制
std::vector<Row> run(const char* name, Truth mode, double v0, bool suppress_imu, bool inject_bad_frame, int id) {
  Estimator est(makeConfig(id));
  std::vector<Row> rows;
  double truth_x = 0.0;
  for (int i = 0; i < kSteps; ++i) {
    const uint64_t t = kT0 + static_cast<uint64_t>(i) * kDt;
    const double v = truthVelocity(mode, v0, i);
    ImuSample imu;
    imu.sim_time_us = t;
    imu.attitude_valid = true;
    imu.roll_flu_rad = 0.0;
    imu.pitch_flu_rad = 0.0;
    imu.yaw_enu_rad = 0.0;
    const bool suppressed = suppress_imu && i >= kContact && i < kContact + kSuppressSteps;
    imu.acceleration_valid = !suppressed;
    imu.acceleration_enu_mps2 = Eigen::Vector3d::Zero();
    est.predict(imu);
    est.fuseHeightAssist(HeightAssistSample{t, 1.0, "SIM_HEIGHT_ASSIST"});
    double flow_vx = v;
    if (inject_bad_frame && i == kContact) flow_vx = v + 3.0;
    const FusionReport r = est.fuseOpticalFlow(FlowSample{t, flow_vx, 0.0, kQuality, kVariance});
    const Estimate e = est.estimate();
    truth_x += v * (kDt * 1e-6);
    rows.push_back(Row{i, v, truth_x, e.pose.x_m, e.velocity_enu_mps.x(), e.pose.y_m,
                       r.accepted, r.gated, r.stale, r.reason, e.xy_valid, e.flow_valid});
  }
  (void)name;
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

  P("{\n  \"probe\": \"flow_contact_probe\",\n");
  P("  \"config\": {\"rate_hz\": 50, \"dt_us\": %llu, \"steps\": %d, \"contact_step\": %d, \"imu_invalid_steps\": %d, \"flow_quality\": %.2f, \"flow_variance_m2s2\": %.4f},\n",
    static_cast<unsigned long long>(kDt), kSteps, kContact, kSuppressSteps, kQuality, kVariance);
  P("  \"cases\": [\n");
  int id = 10;
  for (std::size_t c = 0; c < sizeof(cases) / sizeof(cases[0]); ++c) {
    const auto rows = run(cases[c].name, cases[c].mode, cases[c].v0, cases[c].suppress, cases[c].bad, id++);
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
  P("  ],\n");

  // 接触窗口逐帧轨迹（stop 与 single_bad 对照）
  P("  \"trace\": {\n");
  const auto stop_rows = run("contact_stop_1p2", Truth::kStop, 1.2, true, false, 90);
  const auto stop15_rows = run("contact_stop_1p5", Truth::kStop, 1.5, true, false, 92);
  const auto rev_rows = run("contact_reverse_1p2", Truth::kReverse, 1.2, true, false, 93);
  const auto bad_rows = run("single_bad_frame_1p2", Truth::kConstant, 1.2, false, true, 91);
  auto trace = [&](const char* nm, const std::vector<Row>& rows) {
    P("    \"%s\": [\n", nm);
    for (int i = kContact - 1; i <= kContact + 25; ++i) {
      const Row& r = rows[i];
      P("      {\"step\": %d, \"truth_v\": %.4f, \"truth_x\": %.4f, \"est_x\": %.4f, \"est_vx\": %.4f, \"dvx_vs_truth\": %.4f, \"accepted\": %s, \"reason\": \"%s\", \"flow_valid\": %s, \"xy_valid\": %s}%s\n",
        r.step, r.truth_v, r.truth_x, r.est_x, r.est_vx, r.est_vx - r.truth_v,
        r.accepted ? "true" : "false", r.reason.c_str(), r.flow_valid ? "true" : "false", r.xy_valid ? "true" : "false",
        (i < kContact + 25) ? "," : "");
    }
    P("    ]");
  };
  trace("contact_stop_1p2", stop_rows);
  P(",\n");
  trace("contact_stop_1p5", stop15_rows);
  P(",\n");
  trace("contact_reverse_1p2", rev_rows);
  P(",\n");
  trace("single_bad_frame_1p2", bad_rows);
  P("\n  }\n}\n");
  if (f != stdout) std::fclose(f);

  std::printf("wrote %s\n", out_path.c_str());
  return 0;
}
