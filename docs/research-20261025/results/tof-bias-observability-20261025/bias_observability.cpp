/**
 * @file bias_observability.cpp
 * @brief 区域深度偏差反例帧在真值位姿下的逐 cell 命中几何与 [x,y,yaw] 信息分解。
 * @note 只读复现 production 的 terrainObservation 公式、Huber 权重与相关样本缩放，
 *       不修改任何生产代码；场景与上游 scene_probe.cpp 的 6 个三角面一致。
 *       输出为纯 JSON stdout，诊断信息走 stderr。
 */
#include "companion/estimator.hpp"
#include "companion/terrain.hpp"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

using namespace companion;

namespace {

constexpr double kFov = 1.4;
constexpr double kNearY = 0.35;
constexpr double kSideX = 1.2;
constexpr double kFarYLow = -1.52;
constexpr double kAnomaly = 0.15;
constexpr int kLeftColumns = 3;
constexpr int kCells = kTofCellCount;

EstimatorConfig makeConfig() {
  using T = TerrainMap::Triangle;
  EstimatorConfig c;
  c.initial_covariance *= .02;
  std::vector<T> faces;
  // F1：近处竖直面 x=1，y 限制在 [-kNearY,kNearY]。
  faces.push_back(T{Eigen::Vector3f(1, -kNearY, -4), Eigen::Vector3f(1, kNearY, -4), Eigen::Vector3f(1, kNearY, 4)});
  faces.push_back(T{Eigen::Vector3f(1, -kNearY, -4), Eigen::Vector3f(1, kNearY, 4), Eigen::Vector3f(1, -kNearY, 4)});
  // F2：侧墙 y=0.3，x 限制在 [0,kSideX]。
  faces.push_back(T{Eigen::Vector3f(0, .3f, -4), Eigen::Vector3f(kSideX, .3f, -4), Eigen::Vector3f(kSideX, .3f, 4)});
  faces.push_back(T{Eigen::Vector3f(0, .3f, -4), Eigen::Vector3f(kSideX, .3f, 4), Eigen::Vector3f(0, .3f, 4)});
  // F3：远墙 x=2，y 下边界 kFarYLow。
  faces.push_back(T{Eigen::Vector3f(2, kFarYLow, -4), Eigen::Vector3f(2, 3, -4), Eigen::Vector3f(2, 3, 4)});
  faces.push_back(T{Eigen::Vector3f(2, kFarYLow, -4), Eigen::Vector3f(2, 3, 4), Eigen::Vector3f(2, kFarYLow, 4)});
  c.terrain = std::make_shared<TerrainMap>(std::move(faces));
  c.tof_mounts[0].horizontal_fov_rad = c.tof_mounts[0].vertical_fov_rad = kFov;
  return c;
}

Eigen::Matrix3d rotation(double r, double p, double y) {
  return (Eigen::AngleAxisd(y, Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(p, Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(r, Eigen::Vector3d::UnitX())).toRotationMatrix();
}

TofFrame frameAt(const EstimatorConfig& c, const Pose3& pose, uint64_t stamp) {
  TofFrame frame;
  frame.sensor_index = 0;
  frame.sim_time_us = stamp;
  const auto& mount = c.tof_mounts[0];
  const Eigen::Matrix3d r = rotation(pose.roll_rad, pose.pitch_rad, pose.yaw_rad);
  const Eigen::Vector3d origin = Eigen::Vector3d(pose.x_m, pose.y_m, pose.z_m) + r * mount.translation_body_m;
  for (int cell = 0; cell < kCells; ++cell) {
    TerrainMap::Hit hit;
    if (c.terrain->raycast(origin, r * Estimator::tofRayBody(mount, cell / 8, cell % 8), 4, hit)) {
      frame.valid[cell] = 1;
      frame.distance_m[cell] = hit.depth_m;
    }
  }
  return frame;
}

double huberFactor(double e, double sigma) {
  const double a = std::abs(e) / sigma;
  return a <= 2.5 ? 1.0 : 2.5 / a;
}

/** @brief 单个 (sensor,cell) 在地图上的关联结果与它对 [x,y,yaw] 的信息贡献。 */
struct CellObservation {
  bool ok{false};
  int cell{0};
  int row{0};
  int col{0};
  bool biased{false};
  std::string face{"none"};
  double measured_depth{0};
  double map_depth{0};
  double range_delta{0};
  Eigen::Vector3d normal{Eigen::Vector3d::Zero()};
  Eigen::Vector3d point{Eigen::Vector3d::Zero()};
  Eigen::Vector3d endpoint{Eigen::Vector3d::Zero()};
  Eigen::Vector3d lever{Eigen::Vector3d::Zero()};
  double bias_sensitivity{0};
  double residual{0};
  double huber{0};
  double weight{0};
  Eigen::RowVector3d jacobian{Eigen::RowVector3d::Zero()};
  Eigen::Matrix3d information{Eigen::Matrix3d::Zero()};
};

/** @brief 与 Estimator::terrainObservation 相同的关联、门限与雅可比，附带几何细节。 */
CellObservation observeCell(const EstimatorConfig& c, const TofFrame& f, const Pose3& pose, int cell) {
  CellObservation o;
  o.cell = cell;
  o.row = cell / 8;
  o.col = cell % 8;
  o.biased = o.col < kLeftColumns;
  if (!c.terrain || f.sensor_index < 0 || f.sensor_index >= 3 || !f.valid[cell]) return o;
  const auto& m = c.tof_mounts[f.sensor_index];
  const double d = f.distance_m[cell];
  if (!std::isfinite(d) || d < m.min_range_m || d > m.max_range_m) return o;
  const Eigen::Vector3d body_ray = Estimator::tofRayBody(m, o.row, o.col);
  const Eigen::Matrix3d r = rotation(pose.roll_rad, pose.pitch_rad, pose.yaw_rad);
  const Eigen::Vector3d off = r * m.translation_body_m;
  const Eigen::Vector3d ray = r * body_ray;
  const Eigen::Vector3d origin = Eigen::Vector3d(pose.x_m, pose.y_m, pose.z_m) + off;
  TerrainMap::Hit hit;
  if (!c.terrain->raycast(origin, ray, d + c.terrain_range_gate_m, hit)) return o;
  if (std::abs(d - hit.depth_m) > c.terrain_range_gate_m) return o;
  const Eigen::Vector3d endpoint = origin + d * ray;
  const double residual = hit.normal.dot(endpoint - hit.point);
  const Eigen::Vector3d lever = off + d * ray;
  const Eigen::Vector3d yaw_derivative(-lever.y(), lever.x(), 0.0);
  Eigen::RowVector3d jacobian;
  jacobian << hit.normal.x(), hit.normal.y(), hit.normal.dot(yaw_derivative);
  if (!std::isfinite(residual) || std::abs(residual) > c.terrain_plane_gate_m || !jacobian.allFinite()) return o;
  o.ok = true;
  o.measured_depth = d;
  o.map_depth = hit.depth_m;
  o.range_delta = d - hit.depth_m;
  o.normal = hit.normal;
  o.point = hit.point;
  o.endpoint = endpoint;
  o.lever = lever;
  o.bias_sensitivity = hit.normal.dot(ray);
  o.residual = residual;
  o.huber = huberFactor(residual, c.tof_sigma_m);
  o.weight = o.huber / (c.tof_sigma_m * c.tof_sigma_m);
  o.jacobian = jacobian;
  o.information = o.weight * (jacobian.transpose() * jacobian);
  if (hit.normal.x() > 0.5) o.face = hit.point.x() < 1.5 ? "F1_x1" : "F3_x2";
  else if (hit.normal.y() < -0.5) o.face = "F2_y0.3";
  else o.face = "other";
  return o;
}

struct GroupAnalysis {
  std::string name;
  int cells{0};
  int face_f1{0}, face_f2{0}, face_f3{0}, face_other{0};
  int normal_x{0}, normal_neg_y{0};
  Eigen::Matrix3d info_sum{Eigen::Matrix3d::Zero()};
  Eigen::Vector3d gradient{Eigen::Vector3d::Zero()};
  double sum_squared{0};
  double correlated{1};
  Eigen::Matrix3d info_scaled{Eigen::Matrix3d::Zero()};
  Eigen::Vector3d eigenvalues{Eigen::Vector3d::Zero()};
  Eigen::Matrix3d eigenvectors{Eigen::Matrix3d::Identity()};
  double threshold{0};
  int rank{0};
  Eigen::Vector3d step{Eigen::Vector3d::Zero()};
  Eigen::Matrix2d xy_schur{Eigen::Matrix2d::Zero()};
  Eigen::Vector2d xy_eigenvalues{Eigen::Vector2d::Zero()};
  Eigen::Matrix2d xy_eigenvectors{Eigen::Matrix2d::Identity()};
  bool xy_observable{false};
};

GroupAnalysis analyze(const std::string& name, const std::vector<CellObservation>& all, bool (*keep)(const CellObservation&)) {
  GroupAnalysis g;
  g.name = name;
  for (const auto& o : all) {
    if (!o.ok || !keep(o)) continue;
    ++g.cells;
    if (o.face == "F1_x1") ++g.face_f1;
    else if (o.face == "F2_y0.3") ++g.face_f2;
    else if (o.face == "F3_x2") ++g.face_f3;
    else ++g.face_other;
    if (o.normal.x() > 0.5) ++g.normal_x;
    else if (o.normal.y() < -0.5) ++g.normal_neg_y;
    g.info_sum += o.information;
    g.gradient += o.weight * o.jacobian.transpose() * o.residual;
    g.sum_squared += o.residual * o.residual;
  }
  g.correlated = std::max(1.0, g.cells / 8.0);
  g.info_scaled = g.info_sum / g.correlated;
  const Eigen::Vector3d gradient_scaled = g.gradient / g.correlated;
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(g.info_scaled);
  if (solver.info() != Eigen::Success) return g;
  g.eigenvalues = solver.eigenvalues();
  g.eigenvectors = solver.eigenvectors();
  g.threshold = std::max(0.1, g.eigenvalues(2) * 1e-3);
  for (int axis = 0; axis < 3; ++axis) {
    if (g.eigenvalues(axis) > g.threshold) {
      ++g.rank;
      g.step -= g.eigenvectors.col(axis) * (g.eigenvectors.col(axis).dot(gradient_scaled) / g.eigenvalues(axis));
    }
  }
  g.xy_schur = g.info_scaled.block<2, 2>(0, 0);
  if (g.info_scaled(2, 2) > 1e-9) {
    g.xy_schur -= g.info_scaled.block<2, 1>(0, 2) * g.info_scaled.block<1, 2>(2, 0) / g.info_scaled(2, 2);
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> xy_solver(g.xy_schur);
  if (xy_solver.info() == Eigen::Success) {
    g.xy_eigenvalues = xy_solver.eigenvalues();
    g.xy_eigenvectors = xy_solver.eigenvectors();
    g.xy_observable = g.xy_eigenvalues(0) > g.threshold;
  }
  return g;
}

/** @brief 未知公共深度偏差状态下的可辨识性：雅可比增广一列 b=∂r/∂Δd。 */
struct BiasAnalysis {
  Eigen::Matrix4d info{Eigen::Matrix4d::Zero()};
  Eigen::Vector4d eigenvalues{Eigen::Vector4d::Zero()};
  Eigen::Matrix4d eigenvectors{Eigen::Matrix4d::Identity()};
  double threshold{0};
  int rank{0};
  // 仅由 -y 墙面得到的 (y,yaw,Δd) 信息，用于给出别名方向。
  Eigen::Matrix3d f2_info{Eigen::Matrix3d::Zero()};
  Eigen::Vector3d f2_eigenvalues{Eigen::Vector3d::Zero()};
  Eigen::Matrix3d f2_eigenvectors{Eigen::Matrix3d::Identity()};
};

BiasAnalysis analyzeBias(const std::vector<CellObservation>& all) {
  BiasAnalysis b;
  for (const auto& o : all) {
    if (!o.ok) continue;
    Eigen::Vector4d ja;
    ja << o.jacobian(0), o.jacobian(1), o.jacobian(2), o.bias_sensitivity;
    b.info += o.weight * (ja * ja.transpose());
  }
  const double correlated = std::max(1.0, static_cast<double>(kCells) / 8.0);
  b.info /= correlated;
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> solver(b.info);
  if (solver.info() == Eigen::Success) {
    b.eigenvalues = solver.eigenvalues();
    b.eigenvectors = solver.eigenvectors();
    b.threshold = std::max(0.1, b.eigenvalues(3) * 1e-3);
    for (int axis = 0; axis < 4; ++axis) if (b.eigenvalues(axis) > b.threshold) ++b.rank;
  }
  for (const auto& o : all) {
    if (!o.ok || !(o.normal.y() < -0.5)) continue;
    Eigen::Vector3d ja;
    ja << o.jacobian(1), o.jacobian(2), o.bias_sensitivity;
    b.f2_info += o.weight * (ja * ja.transpose());
  }
  b.f2_info /= correlated;
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> f2_solver(b.f2_info);
  if (f2_solver.info() == Eigen::Success) {
    b.f2_eigenvalues = f2_solver.eigenvalues();
    b.f2_eigenvectors = f2_solver.eigenvectors();
  }
  return b;
}

struct IterationRecord {
  int iteration{0};
  int count{0};
  int independent_normals{0};
  int rank{0};
  double sum_squared{0};
  double rms{0};
  Eigen::Vector3d step{Eigen::Vector3d::Zero()};
  double step_norm{0};
  bool converged{false};
  bool applied{false};
  std::array<bool, kCells> observed{};
};

struct Linearization {
  bool ok{false};
  int count{0};
  int independent_normals{0};
  int rank{0};
  double sum_squared{0};
  double correlated{1};
  Eigen::Matrix3d info{Eigen::Matrix3d::Zero()};
  Eigen::Vector3d gradient{Eigen::Vector3d::Zero()};
  Eigen::Vector3d step{Eigen::Vector3d::Zero()};
  std::array<bool, kCells> observed{};
  std::string fail_reason;
};

/** @brief 复现 fuseTof 中单轮线性化：Huber 加权信息、相关样本缩放、秩门限与步长。 */
Linearization linearize(const EstimatorConfig& c, const TofFrame& f, const Pose3& working) {
  Linearization l;
  Eigen::Vector3d first_normal = Eigen::Vector3d::Zero();
  for (int cell = 0; cell < kCells; ++cell) {
    const CellObservation o = observeCell(c, f, working, cell);
    if (!o.ok) continue;
    l.observed[cell] = true;
    ++l.count;
    if (first_normal.squaredNorm() < 0.5) first_normal = o.normal;
    else if (l.independent_normals < 2 && first_normal.cross(o.normal).norm() > 0.20) l.independent_normals = 2;
    l.info += o.information;
    l.gradient += o.weight * o.jacobian.transpose() * o.residual;
    l.sum_squared += o.residual * o.residual;
  }
  if (l.count < 8) {
    l.fail_reason = "too_few_structural_returns";
    return l;
  }
  l.correlated = std::max(1.0, l.count / 8.0);
  l.info /= l.correlated;
  l.gradient /= l.correlated;
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(l.info);
  if (solver.info() != Eigen::Success) {
    l.fail_reason = "structure_eigen_failure";
    return l;
  }
  const Eigen::Vector3d values = solver.eigenvalues();
  const Eigen::Matrix3d modes = solver.eigenvectors();
  const double threshold = std::max(0.1, values(2) * 1e-3);
  for (int axis = 0; axis < 3; ++axis) {
    if (values(axis) > threshold) {
      ++l.rank;
      l.step -= modes.col(axis) * (modes.col(axis).dot(l.gradient) / values(axis));
    }
  }
  if (!l.rank) {
    l.fail_reason = "structure_unobservable";
    return l;
  }
  if (l.independent_normals < 2) {
    l.fail_reason = "terrain_normals_not_independent";
    return l;
  }
  l.ok = true;
  return l;
}

void printVector3(const Eigen::Vector3d& v) { std::printf("[%.9g,%.9g,%.9g]", v(0), v(1), v(2)); }
void printVector4(const Eigen::Vector4d& v) { std::printf("[%.9g,%.9g,%.9g,%.9g]", v(0), v(1), v(2), v(3)); }
void printMatrix3(const Eigen::Matrix3d& m) {
  std::printf("[");
  for (int i = 0; i < 3; ++i) {
    if (i) std::printf(",");
    std::printf("[%.9g,%.9g,%.9g]", m(i, 0), m(i, 1), m(i, 2));
  }
  std::printf("]");
}
void printMatrix4(const Eigen::Matrix4d& m) {
  std::printf("[");
  for (int i = 0; i < 4; ++i) {
    if (i) std::printf(",");
    std::printf("[%.9g,%.9g,%.9g,%.9g]", m(i, 0), m(i, 1), m(i, 2), m(i, 3));
  }
  std::printf("]");
}
void printMatrix2(const Eigen::Matrix2d& m) {
  std::printf("[[%.9g,%.9g],[%.9g,%.9g]]", m(0, 0), m(0, 1), m(1, 0), m(1, 1));
}

void printGroup(const GroupAnalysis& g) {
  std::printf("{");
  std::printf("\"cells\":%d,", g.cells);
  std::printf("\"faces\":{\"F1_x1\":%d,\"F2_y0.3\":%d,\"F3_x2\":%d,\"other\":%d},", g.face_f1, g.face_f2, g.face_f3, g.face_other);
  std::printf("\"normals\":{\"plus_x\":%d,\"minus_y\":%d},", g.normal_x, g.normal_neg_y);
  std::printf("\"residual_rms_m\":%.9g,", g.cells ? std::sqrt(g.sum_squared / g.cells) : 0.0);
  std::printf("\"info_sum\":");
  printMatrix3(g.info_sum);
  std::printf(",");
  std::printf("\"gradient_sum\":");
  printVector3(g.gradient);
  std::printf(",");
  std::printf("\"correlated_divisor\":%.9g,", g.correlated);
  std::printf("\"info_scaled\":");
  printMatrix3(g.info_scaled);
  std::printf(",");
  std::printf("\"eigenvalues\":");
  printVector3(g.eigenvalues);
  std::printf(",");
  std::printf("\"eigenvectors\":");
  printMatrix3(g.eigenvectors);
  std::printf(",");
  std::printf("\"rank_threshold\":%.9g,", g.threshold);
  std::printf("\"rank\":%d,", g.rank);
  std::printf("\"weakest_eigenvalue\":%.9g,", g.eigenvalues(0));
  std::printf("\"weakest_direction\":");
  printVector3(g.eigenvectors.col(0));
  std::printf(",");
  std::printf("\"gauss_newton_step_xyz_yaw\":");
  printVector3(g.step);
  std::printf(",");
  std::printf("\"gauss_newton_step_translation_m\":%.9g,", g.step.head<2>().norm());
  std::printf("\"gauss_newton_step_yaw_rad\":%.9g,", g.step(2));
  std::printf("\"xy_schur\":");
  printMatrix2(g.xy_schur);
  std::printf(",");
  std::printf("\"xy_schur_eigenvalues\":[%.9g,%.9g],", g.xy_eigenvalues(0), g.xy_eigenvalues(1));
  std::printf("\"xy_schur_weakest_direction\":[%.9g,%.9g],", g.xy_eigenvectors(0, 0), g.xy_eigenvectors(1, 0));
  std::printf("\"xy_observable_under_unknown_yaw\":%s", g.xy_observable ? "true" : "false");
  std::printf("}");
}

}  // namespace

int main() {
  const EstimatorConfig c = makeConfig();
  const Pose3 truth{};
  const TofFrame clean = frameAt(c, truth, 1000000);
  TofFrame biased = clean;
  for (int cell = 0; cell < kCells; ++cell) if (cell % 8 < kLeftColumns) biased.distance_m[cell] += kAnomaly;

  std::vector<CellObservation> observations;
  observations.reserve(kCells);
  for (int cell = 0; cell < kCells; ++cell) observations.push_back(observeCell(c, biased, truth, cell));

  const GroupAnalysis all64 = analyze("all64", observations, [](const CellObservation&) { return true; });
  const GroupAnalysis unmodified40 = analyze("unmodified40", observations, [](const CellObservation& o) { return !o.biased; });
  const GroupAnalysis modified24 = analyze("modified24", observations, [](const CellObservation& o) { return o.biased; });
  const BiasAnalysis bias = analyzeBias(observations);

  // 反事实：把被改的 24 个 cell 视为无回波后，剩余 40 个 cell 的几何与门限结果。
  TofFrame unmodified_only = biased;
  for (int cell = 0; cell < kCells; ++cell) if (cell % 8 < kLeftColumns) unmodified_only.valid[cell] = 0;
  const Linearization unmodified_lin = linearize(c, unmodified_only, truth);

  // 迭代轨迹：复现 fuseTof 的五轮线性化与地形匹配的收敛语义。
  std::vector<IterationRecord> trace;
  Pose3 working = truth;
  std::array<bool, kCells> initial_support{};
  int initial_support_count = 0;
  std::array<bool, kCells> final_support{};
  for (int iteration = 0; iteration < 5; ++iteration) {
    const Linearization l = linearize(c, biased, working);
    IterationRecord rec;
    rec.iteration = iteration;
    rec.count = l.count;
    rec.independent_normals = l.independent_normals;
    rec.rank = l.rank;
    rec.sum_squared = l.sum_squared;
    rec.rms = l.count ? std::sqrt(l.sum_squared / l.count) : 0.0;
    rec.observed = l.observed;
    if (!l.ok) {
      rec.step_norm = 0.0;
      trace.push_back(rec);
      break;
    }
    if (iteration == 0) {
      initial_support = l.observed;
      initial_support_count = l.count;
    }
    final_support = l.observed;
    Eigen::Vector3d step = l.step;
    step *= std::min(1.0, 0.2 / std::max(step.norm(), 1e-9));
    rec.step = step;
    rec.step_norm = step.norm();
    rec.converged = step.norm() < 1e-5;
    if (rec.converged || iteration == 4) {
      trace.push_back(rec);
      break;
    }
    working.x_m += step.x();
    working.y_m += step.y();
    working.yaw_rad = wrapAngle(working.yaw_rad + step.z());
    rec.applied = true;
    trace.push_back(rec);
  }
  int retained = 0;
  for (int cell = 0; cell < kCells; ++cell) if (initial_support[cell] && final_support[cell]) ++retained;
  const double final_rms = trace.empty() ? 0.0 : trace.back().rms;
  const bool retention_pass = initial_support_count > 0 && retained * 5 >= initial_support_count * 4;
  const bool residual_pass = final_rms <= c.terrain_plane_gate_m;
  const bool normals_pass = !trace.empty() && trace.back().independent_normals >= 2;

  // 端到端复现：直接使用 production Estimator。
  Estimator counterexample_estimator(c);
  const FusionReport counterexample = counterexample_estimator.fuseTof(biased);
  const Pose3 counterexample_posterior = counterexample_estimator.estimate().pose;

  Estimator clean_estimator(c);
  const FusionReport clean_report = clean_estimator.fuseTof(clean);
  const Pose3 clean_posterior = clean_estimator.estimate().pose;

  EstimatorConfig biased_config = c;
  biased_config.initial_pose.x_m = 0.12;
  Estimator biased_initial_estimator(biased_config);
  const FusionReport biased_initial_report = biased_initial_estimator.fuseTof(frameAt(biased_config, truth, 1000000));
  const Pose3 biased_initial_posterior = biased_initial_estimator.estimate().pose;

  // 对照：干净深度帧、真实 y 初值偏差。该偏差同样只能由 -y 侧墙提供 Y 信息。
  EstimatorConfig y_offset_config = c;
  y_offset_config.initial_pose.y_m = -0.11;
  Estimator y_offset_estimator(y_offset_config);
  const FusionReport y_offset_report = y_offset_estimator.fuseTof(frameAt(y_offset_config, truth, 1000000));
  const Pose3 y_offset_posterior = y_offset_estimator.estimate().pose;

  // ---- JSON 输出 ----
  std::printf("{\n");
  std::printf("  \"scene\": {\n");
  std::printf("    \"faces\": [\"F1_x1 y[-0.35,0.35] z[-4,4]\",\"F2_y0.3 x[0,1.2] z[-4,4]\",\"F3_x2 y[-1.52,3] z[-4,4]\"],\n");
  std::printf("    \"tof_mount_0\": {\"horizontal_fov_rad\":%.9g,\"vertical_fov_rad\":%.9g,\"translation_body_m\":[0,0,0],\"yaw_rad\":0,\"roll_rad\":0,\"pitch_down_rad\":0,\"min_range_m\":%.9g,\"max_range_m\":%.9g},\n",
      c.tof_mounts[0].horizontal_fov_rad, c.tof_mounts[0].vertical_fov_rad, c.tof_mounts[0].min_range_m, c.tof_mounts[0].max_range_m);
  std::printf("    \"tof_sigma_m\":%.9g,\n", c.tof_sigma_m);
  std::printf("    \"terrain_range_gate_m\":%.9g,\n", c.terrain_range_gate_m);
  std::printf("    \"terrain_plane_gate_m\":%.9g,\n", c.terrain_plane_gate_m);
  std::printf("    \"terrain_max_translation_update_m\":%.9g,\n", c.terrain_max_translation_update_m);
  std::printf("    \"terrain_max_yaw_update_rad\":%.9g,\n", c.terrain_max_yaw_update_rad);
  std::printf("    \"initial_covariance_diagonal\":[%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g],\n",
      c.initial_covariance(0, 0), c.initial_covariance(1, 1), c.initial_covariance(2, 2), c.initial_covariance(3, 3),
      c.initial_covariance(4, 4), c.initial_covariance(5, 5), c.initial_covariance(6, 6));
  std::printf("    \"truth_pose\":[0,0,0,0,0,0],\n");
  std::printf("    \"injected_depth_bias_m\":%.9g,\n", kAnomaly);
  std::printf("    \"injected_rule\":\"col<3, all rows\",\n");
  std::printf("    \"injected_cells\":24,\n");
  std::printf("    \"frame_indexing\":\"cell = row*8 + col, row 0 = top (ray z positive), col 0 = left (ray y positive)\"\n");
  std::printf("  },\n");
  std::printf("  \"weights\": {\"sigma_m\":%.9g,\"inverse_variance\":%.9g,\"huber_knee_m\":%.9g,\"correlated_divisor_rule\":\"max(1,count/8)\",\"rank_threshold_rule\":\"max(0.1, lambda_max*1e-3)\"},\n",
      c.tof_sigma_m, 1.0 / (c.tof_sigma_m * c.tof_sigma_m), 2.5 * c.tof_sigma_m);

  std::printf("  \"cells\": [\n");
  for (int cell = 0; cell < kCells; ++cell) {
    const CellObservation& o = observations[cell];
    const CellObservation clean_cell = observeCell(c, clean, truth, cell);
    std::printf("    {\"cell\":%d,\"row\":%d,\"col\":%d,\"group\":\"%s\",\"observed\":%s,\"face\":\"%s\",\"normal\":",
        cell, o.row, o.col, o.biased ? "modified" : "unmodified", o.ok ? "true" : "false", o.face.c_str());
    printVector3(o.normal);
    std::printf(",\"hit_point\":");
    printVector3(o.point);
    std::printf(",\"hit_point_xy\":[%.9g,%.9g]", o.point.x(), o.point.y());
    std::printf(",\"map_depth_m\":%.9g,\"measured_depth_m\":%.9g,\"range_delta_m\":%.9g", o.map_depth, o.measured_depth, o.range_delta);
    std::printf(",\"bias_sensitivity_n_dot_ray\":%.9g", o.bias_sensitivity);
    std::printf(",\"residual_m\":%.9g,\"clean_residual_m\":%.9g", o.residual, clean_cell.ok ? clean_cell.residual : 0.0);
    std::printf(",\"huber\":%.9g,\"weight\":%.9g", o.huber, o.weight);
    std::printf(",\"jacobian_xyz_yaw\":");
    printVector3(Eigen::Vector3d(o.jacobian(0), o.jacobian(1), o.jacobian(2)));
    std::printf(",\"info_diagonal\":[%.9g,%.9g,%.9g]", o.information(0, 0), o.information(1, 1), o.information(2, 2));
    std::printf("}");
    std::printf("%s\n", cell + 1 < kCells ? "," : "");
  }
  std::printf("  ],\n");

  std::printf("  \"groups\": {\n");
  std::printf("    \"all64\": ");
  printGroup(all64);
  std::printf(",\n    \"unmodified40\": ");
  printGroup(unmodified40);
  std::printf(",\n    \"modified24\": ");
  printGroup(modified24);
  std::printf("\n  },\n");

  std::printf("  \"columns\": [\n");
  for (int col = 0; col < 8; ++col) {
    const CellObservation& o = observations[col];
    std::printf("    {\"col\":%d,\"group\":\"%s\",\"face\":\"%s\",\"normal\":", col, o.biased ? "modified" : "unmodified", o.face.c_str());
    printVector3(o.normal);
    std::printf(",\"map_depth_m\":%.9g,\"bias_sensitivity_n_dot_ray\":%.9g,\"residual_m\":%.9g,\"jacobian_xyz_yaw\":",
        o.map_depth, o.bias_sensitivity, o.residual);
    printVector3(Eigen::Vector3d(o.jacobian(0), o.jacobian(1), o.jacobian(2)));
    std::printf("}%s\n", col + 1 < 8 ? "," : "");
  }
  std::printf("  ],\n");

  std::printf("  \"counterfactual_drop_modified24\": {\"observed\":%d,\"independent_normals\":%d,\"rank\":%d,\"fail_reason\":\"%s\"},\n",
      unmodified_lin.count, unmodified_lin.independent_normals, unmodified_lin.rank, unmodified_lin.fail_reason.c_str());

  std::printf("  \"augmented_bias_state\": {\"states\":\"[x,y,yaw,delta_depth]\",\"info\":");
  printMatrix4(bias.info);
  std::printf(",\"eigenvalues\":");
  printVector4(bias.eigenvalues);
  std::printf(",\"rank_threshold\":%.9g,\"rank\":%d,\"weakest_direction\":", bias.threshold, bias.rank);
  printVector4(bias.eigenvectors.col(0));
  std::printf(",\"minus_y_wall_only_states\":\"[y,yaw,delta_depth]\",\"minus_y_wall_info\":");
  printMatrix3(bias.f2_info);
  std::printf(",\"minus_y_wall_eigenvalues\":");
  printVector3(bias.f2_eigenvalues);
  std::printf(",\"minus_y_wall_weakest_direction\":");
  printVector3(bias.f2_eigenvectors.col(0));
  std::printf(",\"weakest_direction_note\":\"all eigenvalues are positive; the smallest is called the weakest direction only relative to the production threshold max(0.1, lambda_max*1e-3), so no exact null space or strict unobservability is claimed\"");
  std::printf(",\"threshold_scale_note\":\"the threshold is the production heuristic on a mixed [m,m,rad] information matrix and is used only as a diagnostic at that scale\"");
  std::printf(",\"common_bias_scope_note\":\"the augmented state assumes one common depth bias across all cells; the injected bias here is regional (24 of 64 cells at +0.15 m, the other 40 at 0), so a common-bias state does not match this injection and its rank does not show that such a model resolves this case\"");
  std::printf("},\n");

  std::printf("  \"iteration_trace\": [\n");
  for (std::size_t i = 0; i < trace.size(); ++i) {
    const IterationRecord& rec = trace[i];
    std::printf("    {\"iteration\":%d,\"count\":%d,\"independent_normals\":%d,\"rank\":%d,\"rms_m\":%.9g,\"step\":",
        rec.iteration, rec.count, rec.independent_normals, rec.rank, rec.rms);
    printVector3(rec.step);
    std::printf(",\"step_norm\":%.9g,\"converged\":%s,\"step_applied\":%s,\"observed_cells\":[",
        rec.step_norm, rec.converged ? "true" : "false", rec.applied ? "true" : "false");
    bool first = true;
    for (int cell = 0; cell < kCells; ++cell) {
      if (!rec.observed[cell]) continue;
      std::printf("%s%d", first ? "" : ",", cell);
      first = false;
    }
    std::printf("]}%s\n", i + 1 < trace.size() ? "," : "");
  }
  std::printf("  ],\n");

  std::printf("  \"support_retention\": {\"initial\":%d,\"retained\":%d,\"retention_ratio\":%.9g,\"gate_requires_ratio_at_least\":0.8,\"passes_gate\":%s,\"final_rms_m\":%.9g,\"residual_gate_passes\":%s,\"normals_gate_passes\":%s},\n",
      initial_support_count, retained, initial_support_count ? static_cast<double>(retained) / initial_support_count : 0.0,
      retention_pass ? "true" : "false", final_rms, residual_pass ? "true" : "false", normals_pass ? "true" : "false");

  std::printf("  \"end_to_end\": {\n");
  std::printf("    \"counterexample_biased_frame\": {\"accepted\":%s,\"gated\":%s,\"reason\":\"%s\",\"inliers\":%d,\"rms_m\":%.9g,\"fit_translation_m\":%.9g,\"fit_yaw_rad\":%.9g,\"support_initial\":%d,\"support_retained\":%d,\"posterior\":[%.9g,%.9g,%.9g],\"posterior_xy_error_m\":%.9g},\n",
      counterexample.accepted ? "true" : "false", counterexample.gated ? "true" : "false", counterexample.reason.c_str(),
      counterexample.inliers, counterexample.innovation_norm, counterexample.fit_translation_m, counterexample.fit_yaw_rad,
      counterexample.support_initial, counterexample.support_retained,
      counterexample_posterior.x_m, counterexample_posterior.y_m, counterexample_posterior.yaw_rad,
      std::hypot(counterexample_posterior.x_m, counterexample_posterior.y_m));
  std::printf("    \"clean_frame_at_truth\": {\"accepted\":%s,\"gated\":%s,\"reason\":\"%s\",\"inliers\":%d,\"rms_m\":%.9g,\"posterior\":[%.9g,%.9g,%.9g],\"posterior_xy_error_m\":%.9g},\n",
      clean_report.accepted ? "true" : "false", clean_report.gated ? "true" : "false", clean_report.reason.c_str(),
      clean_report.inliers, clean_report.innovation_norm,
      clean_posterior.x_m, clean_posterior.y_m, clean_posterior.yaw_rad, std::hypot(clean_posterior.x_m, clean_posterior.y_m));
  std::printf("    \"clean_frame_with_x_offset_0.12\": {\"accepted\":%s,\"gated\":%s,\"reason\":\"%s\",\"inliers\":%d,\"rms_m\":%.9g,\"fit_translation_m\":%.9g,\"fit_yaw_rad\":%.9g,\"posterior\":[%.9g,%.9g,%.9g],\"posterior_xy_error_m\":%.9g},\n",
      biased_initial_report.accepted ? "true" : "false", biased_initial_report.gated ? "true" : "false",
      biased_initial_report.reason.c_str(), biased_initial_report.inliers, biased_initial_report.innovation_norm,
      biased_initial_report.fit_translation_m, biased_initial_report.fit_yaw_rad,
      biased_initial_posterior.x_m, biased_initial_posterior.y_m, biased_initial_posterior.yaw_rad,
      std::hypot(biased_initial_posterior.x_m, biased_initial_posterior.y_m));
  std::printf("    \"clean_frame_with_y_offset_minus0.11\": {\"accepted\":%s,\"gated\":%s,\"reason\":\"%s\",\"inliers\":%d,\"rms_m\":%.9g,\"fit_translation_m\":%.9g,\"fit_yaw_rad\":%.9g,\"posterior\":[%.9g,%.9g,%.9g],\"posterior_xy_error_m\":%.9g}\n",
      y_offset_report.accepted ? "true" : "false", y_offset_report.gated ? "true" : "false",
      y_offset_report.reason.c_str(), y_offset_report.inliers, y_offset_report.innovation_norm,
      y_offset_report.fit_translation_m, y_offset_report.fit_yaw_rad,
      y_offset_posterior.x_m, y_offset_posterior.y_m, y_offset_posterior.yaw_rad,
      std::hypot(y_offset_posterior.x_m, y_offset_posterior.y_m));
  std::printf("  }\n");
  std::printf("}\n");
  return 0;
}
