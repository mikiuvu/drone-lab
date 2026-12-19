/**
 * @file comm_pairing.cpp
 * @brief run_20261026_195953 车 3 的全输入估计器回放与逐帧比对。
 * @note 只读取该次运行的伴随日志、地图、地形索引与伴随配置；真值不参与输入。
 *       按 input_sequence 重建每次 Estimator 入口调用，并与日志记录的
 *       调用前后状态、协方差、时效、决策、NIS 与 ToF 匹配量逐帧比较。
 *       Layer A 扩展：同一回放可分别以邻机报文 off/on 运行。on 臂把同一次运行中
 *       车 0–2 记录的 estimate 数据报经生产序列化/解析函数注入 peer_cache，并在每个
 *       发布槽调用生产 makeControlIntention 记录控制意图；控制输出不回灌冻结的
 *       传感器流，两臂估计器轨迹必须逐字段一致。
 */

#include <nlohmann/json.hpp>

#include <Eigen/Core>

#include "companion/estimator.hpp"
#include "companion/protocol.hpp"
#include "companion/terrain.hpp"
#include "companion/terrain_index.hpp"
#include "companion/vision.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace fs = std::filesystem;
using nlohmann::json;

namespace {

// 预声明判据：状态与协方差按 |d| <= eps*max(1,|x|) 判定理想一致；
// 任一状态量连续超过 1e-6 视为必须先定位的首个偏离事件。
constexpr double kIdealEps = 1e-9;
constexpr double kHardEps = 1e-6;
// 落地清速门限与生产 runner 相同；着地高度和机体离地高度按运行地图的 team_mission 读取。
constexpr double kGroundResetGateM = 0.08;
constexpr double kDefaultHomeGroundOffsetM = 0.0375;
constexpr double kDefaultBodyClearanceM = 0.0125;
constexpr const char* kTerrainIndexBuildCommand = "python simulation/build_terrain_index.py";
constexpr std::size_t kDetailBudget = 400;

struct RowError : std::runtime_error {
  using std::runtime_error::runtime_error;
};

/** @brief 17 位有效数字的数值文本；非有限值写 null。 */
std::string num(double value) {
  if (!std::isfinite(value)) return "null";
  char buffer[48];
  std::snprintf(buffer, sizeof(buffer), "%.17g", value);
  return std::string(buffer);
}

/** @brief JSON 字符串转义（日志字段只含 ASCII 标识符，仍按完整规则处理）。 */
std::string quoted(const std::string& text) {
  std::string out = "\"";
  for (const char ch : text) {
    switch (ch) {
      case '"': out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default: out += ch; break;
    }
  }
  out += '"';
  return out;
}

/** @brief 简单 JSON 对象构造器，保证所有数值按 17 位有效数字写出。 */
class Obj {
 public:
  void put(const std::string& key, const std::string& text) { begin(key); body_ << text; }
  void put_num(const std::string& key, double value) { begin(key); body_ << num(value); }
  void put_int(const std::string& key, long long value) { begin(key); body_ << value; }
  void put_uint(const std::string& key, uint64_t value) { begin(key); body_ << value; }
  void put_str(const std::string& key, const std::string& value) { begin(key); body_ << quoted(value); }
  void put_bool(const std::string& key, bool value) { begin(key); body_ << (value ? "true" : "false"); }
  std::string str() const { return "{" + body_.str() + "}"; }

 private:
  void begin(const std::string& key) {
    if (first_)
      first_ = false;
    else
      body_ << ',';
    body_ << quoted(key) << ':';
  }
  bool first_{true};
  std::ostringstream body_;
};

const json& need(const json& object, const char* key, const std::string& where) {
  const auto found = object.find(key);
  if (found == object.end()) throw RowError(where + ": missing field '" + key + "'");
  return *found;
}

double need_num(const json& object, const char* key, const std::string& where) {
  const auto& value = need(object, key, where);
  if (!value.is_number()) throw RowError(where + ": field '" + key + "' is not a number");
  const double result = value.get<double>();
  if (!std::isfinite(result)) throw RowError(where + ": field '" + key + "' is not finite");
  return result;
}

bool need_bool(const json& object, const char* key, const std::string& where) {
  const auto& value = need(object, key, where);
  if (!value.is_boolean()) throw RowError(where + ": field '" + key + "' is not a boolean");
  return value.get<bool>();
}

uint64_t need_u64(const json& object, const char* key, const std::string& where) {
  const auto& value = need(object, key, where);
  if (!value.is_number_integer() && !value.is_number_unsigned())
    throw RowError(where + ": field '" + key + "' is not an integer");
  if (value.is_number_integer() && !value.is_number_unsigned() && value.get<long long>() < 0)
    throw RowError(where + ": field '" + key + "' is negative");
  return value.get<uint64_t>();
}

long long need_i64(const json& object, const char* key, const std::string& where) {
  const auto& value = need(object, key, where);
  if (!value.is_number_integer() && !value.is_number_unsigned())
    throw RowError(where + ": field '" + key + "' is not an integer");
  return value.get<long long>();
}

std::string need_str(const json& object, const char* key, const std::string& where) {
  const auto& value = need(object, key, where);
  if (!value.is_string()) throw RowError(where + ": field '" + key + "' is not a string");
  return value.get<std::string>();
}

const json& need_array(const json& object, const char* key, std::size_t size, const std::string& where) {
  const auto& value = need(object, key, where);
  if (!value.is_array() || value.size() != size)
    throw RowError(where + ": field '" + key + "' is not an array of " + std::to_string(size));
  return value;
}

double array_num(const json& array, std::size_t index, const std::string& where) {
  const auto& value = array.at(index);
  if (!value.is_number()) throw RowError(where + ": array element is not a number");
  const double result = value.get<double>();
  if (!std::isfinite(result)) throw RowError(where + ": array element is not finite");
  return result;
}

bool array_flag(const json& array, std::size_t index, const std::string& where) {
  const auto& value = array.at(index);
  if (value.is_boolean()) return value.get<bool>();
  if (value.is_number_integer() || value.is_number_unsigned()) return value.get<long long>() != 0;
  throw RowError(where + ": array element is not a boolean or integer flag");
}

/** @brief 绝对差值分布：max、最近秩 p95 与中位数。 */
struct Stats {
  std::vector<double> values;
  void add(double value) { values.push_back(std::fabs(value)); }
  double max() const {
    double result = 0.0;
    for (const double value : values) result = std::max(result, value);
    return result;
  }
  double quantile(double q) const {
    if (values.empty()) return 0.0;
    std::vector<double> sorted = values;
    std::sort(sorted.begin(), sorted.end());
    auto rank = static_cast<std::size_t>(std::ceil(q * static_cast<double>(sorted.size())));
    if (rank == 0) rank = 1;
    if (rank > sorted.size()) rank = sorted.size();
    return sorted[rank - 1];
  }
  double median() const { return quantile(0.5); }
};

struct Ctx {
  long line{0};
  long long seq{-1};
  std::string kind;
  std::string phase;
  std::string describe() const {
    return "line " + std::to_string(line) + " seq " + std::to_string(seq) + " " + kind + "[" + phase + "]";
  }
};

struct Divergence {
  bool seen{false};
  long line{0};
  long long seq{-1};
  std::string kind;
  std::string phase;
  std::string field;
  double replay{0.0};
  double logged{0.0};
  double diff{0.0};
  std::string note;
};

enum class ReportKind { Flow, Height, Tof };

struct FlightSample {
  uint64_t sim_time_us{0};
  bool armed{false};
  bool landed{false};
};

/**
 * @brief 逐帧比较会话：累计分布统计、精确匹配计数与首个偏离事件。
 */
class Session {
 public:
  Session(const fs::path& trace_path, const fs::path& detail_path)
      : trace_(trace_path, std::ios::binary | std::ios::trunc),
        detail_(detail_path, std::ios::binary | std::ios::trunc) {
    if (!trace_ || !detail_) throw std::runtime_error("cannot open trace output files");
  }

  void begin(const Ctx& ctx) {
    ctx_ = ctx;
    max_abs_ = 0.0;
    max_gate_ = 0.0;
    argmax_.clear();
    decision_ok_ = true;
    decision_notes_.clear();
    time_ok_ = true;
    ++records_;
    ++by_phase_[ctx.kind + "/" + ctx.phase];
  }

  void add_num(const std::string& field, double replay, double logged) {
    if (!std::isfinite(replay) || !std::isfinite(logged)) {
      add_bool(field + ".finite", std::isfinite(replay), std::isfinite(logged));
      return;
    }
    const double diff = std::fabs(replay - logged);
    stats_[field].add(diff);
    const double gate = diff / std::max(1.0, std::fabs(logged));
    if (diff > max_abs_) {
      max_abs_ = diff;
      argmax_ = field;
      argmax_replay_ = replay;
      argmax_logged_ = logged;
    }
    max_gate_ = std::max(max_gate_, gate);
    if (diff > kHardEps && !first_hard_.seen) {
      first_hard_ = Divergence{true, ctx_.line, ctx_.seq, ctx_.kind, ctx_.phase, field, replay, logged, diff, ""};
    }
    if (diff > kIdealEps) ++over_ideal_fields_;
  }

  void add_bool(const std::string& field, bool replay, bool logged) {
    exact_add(field, replay == logged, replay ? "true" : "false", logged ? "true" : "false");
  }

  void add_int(const std::string& field, long long replay, long long logged) {
    exact_add(field, replay == logged, std::to_string(replay), std::to_string(logged));
  }

  void add_str(const std::string& field, const std::string& replay, const std::string& logged) {
    exact_add(field, replay == logged, replay, logged);
  }

  /** @brief 状态时间必须完全一致；不一致是覆盖/顺序错误，不是数值误差。 */
  void add_time(const std::string& field, uint64_t replay, uint64_t logged) {
    exact_add(field, replay == logged, std::to_string(replay), std::to_string(logged));
    if (replay != logged) time_ok_ = false;
  }

  void require(const std::string& field, bool condition) { exact_add(field, condition, condition ? "ok" : "violated", "ok"); }

  void end(const std::string& reason_replay, const std::string& reason_logged, const companion::Estimate* replay_state,
           const json* logged_state, const char* state_schema);

  long records() const { return records_; }
  const std::map<std::string, long long>& by_phase() const { return by_phase_; }
  const std::map<std::string, Stats>& stats() const { return stats_; }
  const std::map<std::string, std::pair<long long, long long>>& exact() const { return exact_; }

  long long mismatched(const std::string& field) const {
    const auto found = exact_.find(field);
    return found == exact_.end() ? 0 : found->second.second;
  }
  bool saw_first_any() const { return first_any_.seen; }
  bool saw_first_hard() const { return first_hard_.seen; }
  bool saw_first_decision() const { return first_decision_.seen; }
  bool saw_first_time() const { return first_time_.seen; }
  bool saw_sustained() const { return first_sustained_.seen; }
  const Divergence& first_any() const { return first_any_; }
  const Divergence& first_hard() const { return first_hard_; }
  const Divergence& first_decision() const { return first_decision_; }
  const Divergence& first_time() const { return first_time_; }
  const Divergence& first_sustained() const { return first_sustained_; }
  long long records_ideal() const { return records_ideal_; }
  long long records_over_hard() const { return records_over_hard_; }
  long long over_ideal_fields() const { return over_ideal_fields_; }
  long long detail_written() const { return detail_written_; }
  bool detail_truncated() const { return detail_truncated_; }

 private:
  void exact_add(const std::string& field, bool ok, const std::string& replay, const std::string& logged) {
    auto& counter = exact_[field];
    ++counter.first;
    if (ok) return;
    ++counter.second;
    decision_ok_ = false;
    if (decision_notes_.size() < 12)
      decision_notes_.push_back(field + " replay=" + replay + " log=" + logged);
    if (!first_decision_.seen)
      first_decision_ = Divergence{true, ctx_.line, ctx_.seq, ctx_.kind, ctx_.phase, field, 0.0, 0.0, 0.0,
                                   "replay=" + replay + " log=" + logged};
    if (field.rfind("time.", 0) == 0 && !first_time_.seen)
      first_time_ = Divergence{true, ctx_.line, ctx_.seq, ctx_.kind, ctx_.phase, field, 0.0, 0.0, 0.0,
                               "replay=" + replay + " log=" + logged};
  }

  std::ofstream trace_;
  std::ofstream detail_;
  Ctx ctx_;
  double max_abs_{0.0};
  double max_gate_{0.0};
  std::string argmax_;
  double argmax_replay_{0.0};
  double argmax_logged_{0.0};
  bool decision_ok_{true};
  bool time_ok_{true};
  std::vector<std::string> decision_notes_;
  long records_{0};
  std::map<std::string, long long> by_phase_;
  long long records_ideal_{0};
  long long records_over_hard_{0};
  long long over_ideal_fields_{0};
  long long detail_written_{0};
  bool detail_truncated_{false};
  bool previous_hard_{false};
  std::map<std::string, Stats> stats_;
  std::map<std::string, std::pair<long long, long long>> exact_;
  Divergence first_any_{};
  Divergence first_hard_{};
  Divergence first_decision_{};
  Divergence first_time_{};
  Divergence first_sustained_{};
};

std::string state_dump(const companion::Estimate& estimate) {
  Obj object;
  object.put_uint("sim_time_us", estimate.sim_time_us);
  object.put_num("x", estimate.pose.x_m);
  object.put_num("y", estimate.pose.y_m);
  object.put_num("z", estimate.pose.z_m);
  object.put_num("roll", estimate.pose.roll_rad);
  object.put_num("pitch", estimate.pose.pitch_rad);
  object.put_num("yaw", estimate.pose.yaw_rad);
  object.put_num("vx", estimate.velocity_enu_mps.x());
  object.put_num("vy", estimate.velocity_enu_mps.y());
  object.put_num("vz", estimate.velocity_enu_mps.z());
  std::ostringstream covariance;
  covariance << '[';
  for (int row = 0; row < 7; ++row)
    for (int col = 0; col < 7; ++col) {
      if (row || col) covariance << ',';
      covariance << num(estimate.covariance(row, col));
    }
  covariance << ']';
  object.put("covariance", covariance.str());
  object.put_bool("xy_valid", estimate.xy_valid);
  object.put_bool("xy_structural_valid", estimate.xy_structural_valid);
  object.put_bool("flow_valid", estimate.flow_valid);
  object.put_bool("z_valid", estimate.z_valid);
  object.put_str("mode", estimate.localization_mode);
  return object.str();
}

std::string logged_state_dump(const json& logged, const char* schema) {
  Obj object;
  if (std::string(schema) == "recorded") {
    object.put_uint("sim_time_us", need_u64(logged, "sim_time_us", "detail"));
    const auto& pose = need_array(logged, "pose_m_rad", 6, "detail");
    object.put_num("x", array_num(pose, 0, "detail"));
    object.put_num("y", array_num(pose, 1, "detail"));
    object.put_num("z", array_num(pose, 2, "detail"));
    object.put_num("roll", array_num(pose, 3, "detail"));
    object.put_num("pitch", array_num(pose, 4, "detail"));
    object.put_num("yaw", array_num(pose, 5, "detail"));
    const auto& velocity = need_array(logged, "velocity_enu_mps", 3, "detail");
    object.put_num("vx", array_num(velocity, 0, "detail"));
    object.put_num("vy", array_num(velocity, 1, "detail"));
    object.put_num("vz", array_num(velocity, 2, "detail"));
    object.put("covariance", need_array(logged, "covariance", 49, "detail").dump());
    object.put_str("mode", need_str(logged, "localization_mode", "detail"));
  } else {
    object.put_uint("sim_time_us", need_u64(logged, "sim_time_us", "detail"));
    object.put_num("x", need_num(logged, "x_m", "detail"));
    object.put_num("y", need_num(logged, "y_m", "detail"));
    object.put_num("z", need_num(logged, "z_m", "detail"));
    object.put_num("yaw", need_num(logged, "yaw_rad", "detail"));
    object.put_num("vx", need_num(logged, "vx_mps", "detail"));
    object.put_num("vy", need_num(logged, "vy_mps", "detail"));
    object.put_num("vz", need_num(logged, "vz_mps", "detail"));
    object.put("covariance", need_array(logged, "pose_covariance", 9, "detail").dump());
    object.put_str("mode", need_str(logged, "localization_mode", "detail"));
  }
  return object.str();
}

void Session::end(const std::string& reason_replay, const std::string& reason_logged,
                  const companion::Estimate* replay_state, const json* logged_state, const char* state_schema) {
  const bool ideal = max_gate_ <= kIdealEps;
  const bool hard = max_abs_ > kHardEps;
  if (ideal) ++records_ideal_;
  if (hard) ++records_over_hard_;
  if (hard && previous_hard_ && !first_sustained_.seen)
    first_sustained_ =
        Divergence{true, ctx_.line, ctx_.seq, ctx_.kind, ctx_.phase, argmax_, 0.0, 0.0, max_abs_, "second consecutive"};
  previous_hard_ = hard;
  if (max_abs_ > 0.0 && !first_any_.seen)
    first_any_ = Divergence{true, ctx_.line, ctx_.seq, ctx_.kind, ctx_.phase, argmax_, argmax_replay_, argmax_logged_,
                            max_abs_, ""};

  Obj line;
  line.put_int("line", ctx_.line);
  line.put_int("seq", ctx_.seq);
  line.put_str("kind", ctx_.kind);
  line.put_str("phase", ctx_.phase);
  line.put_num("max_abs", max_abs_);
  line.put_num("max_gate", max_gate_);
  line.put_str("argmax", argmax_);
  line.put_bool("ideal", ideal);
  line.put_bool("decision_ok", decision_ok_);
  line.put_bool("time_ok", time_ok_);
  line.put_str("reason_replay", reason_replay);
  line.put_str("reason_log", reason_logged);
  trace_ << line.str() << '\n';

  const bool interesting = !ideal || !decision_ok_ || !time_ok_;
  if (!interesting) return;
  if (detail_written_ >= static_cast<long long>(kDetailBudget)) {
    detail_truncated_ = true;
    return;
  }
  ++detail_written_;
  Obj detail;
  detail.put_int("line", ctx_.line);
  detail.put_int("seq", ctx_.seq);
  detail.put_str("kind", ctx_.kind);
  detail.put_str("phase", ctx_.phase);
  detail.put_num("max_abs", max_abs_);
  detail.put_num("max_gate", max_gate_);
  detail.put_str("argmax", argmax_);
  detail.put("replay", replay_state ? state_dump(*replay_state) : "null");
  detail.put("logged", logged_state ? logged_state_dump(*logged_state, state_schema) : "null");
  std::ostringstream notes;
  notes << '[';
  for (std::size_t index = 0; index < decision_notes_.size(); ++index) {
    if (index) notes << ',';
    notes << quoted(decision_notes_[index]);
  }
  notes << ']';
  detail.put("decision_notes", notes.str());
  detail_ << detail.str() << '\n';
}

companion::EstimatorConfig make_config(const fs::path& map_path, const fs::path& config_path,
                                       const fs::path& runtime_dir, int vehicle) {
  std::ifstream map_file(map_path);
  if (!map_file) throw std::runtime_error("cannot read map: " + map_path.string());
  json map;
  map_file >> map;

  companion::EstimatorConfig config;
  config.vehicle_id = vehicle;
  config.initial_covariance.setIdentity();
  config.initial_covariance *= 0.02;
  config.initial_covariance(3, 3) = 0.01;
  config.initial_covariance.block<3, 3>(4, 4) *= 0.1;
  bool found = false;
  for (const auto& spawn : map.at("spawns"))
    if (spawn.at("id").get<int>() == vehicle) {
      config.initial_pose.x_m = spawn.at("x");
      config.initial_pose.y_m = spawn.at("y");
      config.initial_pose.z_m = spawn.at("z");
      config.initial_pose.roll_rad = spawn.value("roll", 0.0);
      config.initial_pose.pitch_rad = spawn.value("pitch", 0.0);
      config.initial_pose.yaw_rad = spawn.value("yaw", 0.0);
      found = true;
    }
  if (!found) throw std::runtime_error("vehicle spawn missing");
  for (const auto& wall : map.at("walls")) {
    companion::MapLineSegment segment;
    segment.start_m = Eigen::Vector2d(wall.at("x1").get<double>(), wall.at("y1").get<double>());
    segment.end_m = Eigen::Vector2d(wall.at("x2").get<double>(), wall.at("y2").get<double>());
    segment.z_min_m = wall.at("z_min");
    segment.z_max_m = wall.at("z_max");
    config.map_lines.push_back(segment);
  }
  config.floor_z_m = map.value("room", json::object()).value("floor_z", 0.0);
  if (map.contains("terrain_index_file") && !map.contains("terrain_triangles_file"))
    throw std::runtime_error("terrain_index_file requires terrain_triangles_file");
  if (map.contains("terrain_triangles_file")) {
    const fs::path raw = map_path.parent_path() / map.at("terrain_triangles_file").get<std::string>();
    if (map.contains("terrain_index_file")) {
      const auto index = companion::terrain_index::ResolveIndexPath(raw, map.at("terrain_index_file").get<std::string>());
      const auto verified = companion::terrain_index::VerifiedIndexPath(raw, index, kTerrainIndexBuildCommand);
      try {
        config.terrain = companion::TerrainMap::loadCompact(verified);
      } catch (const std::exception& error) {
        throw std::runtime_error(std::string(error.what()) + " (rebuild with: " + kTerrainIndexBuildCommand + ")");
      }
    } else {
      config.terrain = companion::TerrainMap::load(raw);
    }
  }
  if (map.contains("safe_waypoints"))
    for (const auto& waypoint : map.at("safe_waypoints")) {
      companion::Pose2 pose;
      pose.x_m = waypoint.at("x");
      pose.y_m = waypoint.at("y");
      pose.yaw_rad = waypoint.value("yaw", 0.0);
      config.safe_waypoints.push_back(pose);
    }
  if (map.contains("vehicle_waypoints")) {
    const auto key = std::to_string(vehicle);
    if (map.at("vehicle_waypoints").contains(key)) {
      config.safe_waypoints.clear();
      for (const auto& waypoint : map.at("vehicle_waypoints").at(key)) {
        companion::Pose2 pose;
        pose.x_m = waypoint.at("x");
        pose.y_m = waypoint.at("y");
        pose.yaw_rad = waypoint.value("yaw", 0.0);
        config.safe_waypoints.push_back(pose);
      }
    }
  }
  for (int sensor = 0; sensor < 3; ++sensor) {
    config.tof_mounts[sensor].yaw_rad = (sensor == 1 ? 120 : sensor == 2 ? -120 : 0) * companion::kPi / 180;
    config.tof_mounts[sensor].pitch_down_rad = 20 * companion::kPi / 180;
    config.tof_mounts[sensor].horizontal_fov_rad = config.tof_mounts[sensor].vertical_fov_rad = companion::kPi / 4;
    config.tof_mounts[sensor].translation_body_m =
        Eigen::Vector3d(sensor == 0 ? .4 : -.2, sensor == 0 ? 0.0 : (sensor == 1 ? .3464101615 : -.3464101615), .08);
  }
  const auto active_contract = runtime_dir / "companion_config.json";
  if (fs::exists(active_contract)) {
    std::ifstream contract_file(active_contract);
    if (!contract_file) throw std::runtime_error("cannot read sensor contract");
    json contract;
    contract_file >> contract;
    const auto sensor = contract.contains("sensor_contract") ? contract.at("sensor_contract") : contract;
    if (sensor.contains("tof_hfov_rad"))
      for (int index = 0; index < 3; ++index) config.tof_mounts[index].horizontal_fov_rad = sensor.at("tof_hfov_rad");
    if (sensor.contains("tof_vfov_rad"))
      for (int index = 0; index < 3; ++index) config.tof_mounts[index].vertical_fov_rad = sensor.at("tof_vfov_rad");
    if (sensor.contains("tof_yaw_rad"))
      for (int index = 0; index < 3; ++index) config.tof_mounts[index].yaw_rad = sensor.at("tof_yaw_rad").at(index);
    if (sensor.contains("tof_pitch_down_rad"))
      for (int index = 0; index < 3; ++index) config.tof_mounts[index].pitch_down_rad = sensor.at("tof_pitch_down_rad");
    if (sensor.contains("tof_origins_body_m"))
      for (int index = 0; index < 3; ++index)
        for (int axis = 0; axis < 3; ++axis)
          config.tof_mounts[index].translation_body_m(axis) = sensor.at("tof_origins_body_m").at(index).at(axis);
  }
  if (fs::exists(config_path)) {
    std::ifstream config_file(config_path);
    if (!config_file) throw std::runtime_error("cannot read companion config");
    json root;
    config_file >> root;
    const auto settings = root.value("companion", json::object());
    if (settings.contains("tof_mounts")) {
      const auto& mounts = settings.at("tof_mounts");
      if (!mounts.is_array() || mounts.size() != 3) throw std::runtime_error("tof_mounts must have 3 entries");
      for (int index = 0; index < 3; ++index) {
        auto& mount = config.tof_mounts[index];
        const auto& entry = mounts.at(index);
        mount.yaw_rad = entry.value("yaw_rad", mount.yaw_rad);
        mount.roll_rad = entry.value("roll_rad", 0.0);
        mount.pitch_down_rad = entry.value("pitch_down_rad", mount.pitch_down_rad);
        mount.horizontal_fov_rad = entry.value("horizontal_fov_rad", mount.horizontal_fov_rad);
        mount.vertical_fov_rad = entry.value("vertical_fov_rad", mount.vertical_fov_rad);
        mount.min_range_m = entry.value("min_range_m", mount.min_range_m);
        mount.max_range_m = entry.value("max_range_m", mount.max_range_m);
        if (entry.contains("translation_body_m"))
          for (int axis = 0; axis < 3; ++axis) mount.translation_body_m(axis) = entry.at("translation_body_m").at(axis);
      }
    }
  }
  return config;
}

std::string config_dump(const companion::EstimatorConfig& config) {
  Obj object;
  object.put_int("vehicle_id", config.vehicle_id);
  Obj pose;
  pose.put_num("x_m", config.initial_pose.x_m);
  pose.put_num("y_m", config.initial_pose.y_m);
  pose.put_num("z_m", config.initial_pose.z_m);
  pose.put_num("roll_rad", config.initial_pose.roll_rad);
  pose.put_num("pitch_rad", config.initial_pose.pitch_rad);
  pose.put_num("yaw_rad", config.initial_pose.yaw_rad);
  object.put("initial_pose", pose.str());
  std::ostringstream covariance;
  covariance << '[';
  for (int row = 0; row < 7; ++row)
    for (int col = 0; col < 7; ++col) {
      if (row || col) covariance << ',';
      covariance << num(config.initial_covariance(row, col));
    }
  covariance << ']';
  object.put("initial_covariance", covariance.str());
  std::ostringstream mounts;
  mounts << '[';
  for (int index = 0; index < 3; ++index) {
    if (index) mounts << ',';
    Obj mount;
    Obj translation;
    translation.put_num("x", config.tof_mounts[index].translation_body_m.x());
    translation.put_num("y", config.tof_mounts[index].translation_body_m.y());
    translation.put_num("z", config.tof_mounts[index].translation_body_m.z());
    mount.put("translation_body_m", translation.str());
    mount.put_num("yaw_rad", config.tof_mounts[index].yaw_rad);
    mount.put_num("roll_rad", config.tof_mounts[index].roll_rad);
    mount.put_num("pitch_down_rad", config.tof_mounts[index].pitch_down_rad);
    mount.put_num("horizontal_fov_rad", config.tof_mounts[index].horizontal_fov_rad);
    mount.put_num("vertical_fov_rad", config.tof_mounts[index].vertical_fov_rad);
    mount.put_num("min_range_m", config.tof_mounts[index].min_range_m);
    mount.put_num("max_range_m", config.tof_mounts[index].max_range_m);
    mounts << mount.str();
  }
  mounts << ']';
  object.put("tof_mounts", mounts.str());
  object.put_bool("terrain_loaded", static_cast<bool>(config.terrain));
  object.put_num("terrain_range_gate_m", config.terrain_range_gate_m);
  object.put_num("terrain_plane_gate_m", config.terrain_plane_gate_m);
  object.put_num("terrain_max_translation_update_m", config.terrain_max_translation_update_m);
  object.put_num("terrain_max_yaw_update_rad", config.terrain_max_yaw_update_rad);
  object.put_num("tof_sigma_m", config.tof_sigma_m);
  object.put_num("height_sigma_m", config.height_sigma_m);
  object.put_num("baro_sigma_m", config.baro_sigma_m);
  object.put_num("initial_z_sigma_m", config.initial_z_sigma_m);
  object.put_num("floor_z_m", config.floor_z_m);
  object.put_uint("tof_timeout_us", config.tof_timeout_us);
  object.put_uint("height_timeout_us", config.height_timeout_us);
  object.put_uint("prediction_timeout_us", config.prediction_timeout_us);
  object.put_uint("flow_timeout_us", config.flow_timeout_us);
  object.put_uint("spawn_prior_timeout_us", config.spawn_prior_timeout_us);
  object.put_num("flow_xy_covariance_limit", config.flow_xy_covariance_limit);
  object.put_num("spawn_prior_xy_variance_limit", config.spawn_prior_xy_variance_limit);
  object.put_bool("use_baro_fallback", config.use_baro_fallback);
  object.put_int("map_lines", static_cast<long long>(config.map_lines.size()));
  object.put_int("safe_waypoints", static_cast<long long>(config.safe_waypoints.size()));
  return object.str();
}

/** @brief 落地清速使用的着地高度与机体离地高度。 */
struct GroundResetConfig {
  double home_ground_z_m{0.0};
  double body_clearance_m{kDefaultBodyClearanceM};
};

/**
 * @brief 按生产 runner 的取值顺序读取落地门限：team_mission 覆盖默认值。
 * @param fallback_ground_z_m 未声明 home_ground_z_m 时的初始位姿高度。
 * @note 默认值取生产代码的 initial_pose.z_m-0.0375 与 0.0125，不改成固定常量。
 */
GroundResetConfig read_ground_reset_config(const fs::path& map_path, double fallback_ground_z_m) {
  std::ifstream map_file(map_path);
  if (!map_file) throw std::runtime_error("cannot read map for ground reset config: " + map_path.string());
  json map;
  map_file >> map;
  const json team = map.value("team_mission", json::object());
  GroundResetConfig result;
  result.home_ground_z_m = fallback_ground_z_m - kDefaultHomeGroundOffsetM;
  result.body_clearance_m = kDefaultBodyClearanceM;
  if (team.contains("home_ground_z_m"))
    result.home_ground_z_m = need_num(team, "home_ground_z_m", "team_mission");
  if (team.contains("body_clearance_m"))
    result.body_clearance_m = need_num(team, "body_clearance_m", "team_mission");
  return result;
}

/** @brief 把日志记录的状态对象与回放状态逐项比较（七维状态、七乘七协方差与来源标志）。 */
void compare_state(Session& session, const companion::Estimate& replay, const json& logged, const std::string& where) {
  session.add_time("time.state", replay.sim_time_us, need_u64(logged, "sim_time_us", where));
  if (logged.contains("pose_m_rad")) {
    const auto& pose = need_array(logged, "pose_m_rad", 6, where);
    session.add_num("pose.x_m", replay.pose.x_m, array_num(pose, 0, where));
    session.add_num("pose.y_m", replay.pose.y_m, array_num(pose, 1, where));
    session.add_num("pose.z_m", replay.pose.z_m, array_num(pose, 2, where));
    session.add_num("pose.roll_rad", replay.pose.roll_rad, array_num(pose, 3, where));
    session.add_num("pose.pitch_rad", replay.pose.pitch_rad, array_num(pose, 4, where));
    session.add_num("pose.yaw_rad", replay.pose.yaw_rad, array_num(pose, 5, where));
    const auto& velocity = need_array(logged, "velocity_enu_mps", 3, where);
    session.add_num("velocity.vx", replay.velocity_enu_mps.x(), array_num(velocity, 0, where));
    session.add_num("velocity.vy", replay.velocity_enu_mps.y(), array_num(velocity, 1, where));
    session.add_num("velocity.vz", replay.velocity_enu_mps.z(), array_num(velocity, 2, where));
    const auto& covariance = need_array(logged, "covariance", 49, where);
    for (int row = 0; row < 7; ++row)
      for (int col = 0; col < 7; ++col) {
        const std::string name = "P." + std::to_string(row) + "." + std::to_string(col);
        session.add_num(name, replay.covariance(row, col), array_num(covariance, static_cast<std::size_t>(row * 7 + col), where));
      }
    session.add_bool("flag.xy_valid", replay.xy_valid, need_bool(logged, "xy_valid", where));
    session.add_bool("flag.flow_valid", replay.flow_valid, need_bool(logged, "flow_valid", where));
    session.add_bool("flag.xy_structural_valid", replay.xy_structural_valid,
                     need_bool(logged, "xy_structural_valid", where));
    session.add_bool("flag.z_valid", replay.z_valid, need_bool(logged, "z_valid", where));
    session.add_str("mode", replay.localization_mode, need_str(logged, "localization_mode", where));
  } else {
    session.add_num("pose.x_m", replay.pose.x_m, need_num(logged, "x_m", where));
    session.add_num("pose.y_m", replay.pose.y_m, need_num(logged, "y_m", where));
    session.add_num("pose.z_m", replay.pose.z_m, need_num(logged, "z_m", where));
    session.add_num("pose.yaw_rad", replay.pose.yaw_rad, need_num(logged, "yaw_rad", where));
    session.add_num("velocity.vx", replay.velocity_enu_mps.x(), need_num(logged, "vx_mps", where));
    session.add_num("velocity.vy", replay.velocity_enu_mps.y(), need_num(logged, "vy_mps", where));
    session.add_num("velocity.vz", replay.velocity_enu_mps.z(), need_num(logged, "vz_mps", where));
    const auto& covariance = need_array(logged, "pose_covariance", 9, where);
    for (int row = 0; row < 3; ++row)
      for (int col = 0; col < 3; ++col) {
        const std::string name = "P." + std::to_string(row) + "." + std::to_string(col);
        session.add_num(name, replay.covariance(row, col), array_num(covariance, static_cast<std::size_t>(row * 3 + col), where));
      }
    session.add_bool("flag.xy_valid", replay.xy_valid, need_bool(logged, "xy_valid", where));
    session.add_bool("flag.flow_valid", replay.flow_valid, need_bool(logged, "flow_valid", where));
    session.add_bool("flag.xy_structural_valid", replay.xy_structural_valid,
                     need_bool(logged, "xy_structural_valid", where));
    session.add_bool("flag.z_valid", replay.z_valid, need_bool(logged, "z_valid", where));
    session.add_bool("flag.height_assisted", replay.height_assisted, need_bool(logged, "height_assisted", where));
    session.add_bool("flag.vz_derived_from_height", replay.vz_derived_from_height,
                     need_bool(logged, "vz_derived_from_height", where));
    session.add_bool("flag.spawn_prior_valid", replay.spawn_prior_valid, need_bool(logged, "spawn_prior_valid", where));
    session.add_bool("flag.degenerate_geometry", replay.degenerate_geometry,
                     need_bool(logged, "degenerate_geometry", where));
    session.add_num("position_confidence", replay.position_confidence, need_num(logged, "position_confidence", where));
    session.add_num("xy_uncertainty_m", replay.xy_uncertainty_m, need_num(logged, "xy_uncertainty_m", where));
    session.add_str("mode", replay.localization_mode, need_str(logged, "localization_mode", where));
  }
}

void compare_report(Session& session, const companion::FusionReport& report, const json& logged, const std::string& where,
                    ReportKind kind) {
  session.add_bool("report.accepted", report.accepted, need_bool(logged, "accepted", where));
  session.add_bool("report.gated", report.gated, need_bool(logged, "gated", where));
  session.add_bool("report.stale", report.stale, need_bool(logged, "stale", where));
  session.add_bool("report.degenerate", report.degenerate, need_bool(logged, "degenerate", where));
  session.add_int("report.inliers", report.inliers, need_i64(logged, "inliers", where));
  session.add_str("report.reason", report.reason, need_str(logged, "reason", where));
  if (kind == ReportKind::Tof) {
    session.add_num("tof.residual_rms_m", report.innovation_norm, need_num(logged, "residual_rms_m", where));
    session.add_int("tof.fit_rank", report.fit_rank, need_i64(logged, "fit_rank", where));
    session.add_num("tof.fit_translation_m", report.fit_translation_m, need_num(logged, "fit_translation_m", where));
    session.add_num("tof.fit_yaw_rad", report.fit_yaw_rad, need_num(logged, "fit_yaw_rad", where));
    session.add_num("tof.fit_dx_m", report.fit_dx_m, need_num(logged, "fit_dx_m", where));
    session.add_num("tof.fit_dy_m", report.fit_dy_m, need_num(logged, "fit_dy_m", where));
    session.add_int("tof.support_initial", report.support_initial, need_i64(logged, "support_initial", where));
    session.add_int("tof.support_retained", report.support_retained, need_i64(logged, "support_retained", where));
    session.add_bool("tof.bounded_recovery_requested", report.bounded_recovery_requested,
                     need_bool(logged, "bounded_recovery_requested", where));
    session.add_str("tof.recovery_gate", report.recovery_gate, need_str(logged, "recovery_gate", where));
  } else if (kind == ReportKind::Flow) {
    session.add_num("flow.innovation_norm", report.innovation_norm, need_num(logged, "innovation_norm_mps", where));
    const auto& nis = need(logged, "innovation_nis", where);
    session.add_bool("flow.nis_present", report.innovation_nis.has_value(), !nis.is_null());
    if (report.innovation_nis.has_value() && !nis.is_null())
      session.add_num("flow.innovation_nis", *report.innovation_nis, nis.get<double>());
  } else {
    session.add_num("height.innovation_norm", report.innovation_norm, need_num(logged, "innovation_norm_m", where));
  }
}

companion::ImuSample build_imu(const json& row, const std::pair<uint32_t, double>& pressure, const std::string& where) {
  companion::ImuSample sample;
  sample.sim_time_us = need_u64(row, "mapped_us", where);
  sample.attitude_valid = need_bool(row, "attitude_valid", where);
  sample.roll_flu_rad = need_num(row, "roll_flu_rad", where);
  sample.pitch_flu_rad = need_num(row, "pitch_flu_rad", where);
  sample.yaw_enu_rad = need_num(row, "source_yaw_rad", where);
  sample.acceleration_valid = need_bool(row, "acceleration_valid", where);
  const auto& acceleration = need_array(row, "acceleration_enu_mps2", 3, where);
  sample.acceleration_enu_mps2 =
      Eigen::Vector3d(array_num(acceleration, 0, where), array_num(acceleration, 1, where), array_num(acceleration, 2, where));
  if (need_bool(row, "acceleration_yaw_dependent", where)) {
    companion::YawDependentAcceleration dependent;
    dependent.reference_yaw_rad = need_num(row, "acceleration_reference_yaw_rad", where);
    const auto& rotating = need_array(row, "acceleration_rotating_enu_mps2", 3, where);
    dependent.rotating_enu_mps2 =
        Eigen::Vector3d(array_num(rotating, 0, where), array_num(rotating, 1, where), array_num(rotating, 2, where));
    sample.acceleration_yaw_dependence = dependent;
  }
  sample.impulse_time_us = need_u64(row, "impulse_time_us", where);
  sample.impulse_uncertainty_mps = need_num(row, "impulse_uncertainty_mps", where);
  sample.pressure_valid = (pressure.first & (1u << 9)) != 0;
  sample.absolute_pressure_hpa = pressure.second;
  return sample;
}

/** @brief 取日志阶段在给定仿真时刻的飞行状态（armed/landed）。 */
FlightSample flight_at(const std::vector<FlightSample>& history, uint64_t sim_time_us) {
  FlightSample result{};
  for (const auto& sample : history) {
    if (sample.sim_time_us > sim_time_us) break;
    result = sample;
  }
  return result;
}

/** @brief 64 位 FNV-1a 指纹；用于独立核对两臂输入与注入报文，不承担密码学用途。 */
struct Fnv1a64 {
  uint64_t state{0xcbf29ce484222325ULL};
  void bytes(const void* data, std::size_t size) {
    const auto* text = static_cast<const unsigned char*>(data);
    for (std::size_t index = 0; index < size; ++index) {
      state ^= text[index];
      state *= 0x100000001b3ULL;
    }
  }
  void u64(uint64_t value) { bytes(&value, sizeof(value)); }
  void i64(long long value) { u64(static_cast<uint64_t>(value)); }
  void dbl(double value) { bytes(&value, sizeof(value)); }
  void text(const std::string& value) {
    u64(value.size());
    bytes(value.data(), value.size());
  }
  std::string hex() const {
    char buffer[17];
    std::snprintf(buffer, sizeof(buffer), "%016llx", static_cast<unsigned long long>(state));
    return std::string(buffer);
  }
};

/** @brief 融合报告全字段文本；两臂逐字段比对以此为准。 */
std::string dump_report(const companion::FusionReport& report) {
  Obj object;
  object.put_bool("accepted", report.accepted);
  object.put_bool("stale", report.stale);
  object.put_bool("gated", report.gated);
  object.put_bool("degenerate", report.degenerate);
  object.put_int("inliers", report.inliers);
  object.put_num("innovation_norm", report.innovation_norm);
  if (report.innovation_nis.has_value())
    object.put_num("innovation_nis", *report.innovation_nis);
  else
    object.put("innovation_nis", "null");
  object.put_int("fit_rank", report.fit_rank);
  object.put_num("fit_translation_m", report.fit_translation_m);
  object.put_num("fit_yaw_rad", report.fit_yaw_rad);
  object.put_num("fit_dx_m", report.fit_dx_m);
  object.put_num("fit_dy_m", report.fit_dy_m);
  object.put_int("support_initial", report.support_initial);
  object.put_int("support_retained", report.support_retained);
  object.put_bool("bounded_recovery_requested", report.bounded_recovery_requested);
  object.put_str("recovery_gate", report.recovery_gate);
  object.put_str("reason", report.reason);
  return object.str();
}

/** @brief 控制意图全字段文本。 */
std::string dump_control(const companion::ControlIntention& intention) {
  Obj object;
  object.put_uint("sim_time_us", intention.sim_time_us);
  object.put_str("mode", intention.mode);
  object.put_num("vx", intention.velocity_flu_mps.x());
  object.put_num("vy", intention.velocity_flu_mps.y());
  object.put_num("vz", intention.velocity_flu_mps.z());
  object.put_num("yaw_rate", intention.yaw_rate_ref_rad_s);
  object.put_num("target_yaw_error", intention.target_yaw_error_rad);
  object.put_num("target_range_m", intention.target_range_m);
  object.put_bool("target_valid", intention.target_valid);
  object.put_bool("avoidance_active", intention.avoidance_active);
  object.put_bool("safe_to_arm", intention.safe_to_arm);
  object.put_bool("waypoint_valid", intention.waypoint_valid);
  object.put_int("waypoint_index", intention.waypoint_index);
  object.put_str("source", intention.source);
  return object.str();
}

/** @brief 由生产 estimate 数据报行构造估计快照；用于邻机报文往返与正控制夹具。 */
companion::Estimate estimate_from_row(const json& row, int expected_vehicle, const std::string& where) {
  companion::Estimate estimate;
  estimate.sim_time_us = need_u64(row, "sim_time_us", where);
  estimate.vehicle_id = static_cast<int>(need_i64(row, "vehicle", where));
  if (estimate.vehicle_id != expected_vehicle) throw RowError(where + ": unexpected vehicle id");
  estimate.pose.x_m = need_num(row, "x_m", where);
  estimate.pose.y_m = need_num(row, "y_m", where);
  estimate.pose.z_m = need_num(row, "z_m", where);
  estimate.pose.yaw_rad = need_num(row, "yaw_rad", where);
  estimate.velocity_enu_mps = Eigen::Vector3d(need_num(row, "vx_mps", where), need_num(row, "vy_mps", where),
                                              need_num(row, "vz_mps", where));
  const auto& covariance = need_array(row, "pose_covariance", 9, where);
  for (int index = 0; index < 9; ++index)
    estimate.covariance(index / 3, index % 3) = array_num(covariance, static_cast<std::size_t>(index), where);
  estimate.initialized = true;
  estimate.xy_valid = need_bool(row, "xy_valid", where);
  estimate.xy_structural_valid = need_bool(row, "xy_structural_valid", where);
  estimate.spawn_prior_valid = need_bool(row, "spawn_prior_valid", where);
  estimate.z_valid = need_bool(row, "z_valid", where);
  estimate.height_assisted = need_bool(row, "height_assisted", where);
  estimate.vz_derived_from_height = need_bool(row, "vz_derived_from_height", where);
  estimate.degenerate_geometry = need_bool(row, "degenerate_geometry", where);
  estimate.flow_valid = need_bool(row, "flow_valid", where);
  estimate.position_confidence = need_num(row, "position_confidence", where);
  estimate.xy_uncertainty_m = need_num(row, "xy_uncertainty_m", where);
  estimate.localization_mode = need_str(row, "localization_mode", where);
  estimate.source = "ESTIMATE";
  return estimate;
}

/** @brief 同一次运行中某台邻机发出的一条 estimate 数据报。 */
struct PeerMessage {
  uint64_t sim_time_us{0};
  std::string payload;
  int vehicle{-1};
  long row{0};
  std::string file;
};

struct PeerLoadResult {
  std::vector<PeerMessage> messages;
  long files{0};
  long rows_scanned{0};
  long estimate_rows{0};
  long canonical_mismatch{0};
  long canonical_byte_equal{0};
  long canonical_json_equal{0};
  long canonical_value_mismatch{0};
  std::string first_canonical_note;
  std::string files_json{"[]"};
};

/**
 * @brief 读取同一次运行中其他车的 estimate 数据报，按原字段经生产序列化/解析往返。
 * @note 只接受日志中实际发出的数据报行；位置来自该次运行的估计输出，不是真值。
 */
PeerLoadResult load_peer_messages(const fs::path& run_dir, int self_vehicle) {
  PeerLoadResult result;
  std::ostringstream files;
  files << '[';
  bool first_file = true;
  for (int vehicle = 0; vehicle < 32; ++vehicle) {
    if (vehicle == self_vehicle) continue;
    const fs::path path = run_dir / ("companion_" + std::to_string(vehicle) + ".jsonl");
    if (!fs::exists(path)) continue;
    std::ifstream input(path, std::ios::binary);
    if (!input) throw std::runtime_error("cannot read peer log: " + path.string());
    ++result.files;
    long rows = 0;
    long estimates = 0;
    std::string line;
    while (std::getline(input, line)) {
      ++rows;
      if (!line.empty() && line.back() == '\r') line.pop_back();
      if (line.empty()) continue;
      if (line.find("\"kind\":\"estimate\"") == std::string::npos) continue;
      const json row = json::parse(line);
      if (row.value("kind", "") != "estimate") continue;
      ++estimates;
      const std::string where = path.filename().string() + " row " + std::to_string(rows);
      const companion::Estimate estimate = estimate_from_row(row, vehicle, where);
      const std::string payload = companion::serializeEstimateDatagram(estimate);
      const auto parsed = companion::parsePeerEstimateDatagram(payload, self_vehicle);
      if (!parsed || parsed->vehicle_id != vehicle)
        throw RowError(where + ": serialized datagram does not parse back to the source vehicle");
      if (payload == line) {
        ++result.canonical_byte_equal;
      } else {
        ++result.canonical_mismatch;
        const json rebuilt = json::parse(payload);
        if (rebuilt == row) {
          ++result.canonical_json_equal;
          if (result.first_canonical_note.empty())
            result.first_canonical_note = where + ": byte difference only, same JSON object (key order or formatting)";
        } else {
          ++result.canonical_value_mismatch;
          std::string detail;
          for (auto item = row.begin(); item != row.end(); ++item) {
            const auto other = rebuilt.find(item.key());
            if (other == rebuilt.end()) {
              detail += " missing:" + item.key();
            } else if (*other != item.value()) {
              detail += " changed:" + item.key() + "=" + item.value().dump() + "->" + other->dump();
            }
          }
          for (auto item = rebuilt.begin(); item != rebuilt.end(); ++item)
            if (!row.contains(item.key())) detail += " extra:" + item.key() + "=" + item.value().dump();
          if (result.first_canonical_note.empty() || result.canonical_value_mismatch == 1)
            result.first_canonical_note = where + ":" + detail;
        }
      }
      result.messages.push_back(PeerMessage{parsed->sim_time_us, payload, vehicle, rows, path.filename().string()});
    }
    result.rows_scanned += rows;
    result.estimate_rows += estimates;
    if (!first_file) files << ',';
    first_file = false;
    files << "{\"file\":" << quoted(path.filename().string()) << ",\"rows\":" << rows
          << ",\"estimate_rows\":" << estimates << '}';
  }
  files << ']';
  result.files_json = files.str();
  if (result.canonical_value_mismatch != 0)
    throw std::runtime_error("peer datagram round-trip changed fields: " + result.first_canonical_note);
  std::stable_sort(result.messages.begin(), result.messages.end(),
                   [](const PeerMessage& left, const PeerMessage& right) {
                     if (left.sim_time_us != right.sim_time_us) return left.sim_time_us < right.sim_time_us;
                     return left.vehicle < right.vehicle;
                   });
  return result;
}

/** @brief on 臂的邻机报文投递：按报文自带仿真时间推进，经生产解析器写入缓存。 */
struct PeerFeed {
  std::vector<PeerMessage> messages;
  std::size_t cursor{0};
  uint64_t delay_us{0};
  int drop_every{0};
  int self_vehicle{3};
  long considered{0};
  long delivered{0};
  long dropped{0};
  long parse_ok{0};
  long parse_fail{0};
  Fnv1a64 checksum;
  std::map<int, companion::PeerEstimate> cache;

  void deliver_until(uint64_t now_us) {
    while (cursor < messages.size() && messages[cursor].sim_time_us + delay_us <= now_us) {
      const PeerMessage& message = messages[cursor++];
      ++considered;
      if (drop_every > 0 && (considered % static_cast<long>(drop_every)) == 0) {
        ++dropped;
        continue;
      }
      const auto parsed = companion::parsePeerEstimateDatagram(message.payload, self_vehicle);
      if (!parsed || parsed->vehicle_id == self_vehicle || parsed->vehicle_id < 0 || parsed->vehicle_id > 31) {
        ++parse_fail;
        continue;
      }
      cache[parsed->vehicle_id] = *parsed;
      ++parse_ok;
      ++delivered;
      checksum.text(message.payload);
    }
  }
};

/** @brief 每个发布槽的控制探针；只产出意图，不回灌估计器输入。 */
struct ControlProbe {
  long slots{0};
  long avoidance_slots{0};
  long nonzero_slots{0};
  long fresh_peer_slots{0};
  long stale_entries{0};
  uint64_t max_fresh_age_us{0};
  double nearest_m{0.0};
  bool have_nearest{false};
  std::ofstream* out{nullptr};

  void step(long line, uint64_t now_us, const companion::Estimate& estimate,
            const std::map<int, companion::PeerEstimate>& cache, const std::vector<companion::Pose2>& waypoints,
            int* waypoint_index, double waypoint_radius_m) {
    ++slots;
    std::vector<companion::PeerEstimate> peers;
    long fresh = 0;
    long stale = 0;
    double nearest = 0.0;
    bool have = false;
    for (const auto& entry : cache) {
      const companion::PeerEstimate& peer = entry.second;
      peers.push_back(peer);
      const bool usable = peer.sim_time_us != 0 && now_us >= peer.sim_time_us && now_us - peer.sim_time_us <= 400000;
      if (!usable) {
        ++stale;
        continue;
      }
      ++fresh;
      max_fresh_age_us = std::max(max_fresh_age_us, now_us - peer.sim_time_us);
      const double distance = std::hypot(peer.pose.x_m - estimate.pose.x_m, peer.pose.y_m - estimate.pose.y_m);
      if (!have || distance < nearest) {
        nearest = distance;
        have = true;
      }
    }
    if (fresh) ++fresh_peer_slots;
    stale_entries += stale;
    if (have) {
      nearest_m = have_nearest ? std::min(nearest_m, nearest) : nearest;
      have_nearest = true;
    }
    const companion::ControlIntention intention = companion::makeControlIntention(
        now_us, estimate, companion::ArmorObservation{}, companion::CameraConfig{}, peers, waypoints, waypoint_index,
        waypoint_radius_m, false);
    if (intention.avoidance_active) ++avoidance_slots;
    if (intention.velocity_flu_mps.norm() > 0.0) ++nonzero_slots;
    if (!out) return;
    Obj record;
    record.put_str("rec", "control");
    record.put_int("line", line);
    record.put_uint("t_us", now_us);
    record.put_uint("state_time_us", estimate.sim_time_us);
    record.put_int("cache", static_cast<long long>(cache.size()));
    record.put_int("fresh", fresh);
    record.put_int("stale", stale);
    if (have)
      record.put_num("nearest_m", nearest);
    else
      record.put("nearest_m", "null");
    record.put("intention", dump_control(intention));
    *out << record.str() << '\n';
  }
};

/** @brief 逐次估计器调用的 17 位状态与融合报告；两臂同一行号一一对应。 */
void write_state(std::ofstream& out, long line, long long seq, const std::string& kind, const std::string& phase,
                 const companion::Estimate& estimate, const companion::FusionReport* report) {
  Obj record;
  record.put_str("rec", "state");
  record.put_int("line", line);
  record.put_int("seq", seq);
  record.put_str("kind", kind);
  record.put_str("phase", phase);
  record.put("state", state_dump(estimate));
  record.put("report", report ? dump_report(*report) : "null");
  out << record.str() << '\n';
}

struct Arguments {
  fs::path run_dir;
  int vehicle{3};
  fs::path out_dir;
  std::string arm{"off"};
  uint64_t peer_delay_us{0};
  int peer_drop_every{0};
  bool positive_control{false};
};

Arguments parse_arguments(int argc, char** argv) {
  Arguments arguments;
  for (int index = 1; index < argc; ++index) {
    const std::string flag = argv[index];
    const auto next = [&](const char* name) -> std::string {
      if (index + 1 >= argc) throw std::runtime_error(std::string("missing value for ") + name);
      return argv[++index];
    };
    if (flag == "--run")
      arguments.run_dir = next("--run");
    else if (flag == "--vehicle")
      arguments.vehicle = std::stoi(next("--vehicle"));
    else if (flag == "--out")
      arguments.out_dir = next("--out");
    else if (flag == "--arm")
      arguments.arm = next("--arm");
    else if (flag == "--peer-delay-us")
      arguments.peer_delay_us = std::stoull(next("--peer-delay-us"));
    else if (flag == "--peer-drop-every")
      arguments.peer_drop_every = std::stoi(next("--peer-drop-every"));
    else if (flag == "--positive-control")
      arguments.positive_control = true;
    else
      throw std::runtime_error("unknown option " + flag);
  }
  if (arguments.run_dir.empty() || arguments.out_dir.empty()) throw std::runtime_error("--run and --out are required");
  if (arguments.arm != "on" && arguments.arm != "off") throw std::runtime_error("--arm must be on or off");
  if (arguments.arm == "off" && (arguments.peer_delay_us != 0 || arguments.peer_drop_every != 0))
    throw std::runtime_error("--peer-delay-us/--peer-drop-every require --arm on");
  return arguments;
}

/**
 * @brief 生产避碰判据的正控制：夹具由本车已发布估计构造，不使用真值。
 * @note 只证明 1.25 m / 400 ms 判据在该夹具上可触发与不触发，不代表真实链路或实机避碰效果。
 */
int run_positive_control(const Arguments& arguments) {
  fs::create_directories(arguments.out_dir);
  const fs::path log_path = arguments.run_dir / ("companion_" + std::to_string(arguments.vehicle) + ".jsonl");
  std::ifstream input(log_path, std::ios::binary);
  if (!input) throw std::runtime_error("cannot read companion log: " + log_path.string());
  companion::Estimate local;
  long source_row = 0;
  bool found = false;
  std::string line;
  while (std::getline(input, line)) {
    ++source_row;
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line.empty() || line.find("\"kind\":\"estimate\"") == std::string::npos) continue;
    const json row = json::parse(line);
    if (row.value("kind", "") != "estimate") continue;
    if (need_u64(row, "sim_time_us", "positive control") < 1000000) continue;
    local = estimate_from_row(row, arguments.vehicle, "positive control row " + std::to_string(source_row));
    found = true;
    break;
  }
  if (!found) throw std::runtime_error("no estimate row at or after 1 s for positive control");
  const uint64_t now_us = local.sim_time_us;
  const std::vector<companion::Pose2> no_waypoints;
  const std::vector<companion::PeerEstimate> no_peers;
  const companion::ControlIntention baseline = companion::makeControlIntention(
      now_us, local, companion::ArmorObservation{}, companion::CameraConfig{}, no_peers, no_waypoints, nullptr,
      0.45, false);
  struct Case {
    const char* label;
    double dx_m;
    double dy_m;
    uint64_t age_us;
    bool expect_avoidance;
  };
  const Case cases[] = {
      {"near_1_24m_age_399ms", 1.24, 0.0, 399000, true},
      {"far_1_26m_age_399ms", 1.26, 0.0, 399000, false},
      {"stale_0_5m_age_401ms", 0.5, 0.0, 401000, false},
      {"boundary_0_5m_age_400ms", 0.5, 0.0, 400000, true},
  };
  std::ostringstream case_json;
  case_json << '[';
  bool all_pass = true;
  bool first_case = true;
  for (const Case& test : cases) {
    companion::Estimate peer = local;
    peer.vehicle_id = arguments.vehicle == 1 ? 2 : 1;
    peer.sim_time_us = now_us - test.age_us;
    peer.pose.x_m += test.dx_m;
    peer.pose.y_m += test.dy_m;
    const std::string payload = companion::serializeEstimateDatagram(peer);
    const auto parsed = companion::parsePeerEstimateDatagram(payload, arguments.vehicle);
    if (!parsed) throw std::runtime_error(std::string("positive control payload rejected: ") + test.label);
    const std::vector<companion::PeerEstimate> peers{*parsed};
    const companion::ControlIntention intention =
        companion::makeControlIntention(now_us, local, companion::ArmorObservation{}, companion::CameraConfig{},
                                        peers, no_waypoints, nullptr, 0.45, false);
    const double velocity_delta = (intention.velocity_flu_mps - baseline.velocity_flu_mps).norm();
    const bool velocity_changed = velocity_delta > 0.0;
    const bool pass = intention.avoidance_active == test.expect_avoidance &&
                      (test.expect_avoidance ? velocity_changed : !velocity_changed);
    all_pass = all_pass && pass;
    if (!first_case) case_json << ',';
    first_case = false;
    Obj entry;
    entry.put_str("label", test.label);
    entry.put_num("offset_m", std::hypot(test.dx_m, test.dy_m));
    entry.put_uint("age_us", test.age_us);
    entry.put_bool("expect_avoidance", test.expect_avoidance);
    entry.put_bool("avoidance_active", intention.avoidance_active);
    entry.put_num("velocity_delta_mps", velocity_delta);
    entry.put_bool("pass", pass);
    case_json << entry.str();
  }
  case_json << ']';
  Obj summary;
  summary.put_str("schema", "comm-pairing-positive-control/v1");
  summary.put_str("fixture", "estimate-derived local pose with synthetic peer offsets; truth not used");
  summary.put_str("run_dir", arguments.run_dir.string());
  summary.put_int("vehicle", arguments.vehicle);
  summary.put_int("source_row", source_row);
  summary.put_uint("fixture_time_us", now_us);
  summary.put_num("fixture_x_m", local.pose.x_m);
  summary.put_num("fixture_y_m", local.pose.y_m);
  summary.put("baseline", dump_control(baseline));
  summary.put("cases", case_json.str());
  summary.put_bool("pass", all_pass);
  std::ofstream output(arguments.out_dir / "positive-control.json", std::ios::binary);
  if (!output) throw std::runtime_error("cannot write positive-control.json");
  output << summary.str() << '\n';
  std::cout << "positive control pass " << (all_pass ? "true" : "false") << '\n';
  return all_pass ? 0 : 4;
}

int run(const Arguments& arguments) {
  if (arguments.positive_control) return run_positive_control(arguments);
  const fs::path log_path = arguments.run_dir / ("companion_" + std::to_string(arguments.vehicle) + ".jsonl");
  const fs::path map_path = arguments.run_dir / "map.json";
  const fs::path config_path = arguments.run_dir / "companion_config.json";
  fs::create_directories(arguments.out_dir);

  PeerLoadResult peer_load;
  PeerFeed peers;
  long peer_loaded = 0;
  if (arguments.arm == "on") {
    peer_load = load_peer_messages(arguments.run_dir, arguments.vehicle);
    peer_loaded = static_cast<long>(peer_load.messages.size());
    peers.messages = std::move(peer_load.messages);
    peers.delay_us = arguments.peer_delay_us;
    peers.drop_every = arguments.peer_drop_every;
    peers.self_vehicle = arguments.vehicle;
    std::cout << "peer messages " << peer_loaded << " files " << peer_load.files << " rows " << peer_load.rows_scanned
              << " canonical_mismatch " << peer_load.canonical_mismatch << '\n'
              << std::flush;
  }
  std::ofstream state_trace(arguments.out_dir / "state-trace.jsonl", std::ios::binary | std::ios::trunc);
  if (!state_trace) throw std::runtime_error("cannot write state-trace.jsonl");
  ControlProbe probe;
  probe.out = &state_trace;
  int waypoint_index = 0;
  Fnv1a64 local_inputs;
  long state_records = 0;

  std::cout << "loading log " << log_path << '\n' << std::flush;
  std::vector<std::string> lines;
  {
    std::ifstream input(log_path, std::ios::binary);
    if (!input) throw std::runtime_error("cannot read companion log: " + log_path.string());
    std::string line;
    while (std::getline(input, line)) {
      if (!line.empty() && line.back() == '\r') line.pop_back();
      if (line.empty()) continue;
      lines.push_back(std::move(line));
    }
  }
  std::cout << "log rows " << lines.size() << '\n' << std::flush;

  // 第一遍：IMU 气压字段、飞行阶段事件与窗口内静态地标调用。
  std::map<uint64_t, std::pair<uint32_t, double>> pressure_by_boot_us;
  std::vector<FlightSample> flight_history;
  long static_armor_rows_before_stop = 0;
  uint64_t first_static_armor_us = 0;
  long imu_input_rows = 0;
  long duplicate_pressure_keys = 0;
  for (std::size_t index = 0; index < lines.size(); ++index) {
    const json row = json::parse(lines[index]);
    const std::string kind = row.value("kind", "");
    const std::string where = "line " + std::to_string(index + 1);
    if (kind == "imu_input") {
      ++imu_input_rows;
      const uint64_t time_usec = need_u64(row, "time_usec", where);
      const auto fields = static_cast<uint32_t>(need_u64(row, "fields_updated", where));
      const double pressure = need_num(row, "abs_pressure", where);
      if (!pressure_by_boot_us.emplace(time_usec, std::make_pair(fields, pressure)).second) ++duplicate_pressure_keys;
    } else if (kind == "control_intention") {
      FlightSample sample;
      sample.sim_time_us = need_u64(row, "sim_time_us", where);
      sample.armed = need_bool(row, "armed", where);
      sample.landed = need_bool(row, "landed", where);
      if (flight_history.empty() || flight_history.back().armed != sample.armed ||
          flight_history.back().landed != sample.landed)
        flight_history.push_back(sample);
    } else if (kind == "fusion" && row.value("sensor_kind", "") == "static_armor") {
      const uint64_t stamp = need_u64(row, "sim_time_us", where);
      if (need_bool(row, "accepted", where)) {
        if (!first_static_armor_us) first_static_armor_us = stamp;
        else if (stamp < first_static_armor_us) ++static_armor_rows_before_stop;
      }
    }
  }
  if (duplicate_pressure_keys) throw std::runtime_error("duplicate imu_input time_usec keys");
  std::cout << "imu_input rows " << imu_input_rows << " pressure keys " << pressure_by_boot_us.size()
            << " flight events " << flight_history.size() << '\n';
  for (const auto& sample : flight_history)
    std::cout << "flight event t=" << sample.sim_time_us << " armed=" << sample.armed << " landed=" << sample.landed << '\n';
  std::cout << "first accepted static armor us " << first_static_armor_us << '\n' << std::flush;

  const auto config = make_config(map_path, config_path, arguments.run_dir, arguments.vehicle);
  {
    std::ofstream dump(arguments.out_dir / "replay_config.json", std::ios::binary);
    if (!dump) throw std::runtime_error("cannot write replay_config.json");
    dump << config_dump(config) << '\n';
  }
  const GroundResetConfig ground_reset = read_ground_reset_config(map_path, config.initial_pose.z_m);
  {
    std::ofstream dump(arguments.out_dir / "ground_reset_config.json", std::ios::binary);
    if (!dump) throw std::runtime_error("cannot write ground_reset_config.json");
    Obj object;
    object.put_str("source", map_path.string());
    object.put_str("source_key", "team_mission");
    object.put_num("home_ground_z_m", ground_reset.home_ground_z_m);
    object.put_num("body_clearance_m", ground_reset.body_clearance_m);
    object.put_num("gate_m", kGroundResetGateM);
    dump << object.str() << '\n';
  }

  companion::Estimator estimator(config);
  Session session(arguments.out_dir / "trace.jsonl", arguments.out_dir / "detail.jsonl");
  std::vector<std::string> reset_ticks;
  std::vector<std::string> implicit_advance_events;
  long sequence_gaps = 0;
  long long expected_sequence = 1;
  long implicit_advances = 0;
  long state_time_regressions = 0;
  long processed_rows = 0;
  long gyro_calls = 0;
  long flow_calls = 0;
  long height_calls = 0;
  long tof_calls = 0;
  long tof_suppressed = 0;
  long estimate_rows = 0;
  long baro_evaluated = 0;
  bool first_gyro = true;
  uint64_t first_gyro_us = 0;
  uint64_t stop_us = 0;
  long stop_line = 0;
  std::string stop_reason = "end_of_log";

  const auto advance_to = [&](long line_number, uint64_t target, const std::string& where) {
    const uint64_t current = estimator.estimate().sim_time_us;
    if (current == target) return;
    if (current > target) {
      ++state_time_regressions;
      Ctx ctx;
      ctx.line = line_number;
      ctx.kind = "time";
      ctx.phase = where;
      session.begin(ctx);
      session.add_time("time.regression", current, target);
      session.end("", "", nullptr, nullptr, "recorded");
      return;
    }
    ++implicit_advances;
    estimator.advanceTo(target);
    Obj event;
    event.put_int("line", line_number);
    event.put_str("kind", where);
    event.put_uint("from_us", current);
    event.put_uint("to_us", target);
    implicit_advance_events.push_back(event.str());
  };

  for (std::size_t index = 0; index < lines.size(); ++index) {
    const long line_number = static_cast<long>(index + 1);
    const json row = json::parse(lines[index]);
    const std::string kind = row.value("kind", "");
    const std::string where = "line " + std::to_string(line_number) + " " + kind;

    if (kind == "fusion" && row.value("sensor_kind", "") == "static_armor" && need_bool(row, "accepted", where)) {
      stop_reason = "accepted_static_armor";
      stop_line = line_number;
      stop_us = need_u64(row, "sim_time_us", where);
      break;
    }
    if (kind != "gyro_yaw_input" && kind != "flow_input" && kind != "height_input" && kind != "tof_input" &&
        kind != "estimate")
      continue;
    ++processed_rows;

    if (kind == "gyro_yaw_input") {
      const long long sequence = need_i64(row, "input_sequence", where);
      if (sequence != expected_sequence) {
        ++sequence_gaps;
        std::cerr << "sequence gap at " << where << ": expected " << expected_sequence << " got " << sequence << '\n';
      }
      expected_sequence = sequence + 1;
      ++gyro_calls;
      const uint64_t mapped_us = need_u64(row, "mapped_us", where);
      const uint64_t source_us = need_u64(row, "source_us", where);
      const auto pressure = pressure_by_boot_us.find(source_us);
      if (pressure == pressure_by_boot_us.end()) throw RowError(where + ": no imu_input for source_us");
      if (first_gyro) {
        estimator.reset(mapped_us);
        first_gyro = false;
        first_gyro_us = mapped_us;
      }
      const companion::ImuSample sample = build_imu(row, pressure->second, where);
      local_inputs.u64(sample.sim_time_us);
      local_inputs.u64(sample.attitude_valid ? 1 : 0);
      local_inputs.dbl(sample.roll_flu_rad);
      local_inputs.dbl(sample.pitch_flu_rad);
      local_inputs.dbl(sample.yaw_enu_rad);
      local_inputs.u64(sample.acceleration_valid ? 1 : 0);
      local_inputs.dbl(sample.acceleration_enu_mps2.x());
      local_inputs.dbl(sample.acceleration_enu_mps2.y());
      local_inputs.dbl(sample.acceleration_enu_mps2.z());
      if (sample.acceleration_yaw_dependence.has_value()) {
        local_inputs.u64(1);
        local_inputs.dbl(sample.acceleration_yaw_dependence->reference_yaw_rad);
        local_inputs.dbl(sample.acceleration_yaw_dependence->rotating_enu_mps2.x());
        local_inputs.dbl(sample.acceleration_yaw_dependence->rotating_enu_mps2.y());
        local_inputs.dbl(sample.acceleration_yaw_dependence->rotating_enu_mps2.z());
      } else {
        local_inputs.u64(0);
      }
      local_inputs.u64(sample.impulse_time_us);
      local_inputs.dbl(sample.impulse_uncertainty_mps);
      local_inputs.u64(sample.pressure_valid ? 1 : 0);
      local_inputs.dbl(sample.absolute_pressure_hpa);
      const double yaw_before = estimator.estimate().pose.yaw_rad;
      Ctx before_ctx{line_number, sequence, kind, "predict"};
      session.begin(before_ctx);
      session.add_num("yaw.map_before", yaw_before, need_num(row, "map_yaw_before_rad", where));
      session.end("", "", nullptr, nullptr, "recorded");

      estimator.predict(sample);
      const companion::FusionReport baro = estimator.fuseBaroPressure(sample);
      ++baro_evaluated;
      const double yaw_after = estimator.estimate().pose.yaw_rad;
      Ctx ctx{line_number, sequence, kind, "gyro"};
      session.begin(ctx);
      session.add_num("yaw.map_after", yaw_after, need_num(row, "map_yaw_after_rad", where));
      session.end(baro.reason, "baro_implicit", nullptr, nullptr, "recorded");

      const FlightSample flight = flight_at(flight_history, need_u64(row, "sim_time_us", where));
      if (!flight.armed && flight.landed &&
          std::fabs(estimator.estimate().pose.z_m - ground_reset.home_ground_z_m - ground_reset.body_clearance_m) <
              kGroundResetGateM) {
        estimator.resetInertialVelocityWhileLanded(sample.sim_time_us);
        Obj tick;
        tick.put_uint("sim_time_us", sample.sim_time_us);
        tick.put_int("line", line_number);
        tick.put_num("z_m", estimator.estimate().pose.z_m);
        reset_ticks.push_back(tick.str());
      }
      write_state(state_trace, line_number, sequence, kind, "after_baro", estimator.estimate(), &baro);
      ++state_records;
      continue;
    }

    if (kind == "flow_input" || kind == "height_input" || kind == "tof_input") {
      const long long sequence = need_i64(row, "input_sequence", where);
      if (sequence != expected_sequence) {
        ++sequence_gaps;
        std::cerr << "sequence gap at " << where << ": expected " << expected_sequence << " got " << sequence << '\n';
      }
      expected_sequence = sequence + 1;
      const bool tof = kind == "tof_input";
      const char* before_key = tof ? "estimate_before" : "before";
      const char* after_key = tof ? "estimate_after" : "after";
      const json& before = need(row, before_key, where);
      const json& after = need(row, after_key, where);
      advance_to(line_number, need_u64(before, "sim_time_us", where), where);
      {
        Ctx ctx{line_number, sequence, kind, "before"};
        session.begin(ctx);
        const companion::Estimate current = estimator.estimate();
        compare_state(session, current, before, where);
        session.end("", "", &current, &before, "recorded");
      }
      companion::FusionReport report;
      if (kind == "flow_input") {
        ++flow_calls;
        companion::FlowSample sample;
        sample.sim_time_us = need_u64(row, "sim_time_us", where);
        sample.vx_body_mps = need_num(row, "vx_body_mps", where);
        sample.vy_body_mps = need_num(row, "vy_body_mps", where);
        sample.quality = need_num(row, "quality", where);
        sample.variance_m2s2 = need_num(row, "variance_m2s2", where);
        local_inputs.u64(sample.sim_time_us);
        local_inputs.dbl(sample.vx_body_mps);
        local_inputs.dbl(sample.vy_body_mps);
        local_inputs.dbl(sample.quality);
        local_inputs.dbl(sample.variance_m2s2);
        report = estimator.fuseOpticalFlow(sample);
        Ctx ctx{line_number, sequence, kind, "after"};
        session.begin(ctx);
        const companion::Estimate current = estimator.estimate();
        compare_state(session, current, after, where);
        compare_report(session, report, row, where, ReportKind::Flow);
        session.end(report.reason, need_str(row, "reason", where), &current, &after, "recorded");
        write_state(state_trace, line_number, sequence, kind, "after", current, &report);
        ++state_records;
      } else if (kind == "height_input") {
        ++height_calls;
        companion::HeightAssistSample sample;
        sample.sim_time_us = need_u64(row, "sim_time_us", where);
        sample.z_world_m = need_num(row, "z_world_m", where);
        sample.source = need_str(row, "measurement_source", where);
        local_inputs.u64(sample.sim_time_us);
        local_inputs.dbl(sample.z_world_m);
        local_inputs.text(sample.source);
        session.begin(Ctx{line_number, sequence, kind, "input"});
        session.add_str("height.source", sample.source, "SIM_HEIGHT_ASSIST");
        session.end("", "", nullptr, nullptr, "recorded");
        report = estimator.fuseHeightAssist(sample);
        Ctx ctx{line_number, sequence, kind, "after"};
        session.begin(ctx);
        const companion::Estimate current = estimator.estimate();
        compare_state(session, current, after, where);
        compare_report(session, report, row, where, ReportKind::Height);
        session.end(report.reason, need_str(row, "reason", where), &current, &after, "recorded");
        write_state(state_trace, line_number, sequence, kind, "after", current, &report);
        ++state_records;
      } else {
        const bool fusion_called = need_bool(row, "fusion_called", where);
        if (!fusion_called) {
          ++tof_suppressed;
          Ctx ctx{line_number, sequence, kind, "suppressed"};
          session.begin(ctx);
          session.add_str("tof.reason", "sensor_disturbance_window", need_str(row, "reason", where));
          session.end("", need_str(row, "reason", where), nullptr, nullptr, "recorded");
          write_state(state_trace, line_number, sequence, kind, "suppressed", estimator.estimate(), nullptr);
          ++state_records;
          continue;
        }
        ++tof_calls;
        companion::TofFrame frame;
        frame.sim_time_us = need_u64(row, "sim_time_us", where);
        frame.sensor_index = static_cast<int>(need_i64(row, "sensor", where));
        const auto& distance = need_array(row, "distance_m", companion::kTofCellCount, where);
        const auto& valid = need_array(row, "valid", companion::kTofCellCount, where);
        for (int cell = 0; cell < companion::kTofCellCount; ++cell) {
          frame.distance_m[cell] = array_num(distance, static_cast<std::size_t>(cell), where);
          frame.valid[cell] = array_flag(valid, static_cast<std::size_t>(cell), where) ? 1 : 0;
        }
        const bool bounded_recovery = need_bool(row, "bounded_recovery_requested", where);
        local_inputs.u64(frame.sim_time_us);
        local_inputs.i64(frame.sensor_index);
        for (int cell = 0; cell < companion::kTofCellCount; ++cell) {
          local_inputs.dbl(frame.distance_m[cell]);
          local_inputs.u64(frame.valid[cell]);
        }
        local_inputs.u64(bounded_recovery ? 1 : 0);
        report = estimator.fuseTof(frame, bounded_recovery);
        Ctx ctx{line_number, sequence, kind, "after"};
        session.begin(ctx);
        const companion::Estimate current = estimator.estimate();
        compare_state(session, current, after, where);
        compare_report(session, report, row, where, ReportKind::Tof);
        session.end(report.reason, need_str(row, "reason", where), &current, &after, "recorded");
        write_state(state_trace, line_number, sequence, kind, "after", current, &report);
        ++state_records;
      }
      continue;
    }

    // estimate：发布槽位的 advanceTo + estimate() 快照。
    ++estimate_rows;
    const uint64_t target = need_u64(row, "sim_time_us", where);
    advance_to(line_number, target, where);
    Ctx ctx{line_number, -1, kind, "publish"};
    session.begin(ctx);
    const companion::Estimate current = estimator.estimate();
    compare_state(session, current, row, where);
    session.end("", "", &current, &row, "estimate_row");
    write_state(state_trace, line_number, -1, kind, "publish", current, nullptr);
    ++state_records;
    if (arguments.arm == "on") peers.deliver_until(current.sim_time_us);
    probe.step(line_number, current.sim_time_us, current, peers.cache, config.safe_waypoints, &waypoint_index,
               config.waypoint_radius_m);
  }

  std::cout << "replay rows " << processed_rows << " gyro " << gyro_calls << " flow " << flow_calls << " height "
            << height_calls << " tof " << tof_calls << " tof_suppressed " << tof_suppressed << " estimate "
            << estimate_rows << '\n';
  std::cout << "final state time " << estimator.estimate().sim_time_us << " stop " << stop_reason << " line " << stop_line
            << " us " << stop_us << '\n';

  {
    std::ofstream reset_file(arguments.out_dir / "reset_ticks.json", std::ios::binary);
    if (!reset_file) throw std::runtime_error("cannot write reset_ticks.json");
    reset_file << '[';
    for (std::size_t index = 0; index < reset_ticks.size(); ++index) {
      if (index) reset_file << ',';
      reset_file << reset_ticks[index];
    }
    reset_file << "]\n";
  }

  Obj summary;
  summary.put_int("vehicle", arguments.vehicle);
  summary.put_str("run_dir", arguments.run_dir.string());
  summary.put_int("log_rows", static_cast<long long>(lines.size()));
  summary.put_int("replayed_rows", processed_rows);
  summary.put_str("stop_reason", stop_reason);
  summary.put_int("stop_line", stop_line);
  summary.put_uint("stop_time_us", stop_us);
  summary.put_uint("first_gyro_us", first_gyro_us);
  summary.put_uint("final_state_time_us", estimator.estimate().sim_time_us);
  summary.put_int("gyro_calls", gyro_calls);
  summary.put_int("flow_calls", flow_calls);
  summary.put_int("height_calls", height_calls);
  summary.put_int("tof_calls", tof_calls);
  summary.put_int("tof_suppressed", tof_suppressed);
  summary.put_int("estimate_rows", estimate_rows);
  summary.put_int("baro_evaluated", baro_evaluated);
  summary.put_int("sequence_gaps", sequence_gaps);
  summary.put_int("implicit_advances", implicit_advances);
  summary.put_int("state_time_regressions", state_time_regressions);
  summary.put_int("ground_reset_ticks", static_cast<long long>(reset_ticks.size()));
  summary.put_int("static_armor_accepted_before_stop", static_armor_rows_before_stop);
  summary.put_int("imu_input_rows", imu_input_rows);
  summary.put_int("pressure_keys", static_cast<long long>(pressure_by_boot_us.size()));
  summary.put_int("comparison_records", session.records());
  summary.put_int("records_ideal", session.records_ideal());
  summary.put_int("records_over_1e-6", session.records_over_hard());
  summary.put_int("fields_over_1e-9", session.over_ideal_fields());

  {
    std::ostringstream phases;
    phases << '{';
    bool first_phase = true;
    for (const auto& entry : session.by_phase()) {
      if (!first_phase) phases << ',';
      first_phase = false;
      phases << quoted(entry.first) << ':' << entry.second;
    }
    phases << '}';
    summary.put("records_by_kind_phase", phases.str());
    std::ostringstream advances;
    advances << '[';
    for (std::size_t index = 0; index < implicit_advance_events.size(); ++index) {
      if (index) advances << ',';
      advances << implicit_advance_events[index];
    }
    advances << ']';
    summary.put("implicit_advance_events", advances.str());
  }

  {
    std::ostringstream events;
    events << '[';
    for (std::size_t index = 0; index < flight_history.size(); ++index) {
      if (index) events << ',';
      Obj event;
      event.put_uint("sim_time_us", flight_history[index].sim_time_us);
      event.put_bool("armed", flight_history[index].armed);
      event.put_bool("landed", flight_history[index].landed);
      events << event.str();
    }
    events << ']';
    summary.put("flight_events", events.str());
  }

  const auto divergence_dump = [](const Divergence& value) {
    Obj object;
    object.put_bool("seen", value.seen);
    if (!value.seen) return object.str();
    object.put_int("line", value.line);
    object.put_int("seq", value.seq);
    object.put_str("kind", value.kind);
    object.put_str("phase", value.phase);
    object.put_str("field", value.field);
    object.put_num("replay", value.replay);
    object.put_num("logged", value.logged);
    object.put_num("diff", value.diff);
    object.put_str("note", value.note);
    return object.str();
  };
  summary.put("first_any_difference", divergence_dump(session.first_any()));
  summary.put("first_over_1e-6", divergence_dump(session.first_hard()));
  summary.put("first_sustained_over_1e-6", divergence_dump(session.first_sustained()));
  summary.put("first_decision_mismatch", divergence_dump(session.first_decision()));
  summary.put("first_time_mismatch", divergence_dump(session.first_time()));

  std::ostringstream mismatches;
  mismatches << '{';
  bool first_entry = true;
  for (const auto& entry : session.exact()) {
    if (!entry.second.second) continue;
    if (!first_entry) mismatches << ',';
    first_entry = false;
    mismatches << quoted(entry.first) << ":{\"checks\":" << entry.second.first << ",\"mismatches\":" << entry.second.second
               << '}';
  }
  mismatches << '}';
  summary.put("exact_field_mismatches", mismatches.str());

  std::ostringstream field_stats;
  field_stats << '[';
  bool first_stat = true;
  for (const auto& entry : session.stats()) {
    if (!first_stat) field_stats << ',';
    first_stat = false;
    Obj stat;
    stat.put_str("field", entry.first);
    stat.put_int("n", static_cast<long long>(entry.second.values.size()));
    stat.put_num("max", entry.second.max());
    stat.put_num("p95", entry.second.quantile(0.95));
    stat.put_num("median", entry.second.median());
    field_stats << stat.str();
  }
  field_stats << ']';
  summary.put("field_stats", field_stats.str());

  summary.put_bool("detail_truncated", session.detail_truncated());
  summary.put_int("detail_records", session.detail_written());
  summary.put_str("layer", "A_peer_communication_on_off_localizer_invariance");
  summary.put_str("arm", arguments.arm);
  summary.put_str("peer_delivery", (arguments.peer_delay_us == 0 && arguments.peer_drop_every == 0)
                                       ? "ideal_replay_zero_latency_no_loss"
                                       : "synthetic_link_delay_drop");
  summary.put_uint("peer_delay_us", arguments.peer_delay_us);
  summary.put_int("peer_drop_every", arguments.peer_drop_every);
  summary.put_int("peer_messages_loaded", peer_loaded);
  summary.put_int("peer_files", peer_load.files);
  summary.put_int("peer_rows_scanned", peer_load.rows_scanned);
  summary.put_int("peer_canonical_mismatch", peer_load.canonical_mismatch);
  summary.put_int("peer_canonical_byte_equal", peer_load.canonical_byte_equal);
  summary.put_int("peer_canonical_json_equal", peer_load.canonical_json_equal);
  summary.put_int("peer_canonical_value_mismatch", peer_load.canonical_value_mismatch);
  summary.put_str("peer_canonical_note", peer_load.first_canonical_note);
  summary.put_str("peer_source_files", peer_load.files_json);
  summary.put_int("peer_considered", peers.considered);
  summary.put_int("peer_delivered", peers.delivered);
  summary.put_int("peer_dropped", peers.dropped);
  summary.put_int("peer_parse_ok", peers.parse_ok);
  summary.put_int("peer_parse_fail", peers.parse_fail);
  summary.put_int("peer_cache_final", static_cast<long long>(peers.cache.size()));
  summary.put_str("peer_checksum_fnv1a64", peers.checksum.hex());
  summary.put_str("local_input_checksum_fnv1a64", local_inputs.hex());
  summary.put_int("state_trace_records", state_records);
  summary.put_int("control_slots", probe.slots);
  summary.put_int("control_fresh_peer_slots", probe.fresh_peer_slots);
  summary.put_int("control_stale_entries", probe.stale_entries);
  summary.put_int("control_avoidance_slots", probe.avoidance_slots);
  summary.put_int("control_nonzero_velocity_slots", probe.nonzero_slots);
  summary.put_uint("control_max_fresh_peer_age_us", probe.max_fresh_age_us);
  if (probe.have_nearest)
    summary.put_num("control_nearest_peer_m", probe.nearest_m);
  else
    summary.put("control_nearest_peer_m", "null");

  if (arguments.arm == "on") {
    std::ofstream peer_source(arguments.out_dir / "peer_source.json", std::ios::binary);
    if (!peer_source) throw std::runtime_error("cannot write peer_source.json");
    Obj source;
    source.put_str("run_dir", arguments.run_dir.string());
    source.put_int("self_vehicle", arguments.vehicle);
    source.put_int("messages", peer_loaded);
    source.put_int("canonical_mismatch", peer_load.canonical_mismatch);
    source.put_int("canonical_byte_equal", peer_load.canonical_byte_equal);
    source.put_int("canonical_json_equal", peer_load.canonical_json_equal);
    source.put_int("canonical_value_mismatch", peer_load.canonical_value_mismatch);
    source.put_str("canonical_note", peer_load.first_canonical_note);
    source.put("files", peer_load.files_json);
    peer_source << source.str() << '\n';
  }

  {
    std::ofstream summary_file(arguments.out_dir / "summary.json", std::ios::binary);
    if (!summary_file) throw std::runtime_error("cannot write summary.json");
    summary_file << summary.str() << '\n';
  }

  std::cout << "comparison records " << session.records() << " ideal " << session.records_ideal() << " over_1e-6 "
            << session.records_over_hard() << " fields_over_1e-9 " << session.over_ideal_fields() << '\n';
  if (session.saw_first_any())
    std::cout << "first difference " << session.first_any().field << " at line " << session.first_any().line << " diff "
              << session.first_any().diff << '\n';
  if (session.saw_first_hard())
    std::cout << "first >1e-6 " << session.first_hard().field << " at line " << session.first_hard().line << " diff "
              << session.first_hard().diff << '\n';
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    return run(parse_arguments(argc, argv));
  } catch (const std::exception& error) {
    std::cerr << "replay failed: " << error.what() << '\n';
    return 2;
  }
}
