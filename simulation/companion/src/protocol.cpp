/**
 * @file protocol.cpp
 * @brief schema=1 JSON 数据报的字段校验、解码与序列化。
 */
#include "companion/protocol.hpp"

#include <cmath>

#include <nlohmann/json.hpp>

namespace companion {
namespace {

using json = nlohmann::json;

bool schema1(const json& value) {
  return value.is_object() && value.value("schema", 0) == 1;
}

bool finiteNumber(const json& value, const char* key) {
  return value.contains(key) && value[key].is_number() &&
         std::isfinite(value[key].get<double>());
}

bool finiteArray64(const json& value, const char* key) {
  if (!value.contains(key) || !value[key].is_array() || value[key].size() != kTofCellCount) {
    return false;
  }
  for (const json& element : value[key]) {
    if (!element.is_number() || !std::isfinite(element.get<double>())) return false;
  }
  return true;
}

}  // namespace

std::optional<TofFrame> parseTofDatagram(const std::string& payload, int expected_vehicle) {
  try {
    const json value = json::parse(payload);
    if (!schema1(value) || value.value("kind", "") != "tof" ||
        value.value("vehicle", -1) != expected_vehicle ||
        !finiteNumber(value, "sim_time_us") || value.value("sensor", -1) < 0 ||
        !finiteArray64(value, "distance_m")) {
      return std::nullopt;
    }
    // 数组必须为 64 个有限深度；未提供 valid 时默认全有效，量程和时效由融合器检查。
    TofFrame result;
    result.sim_time_us = value["sim_time_us"].get<uint64_t>();
    result.sensor_index = value["sensor"].get<int>();
    for (int i = 0; i < kTofCellCount; ++i) {
      result.distance_m[i] = value["distance_m"][i].get<double>();
      result.valid[i] = 1;
    }
    if (value.contains("valid")) {
      if (!value["valid"].is_array() || value["valid"].size() != kTofCellCount) {
        return std::nullopt;
      }
      for (int i = 0; i < kTofCellCount; ++i) {
        result.valid[i] = value["valid"][i].get<bool>() ? 1 : 0;
      }
    }
    return result;
  } catch (...) {
    return std::nullopt;
  }
}

std::optional<FlowSample> parseOpticalFlowDatagram(const std::string& payload,
                                                   int expected_vehicle) {
  try {
    const json value = json::parse(payload);
    if (!schema1(value) || value.value("kind", "") != "optical_flow" ||
        value.value("vehicle", -1) != expected_vehicle ||
        !finiteNumber(value, "sim_time_us") || !finiteNumber(value, "vx_body_mps") ||
        !finiteNumber(value, "vy_body_mps") || !finiteNumber(value, "quality") ||
        !finiteNumber(value, "variance_m2s2") ||
        !value["sim_time_us"].is_number_unsigned() || value["sim_time_us"]==0) return std::nullopt;
    FlowSample result{value["sim_time_us"].get<uint64_t>(), value["vx_body_mps"].get<double>(),
                      value["vy_body_mps"].get<double>(), value["quality"].get<double>(),
                      value["variance_m2s2"].get<double>()};
    if (result.quality < 0.0 || result.quality > 1.0 || result.variance_m2s2 <= 0.0) return std::nullopt;
    return result;
  } catch (...) { return std::nullopt; }
}

std::optional<HeightAssistSample> parseHeightAssistDatagram(
    const std::string& payload, int expected_vehicle) {
  try {
    const json value = json::parse(payload);
    if (!schema1(value) || value.value("kind", "") != "height_assist" ||
        value.value("vehicle", -1) != expected_vehicle ||
        value.value("source", "") != "SIM_HEIGHT_ASSIST" ||
        !finiteNumber(value, "sim_time_us") || !finiteNumber(value, "z_world_m")) {
      return std::nullopt;
    }
    return HeightAssistSample{value["sim_time_us"].get<uint64_t>(),
                              value["z_world_m"].get<double>(),
                              "SIM_HEIGHT_ASSIST"};
  } catch (...) {
    return std::nullopt;
  }
}

std::optional<PeerEstimate> parsePeerEstimateDatagram(const std::string& payload,
                                                      int expected_vehicle) {
  try {
    const json value = json::parse(payload);
    if (!schema1(value) || value.value("kind", "") != "estimate" ||
        value.value("source", "") != "ESTIMATE" ||
        value.value("vehicle", -1) == expected_vehicle ||
        !finiteNumber(value, "sim_time_us") || !finiteNumber(value, "x_m") ||
        !finiteNumber(value, "y_m") || !finiteNumber(value, "z_m") ||
        !finiteNumber(value, "yaw_rad")) {
      return std::nullopt;
    }
    PeerEstimate result;
    result.sim_time_us = value["sim_time_us"].get<uint64_t>();
    result.vehicle_id = value["vehicle"].get<int>();
    result.pose.x_m = value["x_m"].get<double>();
    result.pose.y_m = value["y_m"].get<double>();
    result.pose.z_m = value["z_m"].get<double>();
    result.pose.yaw_rad = value["yaw_rad"].get<double>();
    result.source = "ESTIMATE";
    return result;
  } catch (...) {
    return std::nullopt;
  }
}

std::optional<std::vector<PeriodicSample>> parsePeriodicSamplesDatagram(
    const std::string& payload, int expected_vehicle) {
  try {
    const json value = json::parse(payload);
    // 上限按 1 Hz 广播 60 s 窗口的 50 Hz 采样留足余量，同时挡住畸形报文。
    constexpr std::size_t kMaxSamples = 512;
    if (!schema1(value) || value.value("kind", "") != "periodic_samples" ||
        value.value("source", "") != "ESTIMATE" ||
        !value.contains("vehicle") || !value["vehicle"].is_number_integer() ||
        value["vehicle"]<0 || value["vehicle"]>255 ||
        value.value("vehicle", -1) == expected_vehicle ||
        !value.contains("stamp_us") || !value["stamp_us"].is_array() ||
        !value.contains("y_m") || !value["y_m"].is_array() ||
        value["stamp_us"].size() != value["y_m"].size() ||
        value["stamp_us"].empty() || value["stamp_us"].size() > kMaxSamples) {
      return std::nullopt;
    }
    std::vector<PeriodicSample> result;
    result.reserve(value["stamp_us"].size());
    uint64_t previous = 0;
    for (std::size_t i = 0; i < value["stamp_us"].size(); ++i) {
      const json& stamp = value["stamp_us"][i];
      const json& y = value["y_m"][i];
      if (!stamp.is_number_unsigned() || !y.is_number() ||
          !std::isfinite(y.get<double>())) {
        return std::nullopt;
      }
      const uint64_t time = stamp.get<uint64_t>();
      // 样本必须严格升序：merge 是线性归并，无序输入会打乱时间轴。
      if (!time || time <= previous) return std::nullopt;
      previous = time;
      result.push_back(PeriodicSample{time, y.get<double>(),value["vehicle"].get<int>()});
    }
    return result;
  } catch (const std::exception&) {
    return std::nullopt;
  }
}

std::string serializePeriodicSamplesDatagram(const std::vector<PeriodicSample>& samples,
                                             int vehicle) {
  json stamps = json::array();
  json values = json::array();
  for (const auto& sample : samples) {
    stamps.push_back(sample.stamp);
    values.push_back(sample.y);
  }
  return json{{"schema", 1},
              {"kind", "periodic_samples"},
              {"source", "ESTIMATE"},
              {"vehicle", vehicle},
              {"count", samples.size()},
              {"stamp_us", stamps},
              {"y_m", values}}
      .dump();
}

std::string serializeEstimateDatagram(const Estimate& estimate) {
  json value = {
      {"schema", 1},
      {"kind", "estimate"},
      {"vehicle", estimate.vehicle_id},
      {"sim_time_us", estimate.sim_time_us},
      {"source", "ESTIMATE"},
      {"x_m", estimate.pose.x_m},
      {"y_m", estimate.pose.y_m},
      {"z_m", estimate.pose.z_m},
      {"yaw_rad", estimate.pose.yaw_rad},
      {"vx_mps", estimate.velocity_enu_mps.x()},
      {"vy_mps", estimate.velocity_enu_mps.y()},
      {"vz_mps", estimate.velocity_enu_mps.z()},
      {"height_assisted", estimate.height_assisted},
      {"vz_derived_from_height", estimate.vz_derived_from_height},
      {"z_valid", estimate.z_valid},
      {"xy_valid", estimate.xy_valid},
      {"xy_structural_valid", estimate.xy_structural_valid},
      {"spawn_prior_valid", estimate.spawn_prior_valid},
      {"degenerate_geometry", estimate.degenerate_geometry},
      {"flow_valid", estimate.flow_valid},
      {"position_confidence", estimate.position_confidence},
      {"xy_uncertainty_m", estimate.xy_uncertainty_m},
      {"localization_mode", estimate.localization_mode},
      {"pose_covariance", json::array()},
  };
  // 仅发送 [x,y,z] 的位置协方差；yaw 与速度协方差留在本机七维滤波器内。
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      value["pose_covariance"].push_back(estimate.covariance(row, col));
    }
  }
  return value.dump();
}

std::string serializeControlDatagram(const ControlIntention& intention) {
  json value = {
      {"schema", 1},
      {"kind", "control_intention"},
      {"sim_time_us", intention.sim_time_us},
      {"source", "ESTIMATE"},
      {"mode", intention.mode},
      {"vx_flu_mps", intention.velocity_flu_mps.x()},
      {"vy_flu_mps", intention.velocity_flu_mps.y()},
      {"vz_flu_mps", intention.velocity_flu_mps.z()},
      {"yaw_rate_ref_rad_s", intention.yaw_rate_ref_rad_s},
      {"target_yaw_error_rad", intention.target_yaw_error_rad},
      {"target_range_m", intention.target_range_m},
      {"target_valid", intention.target_valid},
      {"avoidance_active", intention.avoidance_active},
      {"safe_to_arm", intention.safe_to_arm},
      {"waypoint_valid", intention.waypoint_valid},
      {"waypoint_index", intention.waypoint_index},
  };
  return value.dump();
}

}  // namespace companion
