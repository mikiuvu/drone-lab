/**
 * @file npu_vision.cpp
 * @brief NPU 装甲视觉配置解析/校验与单帧 PnP、显式外参世界投影的实现。
 */
#include "companion/npu_vision.hpp"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

namespace companion {
namespace {

constexpr int kArmorClassCountValue = drone_sim::research::kArmorClassCount;
// 对象点平面容差，与 solveRmArmorCorners 的平面门限一致，单位 m。
constexpr double kObjectPlaneToleranceM = 1e-9;
// 正交与行列式容差，按 3×3 旋转矩阵的数值量级选取。
constexpr double kRotationTolerance = 1e-6;

std::string FieldError(const char* field, const char* requirement) {
  return std::string("companion.vision.npu.") + field + " " + requirement;
}

double RequireNumber(const nlohmann::json& node, const char* field) {
  if (!node.contains(field) || !node.at(field).is_number())
    throw std::invalid_argument(FieldError(field, "must be a number"));
  const double value = node.at(field).get<double>();
  if (!std::isfinite(value)) throw std::invalid_argument(FieldError(field, "must be finite"));
  return value;
}

int RequireInteger(const nlohmann::json& node, const char* field) {
  if (!node.contains(field) || !node.at(field).is_number_integer())
    throw std::invalid_argument(FieldError(field, "must be an integer"));
  const auto& value = node.at(field);
  int64_t converted = 0;
  if (value.is_number_unsigned()) {
    // 无符号 JSON 整数按 uint64 读回后再判范围，避免先截断成 int 再比较。
    const auto raw = value.get<uint64_t>();
    if (raw > static_cast<uint64_t>(std::numeric_limits<int>::max()))
      throw std::invalid_argument(FieldError(field, "must fit a 32-bit signed integer"));
    converted = static_cast<int64_t>(raw);
  } else {
    converted = value.get<int64_t>();
  }
  if (converted < std::numeric_limits<int>::min() ||
      converted > std::numeric_limits<int>::max())
    throw std::invalid_argument(FieldError(field, "must fit a 32-bit signed integer"));
  return static_cast<int>(converted);
}

std::string RequireString(const nlohmann::json& node, const char* field) {
  if (!node.contains(field) || !node.at(field).is_string())
    throw std::invalid_argument(FieldError(field, "must be a string"));
  return node.at(field).get<std::string>();
}

const nlohmann::json& RequireArray(const nlohmann::json& node, const char* field,
                                   std::size_t length) {
  if (!node.contains(field) || !node.at(field).is_array())
    throw std::invalid_argument(FieldError(field, "must be an array"));
  const auto& array = node.at(field);
  if (array.size() != length)
    throw std::invalid_argument(FieldError(field, "must have the documented number of elements"));
  return array;
}

std::array<double, 5> RequireDistortion(const nlohmann::json& node, const char* field) {
  const auto& array = RequireArray(node, field, 5);
  std::array<double, 5> values{};
  for (std::size_t index = 0; index < values.size(); ++index) {
    if (!array.at(index).is_number())
      throw std::invalid_argument(FieldError(field, "elements must be numbers"));
    values[index] = array.at(index).get<double>();
  }
  return values;
}

std::array<Eigen::Vector3d, 4> RequireObjectPoints(const nlohmann::json& node, const char* field) {
  const auto& array = RequireArray(node, field, 4);
  std::array<Eigen::Vector3d, 4> points{};
  for (std::size_t index = 0; index < points.size(); ++index) {
    const auto& entry = array.at(index);
    if (!entry.is_array() || entry.size() != 3)
      throw std::invalid_argument(FieldError(field, "entries must be three-element arrays"));
    for (std::size_t axis = 0; axis < 3; ++axis) {
      if (!entry.at(axis).is_number())
        throw std::invalid_argument(FieldError(field, "coordinates must be numbers"));
      points[index](static_cast<Eigen::Index>(axis)) = entry.at(axis).get<double>();
    }
  }
  return points;
}

Eigen::Matrix3d RequireRotation(const nlohmann::json& node, const char* field) {
  const auto& array = RequireArray(node, field, 3);
  Eigen::Matrix3d matrix = Eigen::Matrix3d::Zero();
  for (std::size_t row = 0; row < 3; ++row) {
    const auto& entry = array.at(row);
    if (!entry.is_array() || entry.size() != 3)
      throw std::invalid_argument(FieldError(field, "rows must be three-element arrays"));
    for (std::size_t col = 0; col < 3; ++col) {
      if (!entry.at(col).is_number())
        throw std::invalid_argument(FieldError(field, "entries must be numbers"));
      matrix(static_cast<Eigen::Index>(row), static_cast<Eigen::Index>(col)) =
          entry.at(col).get<double>();
    }
  }
  return matrix;
}

Eigen::Vector3d RequireVector(const nlohmann::json& node, const char* field) {
  const auto& array = RequireArray(node, field, 3);
  Eigen::Vector3d vector = Eigen::Vector3d::Zero();
  for (std::size_t axis = 0; axis < 3; ++axis) {
    if (!array.at(axis).is_number())
      throw std::invalid_argument(FieldError(field, "coordinates must be numbers"));
    vector(static_cast<Eigen::Index>(axis)) = array.at(axis).get<double>();
  }
  return vector;
}

// 四点按给定顺序构成凸、非退化、非自交的简单四边形；容差取坐标尺度平方的 1e-9。
bool ConvexQuadrilateral(const std::array<Eigen::Vector2d, 4>& points) {
  double scale = 0.0;
  for (int index = 0; index < 4; ++index)
    scale = std::max(scale, (points[(index + 1) % 4] - points[index]).norm());
  const double tolerance = 1e-9 * scale * scale;
  bool positive = false;
  for (int index = 0; index < 4; ++index) {
    const Eigen::Vector2d first = points[(index + 1) % 4] - points[index];
    const Eigen::Vector2d second = points[(index + 2) % 4] - points[(index + 1) % 4];
    const double turn = first.x() * second.y() - first.y() * second.x();
    if (!std::isfinite(turn) || std::abs(turn) <= tolerance) return false;
    if (index == 0) {
      positive = turn > 0.0;
    } else if ((turn > 0.0) != positive) {
      return false;
    }
  }
  return true;
}

// 对象点有限、位于 z=0 平面且构成凸非退化四边形；默认全零几何在此被拒绝。
bool ValidObjectPoints(const std::array<Eigen::Vector3d, 4>& points) {
  std::array<Eigen::Vector2d, 4> planar;
  for (std::size_t index = 0; index < 4; ++index) {
    if (!points[index].allFinite() || std::abs(points[index].z()) > kObjectPlaneToleranceM)
      return false;
    planar[index] = points[index].head<2>();
  }
  return ConvexQuadrilateral(planar);
}

bool ValidThreshold(float value) {
  return std::isfinite(value) && value >= 0.0f && value <= 1.0f;
}

bool FinitePose(const Pose3& pose) {
  for (double value : {pose.x_m, pose.y_m, pose.z_m, pose.roll_rad, pose.pitch_rad, pose.yaw_rad})
    if (!std::isfinite(value)) return false;
  return true;
}

}  // namespace

void validateNpuVisionConfig(const NpuVisionConfig& config) {
  if (config.model_path.empty())
    throw std::invalid_argument("companion.vision.npu.model_path must be non-empty");
  if (config.library_path.empty())
    throw std::invalid_argument("companion.vision.npu.library_path must be non-empty");
  if (config.width <= 0 || config.height <= 0)
    throw std::invalid_argument("companion.vision.npu width/height must be positive");
  if (!std::isfinite(config.fx_px) || !std::isfinite(config.fy_px) ||
      !std::isfinite(config.cx_px) || !std::isfinite(config.cy_px))
    throw std::invalid_argument("companion.vision.npu intrinsics must be finite");
  if (!(config.fx_px > 0.0) || !(config.fy_px > 0.0))
    throw std::invalid_argument("companion.vision.npu focal lengths must be positive");
  for (double coefficient : config.distortion)
    if (!std::isfinite(coefficient))
      throw std::invalid_argument("companion.vision.npu.distortion must be finite");
  if (!ValidObjectPoints(config.small_object_points_m))
    throw std::invalid_argument(
        "companion.vision.npu.small_object_points_m must be finite planar convex object points");
  if (!ValidObjectPoints(config.large_object_points_m))
    throw std::invalid_argument(
        "companion.vision.npu.large_object_points_m must be finite planar convex object points");
  if (config.object_points_definition.empty())
    throw std::invalid_argument(
        "companion.vision.npu.object_points_definition must describe the physical reference point");
  const Eigen::Matrix3d& rotation = config.camera_to_body_rotation;
  if (!rotation.allFinite())
    throw std::invalid_argument("companion.vision.npu.camera_to_body_rotation must be finite");
  // 先确认残差有限：有限但量级过大的矩阵乘法会溢出成 inf/NaN，不能让它绕过正交性检查。
  const double orthogonality =
      (rotation.transpose() * rotation - Eigen::Matrix3d::Identity()).cwiseAbs().maxCoeff();
  if (!std::isfinite(orthogonality) || orthogonality > kRotationTolerance)
    throw std::invalid_argument("companion.vision.npu.camera_to_body_rotation must be orthogonal");
  const double determinant = rotation.determinant();
  if (!std::isfinite(determinant) || std::abs(determinant - 1.0) > kRotationTolerance)
    throw std::invalid_argument(
        "companion.vision.npu.camera_to_body_rotation determinant must be +1");
  if (!config.camera_to_body_translation_m.allFinite())
    throw std::invalid_argument(
        "companion.vision.npu.camera_to_body_translation_m must be finite");
  if (!std::isfinite(config.position_variance_m2) || !(config.position_variance_m2 > 0.0))
    throw std::invalid_argument(
        "companion.vision.npu.position_variance_m2 must be finite and positive");
  if (!ValidThreshold(config.decode.score_threshold) || !ValidThreshold(config.decode.nms_threshold))
    throw std::invalid_argument("companion.vision.npu score/nms thresholds must be finite in [0,1]");
  // 解码布局与张量长度是模型契约：程序化构造的配置也要在加载前拒绝错误取值。
  if (config.decode.features != drone_sim::research::kArmorFeatureCount)
    throw std::invalid_argument("companion.vision.npu.decode.features must be 21");
  if (config.decode.candidates != drone_sim::research::kArmorCandidateCount)
    throw std::invalid_argument("companion.vision.npu.decode.candidates must be 6300");
  const auto tensor_elements = static_cast<std::size_t>(drone_sim::research::kArmorFeatureCount) *
                               static_cast<std::size_t>(drone_sim::research::kArmorCandidateCount);
  if (config.decode.tensor_length != 0 && config.decode.tensor_length != tensor_elements)
    throw std::invalid_argument(
        "companion.vision.npu.decode.tensor_length must be 0 or features * candidates");
  const int color = static_cast<int>(config.decode.my_color);
  if (color != 0 && color != 1 && color != 2)
    throw std::invalid_argument(
        "companion.vision.npu.my_color must be given explicitly: 0 (own red), 1 (own blue) "
        "or 2 (keep both, for replay only)");
  for (int class_id : config.allowed_class_ids)
    if (class_id < 0 || class_id >= kArmorClassCountValue)
      throw std::invalid_argument("companion.vision.npu.allowed_class_ids contains an unknown class");
  if (config.anchor_class_id < -1 || config.anchor_class_id >= kArmorClassCountValue)
    throw std::invalid_argument("companion.vision.npu.anchor_class_id is not a known class");
  if (config.anchor_class_id >= 0 && !config.allowed_class_ids.empty() &&
      std::find(config.allowed_class_ids.begin(), config.allowed_class_ids.end(),
                config.anchor_class_id) == config.allowed_class_ids.end())
    throw std::invalid_argument(
        "companion.vision.npu.anchor_class_id must be listed in allowed_class_ids");
  if (config.pipeline_slots != 1 && config.pipeline_slots != 2)
    throw std::invalid_argument("companion.vision.npu.pipeline_slots must be 1 or 2");
  if (config.defer_decode_until_next_forward && config.pipeline_slots != 2)
    throw std::invalid_argument(
        "companion.vision.npu.defer_decode_until_next_forward requires pipeline_slots=2");
}

NpuVisionConfig parseNpuVisionConfig(const nlohmann::json& node) {
  if (!node.is_object())
    throw std::invalid_argument("companion.vision.npu must be an object");
  NpuVisionConfig config;
  config.model_path = RequireString(node, "model_path");
  if (node.contains("library_path")) config.library_path = RequireString(node, "library_path");
  config.width = RequireInteger(node, "width");
  config.height = RequireInteger(node, "height");
  config.fx_px = RequireNumber(node, "fx_px");
  config.fy_px = RequireNumber(node, "fy_px");
  config.cx_px = RequireNumber(node, "cx_px");
  config.cy_px = RequireNumber(node, "cy_px");
  config.distortion = RequireDistortion(node, "distortion");
  config.small_object_points_m = RequireObjectPoints(node, "small_object_points_m");
  config.large_object_points_m = RequireObjectPoints(node, "large_object_points_m");
  config.object_points_definition = RequireString(node, "object_points_definition");
  config.camera_to_body_rotation = RequireRotation(node, "camera_to_body_rotation");
  config.camera_to_body_translation_m = RequireVector(node, "camera_to_body_translation_m");
  config.position_variance_m2 = RequireNumber(node, "position_variance_m2");
  if (node.contains("allowed_class_ids")) {
    const auto& array = node.at("allowed_class_ids");
    if (!array.is_array())
      throw std::invalid_argument(FieldError("allowed_class_ids", "must be an array"));
    for (const auto& entry : array) {
      if (!entry.is_number_integer())
        throw std::invalid_argument(FieldError("allowed_class_ids", "entries must be integers"));
      config.allowed_class_ids.push_back(entry.get<int>());
    }
  }
  if (node.contains("anchor_class_id"))
    config.anchor_class_id = RequireInteger(node, "anchor_class_id");
  if (node.contains("pipeline_slots"))
    config.pipeline_slots = RequireInteger(node, "pipeline_slots");
  if (node.contains("defer_decode_until_next_forward")) {
    const auto& value = node.at("defer_decode_until_next_forward");
    if (!value.is_boolean())
      throw std::invalid_argument(
          FieldError("defer_decode_until_next_forward", "must be a boolean"));
    config.defer_decode_until_next_forward = value.get<bool>();
  }
  if (node.contains("score_threshold"))
    config.decode.score_threshold = static_cast<float>(RequireNumber(node, "score_threshold"));
  if (node.contains("nms_threshold"))
    config.decode.nms_threshold = static_cast<float>(RequireNumber(node, "nms_threshold"));
  // 己方颜色必须显式配置，缺字段不沿用离线演示默认的 both。
  config.decode.my_color =
      static_cast<drone_sim::research::ArmorSelfColor>(RequireInteger(node, "my_color"));
  validateNpuVisionConfig(config);
  return config;
}

NpuArmorPose selectNpuArmorPose(
    const std::vector<drone_sim::research::ArmorDetection>& detections,
    const NpuVisionConfig& config) {
  std::vector<const drone_sim::research::ArmorDetection*> ordered;
  ordered.reserve(detections.size());
  for (const auto& detection : detections) ordered.push_back(&detection);
  std::stable_sort(ordered.begin(), ordered.end(),
                   [](const auto* lhs, const auto* rhs) { return lhs->score > rhs->score; });
  NpuArmorPose result;
  for (const auto* detection : ordered) {
    if (!config.allowed_class_ids.empty() &&
        std::find(config.allowed_class_ids.begin(), config.allowed_class_ids.end(),
                  detection->class_id) == config.allowed_class_ids.end())
      continue;
    const auto& object_points =
        detection->size == 1 ? config.large_object_points_m : config.small_object_points_m;
    const auto corners = drone_sim::research::armorPlateCornersInProjectOrder(*detection);
    std::array<Eigen::Vector2d, 4> pixels;
    for (int index = 0; index < 4; ++index)
      pixels[index] = Eigen::Vector2d(corners[index].x, corners[index].y);
    RmCornerPnpConfig pnp_config;
    pnp_config.camera.fx_px = config.fx_px;
    pnp_config.camera.fy_px = config.fy_px;
    pnp_config.camera.cx_px = config.cx_px;
    pnp_config.camera.cy_px = config.cy_px;
    pnp_config.object_points_m = object_points;
    pnp_config.distortion = config.distortion;
    const auto pnp = solveRmArmorCorners(pixels, pnp_config);
    if (!pnp.valid) continue;
    result.pnp_valid = true;
    result.selected_class_id = detection->class_id;
    result.selected_color_id = detection->color_id;
    result.selected_size = detection->size;
    result.selected_score = detection->score;
    result.pnp = pnp;
    result.position_body_m = config.camera_to_body_rotation * pnp.position_camera_m +
                             config.camera_to_body_translation_m;
    return result;
  }
  return result;
}

std::optional<WorldPointProjection> npuArmorWorldProjection(
    const Eigen::Vector3d& position_camera_m, const NpuVisionConfig& config, const Pose3& pose) {
  if (!position_camera_m.allFinite() || !config.camera_to_body_rotation.allFinite() ||
      !config.camera_to_body_translation_m.allFinite() || !FinitePose(pose))
    return std::nullopt;
  const Eigen::Vector3d body = config.camera_to_body_rotation * position_camera_m +
                               config.camera_to_body_translation_m;
  const Eigen::Matrix3d rotation =
      (Eigen::AngleAxisd(pose.yaw_rad, Eigen::Vector3d::UnitZ()) *
       Eigen::AngleAxisd(pose.pitch_rad, Eigen::Vector3d::UnitY()) *
       Eigen::AngleAxisd(pose.roll_rad, Eigen::Vector3d::UnitX())).toRotationMatrix();
  const Eigen::Vector3d displacement = rotation * body;
  WorldPointProjection result;
  result.position = Eigen::Vector3d(pose.x_m, pose.y_m, pose.z_m) + displacement;
  result.pose_jacobian.leftCols<3>().setIdentity();
  result.pose_jacobian.col(3) = Eigen::Vector3d::UnitZ().cross(displacement);
  if (!result.position.allFinite() || !result.pose_jacobian.allFinite()) return std::nullopt;
  return result;
}

ArmorObservation npuArmorControlObservation(const Eigen::Vector3d& world_target_m,
                                            const Eigen::Vector3d& current_position_m,
                                            double yaw_rad, double confidence) {
  ArmorObservation observation;
  if (!world_target_m.allFinite() || !current_position_m.allFinite() || !std::isfinite(yaw_rad))
    return observation;
  // 世界位移只绕航向旋转到水平机体系；横滚/俯仰不进入该变换，因此竖向误差只反映世界高度差。
  const Eigen::Vector3d delta = world_target_m - current_position_m;
  const double forward = std::cos(yaw_rad) * delta.x() + std::sin(yaw_rad) * delta.y();
  const double left = -std::sin(yaw_rad) * delta.x() + std::cos(yaw_rad) * delta.y();
  if (!(forward > 0.0)) return observation;
  observation.valid = true;
  observation.angular_error_rad = std::atan2(left, forward);
  observation.vertical_error_rad = std::atan2(delta.z(), forward);
  observation.range_m = forward;
  observation.range_valid = true;
  observation.confidence = confidence;
  return observation;
}

}  // namespace companion
