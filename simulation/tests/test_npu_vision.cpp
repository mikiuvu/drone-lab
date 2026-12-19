/**
 * @file test_npu_vision.cpp
 * @brief NPU 装甲视觉的合成管线测试：OpenCV projectPoints 生成关键点，经伪运行库张量文件、
 *        解码、项目点序映射、真实 OpenCV PnP 与显式外参得到世界观测，并检查配置校验、后端选择
 *        与异常路径。
 * @note 像素与张量全部为合成标定数据；伪运行库在主机 dlopen 加载，不是板端 NPU 或真实相机测量，
 *       也不构成精度结论。
 */
#include "companion/vision_worker.hpp"
#include "companion/estimator.hpp"

#include <opencv2/calib3d.hpp>

#include <Eigen/Geometry>
#include <Eigen/Eigenvalues>

#include <array>
#include <cerrno>
#include <cassert>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <sys/stat.h>
#include <fcntl.h>
#include <thread>
#include <unistd.h>
#include <vector>

using namespace companion;
namespace research = drone_sim::research;

namespace {

constexpr int kWidth = 640, kHeight = 480;
constexpr double kFx = 520.0, kFy = 515.0, kCx = 319.5, kCy = 239.5;
// 合成非零畸变 (k1,k2,p1,p2,k3)。
const std::array<double, 5> kDistortion{-0.275, 0.115, 0.0013, -0.0008, -0.021};
constexpr double kPositionVariance = 2.5e-3;

// 板参考点在相机系（右、下、前）的真实位置 m；姿态为非对称 roll/pitch/yaw。
const Eigen::Vector3d kBoardCameraM{0.031, -0.024, 0.76};
constexpr double kBoardRollRad = 8.0 * CV_PI / 180.0;
constexpr double kBoardPitchRad = -12.0 * CV_PI / 180.0;
constexpr double kBoardYawRad = 17.0 * CV_PI / 180.0;
const Pose3 kDronePose{10.6, -2.4, 1.44, 0.2, -0.15, 0.4};

// 对象点项目点序：左下、左上、右上、右下，z=0；对象系 x 向右、y 向下，单位 m。
const std::array<Eigen::Vector3d, 4> kSmallPlate{
    Eigen::Vector3d(-0.075, 0.055, 0.0), Eigen::Vector3d(-0.090, -0.055, 0.0),
    Eigen::Vector3d(0.090, -0.055, 0.0), Eigen::Vector3d(0.075, 0.055, 0.0)};
const std::array<Eigen::Vector3d, 4> kLargePlate{
    Eigen::Vector3d(-0.1125, 0.055, 0.0), Eigen::Vector3d(-0.135, -0.055, 0.0),
    Eigen::Vector3d(0.135, -0.055, 0.0), Eigen::Vector3d(0.1125, 0.055, 0.0)};
// fixture 投影自检：左下/右下落在图像下方，左侧像素 x 小于右侧。
void CheckFixtureGeometry(const std::array<Eigen::Vector2d, 4>& pixels) {
  assert(pixels[0].y() > pixels[1].y() && pixels[3].y() > pixels[2].y());
  assert(pixels[0].x() < pixels[2].x() && pixels[1].x() < pixels[3].x());
}

cv::Matx33d CameraMatrix() {
  return cv::Matx33d(kFx, 0, kCx, 0, kFy, kCy, 0, 0, 1);
}

cv::Matx<double, 1, 5> Distortion() {
  return cv::Matx<double, 1, 5>(kDistortion[0], kDistortion[1], kDistortion[2], kDistortion[3],
                                kDistortion[4]);
}

cv::Vec3d BoardRotationVector() {
  const cv::Matx33d roll(1, 0, 0, 0, std::cos(kBoardRollRad), -std::sin(kBoardRollRad), 0,
                         std::sin(kBoardRollRad), std::cos(kBoardRollRad));
  const cv::Matx33d pitch(std::cos(kBoardPitchRad), 0, std::sin(kBoardPitchRad), 0, 1, 0,
                          -std::sin(kBoardPitchRad), 0, std::cos(kBoardPitchRad));
  const cv::Matx33d yaw(std::cos(kBoardYawRad), -std::sin(kBoardYawRad), 0,
                        std::sin(kBoardYawRad), std::cos(kBoardYawRad), 0, 0, 0, 1);
  cv::Vec3d rotation;
  cv::Rodrigues(yaw * pitch * roll, rotation);
  return rotation;
}

// 相机系（右、下、前）到机体系（前、左、上）的显式外参，叠加 10° 安装偏航与平移。
Eigen::Matrix3d CameraToBodyRotation() {
  Eigen::Matrix3d canonical;
  canonical << 0, 0, 1, -1, 0, 0, 0, -1, 0;
  const Eigen::Matrix3d mount =
      Eigen::AngleAxisd(10.0 * CV_PI / 180.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return mount * canonical;
}
const Eigen::Vector3d kCameraToBodyTranslationM{0.05, 0.01, -0.02};

Eigen::Matrix3d Rotation(double roll, double pitch, double yaw) {
  return (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
          Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
          Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX())).toRotationMatrix();
}

// 板参考点在机体系与世界系的真实位置，供独立核对 PnP 与外参结果。
Eigen::Vector3d BoardBodyM() {
  return CameraToBodyRotation() * kBoardCameraM + kCameraToBodyTranslationM;
}
Eigen::Vector3d BoardWorldM() {
  return Eigen::Vector3d(kDronePose.x_m, kDronePose.y_m, kDronePose.z_m) +
         Rotation(kDronePose.roll_rad, kDronePose.pitch_rad, kDronePose.yaw_rad) * BoardBodyM();
}

std::array<Eigen::Vector2d, 4> ProjectPlate(const std::array<Eigen::Vector3d, 4>& object_points,
                                            const Eigen::Vector3d& camera_position) {
  std::vector<cv::Point3d> object;
  for (const auto& point : object_points) object.emplace_back(point.x(), point.y(), point.z());
  std::vector<cv::Point2d> image;
  cv::projectPoints(object, BoardRotationVector(),
                    cv::Vec3d(camera_position.x(), camera_position.y(), camera_position.z()),
                    CameraMatrix(), Distortion(), image);
  std::array<Eigen::Vector2d, 4> pixels;
  for (int index = 0; index < 4; ++index)
    pixels[index] = Eigen::Vector2d(image[index].x, image[index].y);
  return pixels;
}

std::array<Eigen::Vector2d, 4> ProjectPlate(const std::array<Eigen::Vector3d, 4>& object_points) {
  return ProjectPlate(object_points, kBoardCameraM);
}

struct Candidate {
  int class_id{0};
  int color_id{0};
  float score{0.0f};
  std::array<Eigen::Vector2d, 4> pixels{};
};

// 上游模型点序字面量：LT/LB/RB/RT。项目点序第 i 点写入 raw 下标 kProjectToRawPoint[i]。
// 这里不调用生产重排常量，否则映射错误会与 fixture 编码相互抵消。
constexpr std::array<int, 4> kProjectToRawPoint{1, 0, 3, 2};

// 行主序 21×6300 张量；关键点按上游原始顺序写出，颜色写入颜色特征区间。
std::vector<float> BuildTensor(const std::vector<Candidate>& candidates) {
  constexpr std::size_t stride = research::kArmorCandidateCount;
  std::vector<float> tensor(static_cast<std::size_t>(research::kArmorFeatureCount) * stride, 0.0f);
  for (std::size_t index = 0; index < candidates.size(); ++index) {
    const auto& candidate = candidates[index];
    tensor[(candidate.color_id == 0 ? 0u : 1u) * stride + index] = 1.0f;
    tensor[(4u + static_cast<std::size_t>(candidate.class_id)) * stride + index] = candidate.score;
    for (int point = 0; point < 4; ++point) {
      const auto raw = static_cast<std::size_t>(kProjectToRawPoint[point]);
      tensor[(13u + raw * 2u) * stride + index] =
          static_cast<float>(candidate.pixels[point].x());
      tensor[(13u + raw * 2u + 1u) * stride + index] =
          static_cast<float>(candidate.pixels[point].y());
    }
  }
  return tensor;
}

std::string WriteTensor(const std::string& path, const std::vector<float>& tensor) {
  std::ofstream out(path, std::ios::binary | std::ios::trunc);
  out.write(reinterpret_cast<const char*>(tensor.data()),
            static_cast<std::streamsize>(tensor.size() * sizeof(float)));
  out.close();
  // 写失败时不能留下旧 fixture 让后续读取假通过。
  assert(out.good());
  std::error_code error;
  const auto size = std::filesystem::file_size(path, error);
  assert(!error && size == tensor.size() * sizeof(float));
  return path;
}

void WriteTensorFifo(const std::string& path, const std::vector<float>& tensor) {
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(20);
  int descriptor = -1;
  while (std::chrono::steady_clock::now() < deadline) {
    descriptor = open(path.c_str(), O_WRONLY | O_NONBLOCK);
    if (descriptor >= 0) break;
    if (errno != ENXIO) throw std::runtime_error("open tensor FIFO failed");
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  assert(descriptor >= 0);
  const auto* data = reinterpret_cast<const char*>(tensor.data());
  const std::size_t bytes = tensor.size() * sizeof(float);
  std::size_t written = 0;
  while (written < bytes) {
    const ssize_t count = write(descriptor, data + written, bytes - written);
    if (count > 0) {
      written += static_cast<std::size_t>(count);
    } else if (errno == EAGAIN || errno == EWOULDBLOCK) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    } else {
      close(descriptor);
      throw std::runtime_error("write tensor FIFO failed");
    }
  }
  assert(close(descriptor) == 0);
}

std::string ScratchPath(const std::string& name) {
  const auto path = std::filesystem::temp_directory_path() / name;
  assert(!path.string().empty() && path.string().front() == '/');
  return path.string();
}

std::string ScratchFifoPath(const std::string& name) {
  return (std::filesystem::temp_directory_path() / name).string();
}

NpuVisionConfig BaseConfig(const std::string& model_path) {
  NpuVisionConfig config;
  config.model_path = model_path;
  config.library_path = MOCK_CVIRUNTIME_PATH;
  config.width = kWidth;
  config.height = kHeight;
  config.fx_px = kFx;
  config.fy_px = kFy;
  config.cx_px = kCx;
  config.cy_px = kCy;
  config.distortion = kDistortion;
  config.small_object_points_m = kSmallPlate;
  config.large_object_points_m = kLargePlate;
  config.object_points_definition = "板平面对象点原点=装甲板中心（灯条中心线端点四边形中心）";
  config.camera_to_body_rotation = CameraToBodyRotation();
  config.camera_to_body_translation_m = kCameraToBodyTranslationM;
  config.position_variance_m2 = kPositionVariance;
  config.decode.features = research::kArmorFeatureCount;
  config.decode.candidates = research::kArmorCandidateCount;
  config.decode.tensor_length = 0;
  config.decode.score_threshold = research::kArmorDefaultScoreThreshold;
  config.decode.nms_threshold = research::kArmorDefaultNmsThreshold;
  config.decode.my_color = research::ArmorSelfColor::kBoth;
  return config;
}

std::shared_ptr<const PpmImage> BlackImage(int width = kWidth, int height = kHeight) {
  auto image = std::make_shared<PpmImage>();
  image->width = width;
  image->height = height;
  image->rgb.assign(static_cast<std::size_t>(width) * height * 3u, 0);
  return image;
}

std::size_t TraceCount(const std::string& path, const std::string& needle) {
  std::ifstream input(path);
  std::size_t count = 0;
  for (std::string line; std::getline(input, line);)
    if (line.find(needle) != std::string::npos) ++count;
  return count;
}

bool WaitForTrace(const std::string& path, const std::string& needle,
                  std::size_t count) {
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(20);
  while (std::chrono::steady_clock::now() < deadline) {
    if (TraceCount(path, needle) >= count) return true;
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  return false;
}

std::vector<Candidate> HeavyCandidates(float top_score) {
  std::vector<Candidate> candidates;
  candidates.reserve(6300);
  candidates.push_back({3, 0, top_score, ProjectPlate(kSmallPlate)});
  for (int index = 0; index < 6299; ++index) {
    const double x = 10.0 + (index % 90) * 7.0;
    const double y = 10.0 + (index / 90) * 6.0;
    candidates.push_back({3, 0, 0.51f + static_cast<float>(index % 10) * 0.003f,
                          {Eigen::Vector2d(x, y + 4.0), Eigen::Vector2d(x, y),
                           Eigen::Vector2d(x + 3.0, y),
                           Eigen::Vector2d(x + 3.0, y + 4.0)}});
  }
  return candidates;
}

CameraConfig ConfiguredCamera() {
  CameraConfig camera;
  camera.width = kWidth;
  camera.height = kHeight;
  camera.fx_px = kFx;
  camera.fy_px = kFy;
  camera.cx_px = kCx;
  camera.cy_px = kCy;
  return camera;
}

VisionRequest MakeRequest(uint64_t stamp, std::shared_ptr<const PpmImage> image) {
  VisionRequest request;
  request.stamp = stamp;
  request.sequence = stamp;
  request.image = std::move(image);
  request.verify_metadata = false;
  request.camera = ConfiguredCamera();
  request.pose_valid = true;
  request.exposure_pose = kDronePose;
  request.exposure_covariance.setZero();
  request.exposure_covariance.diagonal() << 4e-4, 2.5e-3, 9e-4, 1e-4;
  request.exposure_covariance(1, 3) = request.exposure_covariance(3, 1) = 2e-4;
  return request;
}

std::optional<VisionResult> Wait(VisionWorker& worker, uint64_t stamp) {
  const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(30);
  while (std::chrono::steady_clock::now() < end) {
    auto result = worker.poll(stamp, 30000000);
    if (result && result->stamp == stamp) return result;
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  return std::nullopt;
}

// 等待到指定完成计数；用于在异步 worker 上取得确定的发布顺序。
void WaitForCompleted(VisionWorker& worker, uint64_t completed) {
  const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(30);
  while (std::chrono::steady_clock::now() < end) {
    if (worker.stats().completed >= completed) return;
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  assert(false);
}

// poll 只尝试消息锁；锁竞争时结果仍在 worker 内，重试到真正给出判定。
std::optional<VisionResult> PollRetry(VisionWorker& worker, uint64_t now, uint64_t timeout) {
  for (;;) {
    const auto busy = worker.stats().poll_busy;
    auto result = worker.poll(now, timeout);
    if (result || worker.stats().poll_busy == busy) return result;
    std::this_thread::yield();
  }
}

std::optional<VisionResult> RunFrame(VisionWorker& worker, uint64_t stamp) {
  auto request = MakeRequest(stamp, BlackImage());
  while (!worker.submit(request)) std::this_thread::yield();
  return Wait(worker, stamp);
}

template <typename F>
void ExpectThrows(const char* name, F&& operation) {
  bool threw = false;
  try {
    operation();
  } catch (const std::exception&) {
    threw = true;
  }
  if (!threw) {
    std::cerr << "expected rejection: " << name << std::endl;
    std::exit(1);
  }
}

nlohmann::json ValidJson() {
  nlohmann::json node;
  node["model_path"] = "detector-u8";
  node["width"] = kWidth;
  node["height"] = kHeight;
  node["fx_px"] = kFx;
  node["fy_px"] = kFy;
  node["cx_px"] = kCx;
  node["cy_px"] = kCy;
  node["distortion"] = kDistortion;
  node["small_object_points_m"] = nlohmann::json::array();
  node["large_object_points_m"] = nlohmann::json::array();
  for (const auto& plate : {kSmallPlate, kLargePlate}) {
    auto& target = plate == kSmallPlate ? node["small_object_points_m"]
                                        : node["large_object_points_m"];
    for (const auto& point : plate) target.push_back({point.x(), point.y(), point.z()});
  }
  node["object_points_definition"] = "板平面对象点原点=装甲板中心";
  nlohmann::json rotation = nlohmann::json::array();
  const Eigen::Matrix3d matrix = CameraToBodyRotation();
  for (int row = 0; row < 3; ++row)
    rotation.push_back({matrix(row, 0), matrix(row, 1), matrix(row, 2)});
  node["camera_to_body_rotation"] = rotation;
  node["camera_to_body_translation_m"] = {kCameraToBodyTranslationM.x(),
                                          kCameraToBodyTranslationM.y(),
                                          kCameraToBodyTranslationM.z()};
  node["position_variance_m2"] = kPositionVariance;
  node["my_color"] = 2;
  return node;
}

void CheckBackendParsing() {
  assert(parseVisionBackend("cpu") == VisionBackend::Cpu);
  assert(parseVisionBackend("cvi_npu") == VisionBackend::CviNpu);
  ExpectThrows("unknown_backend", [] { parseVisionBackend("tpu"); });
  ExpectThrows("empty_backend", [] { parseVisionBackend(""); });
  assert(visionNpuCompiled());
  std::cout << "backend parsing ok" << std::endl;
}

void CheckConfigValidation() {
  const auto parsed = parseNpuVisionConfig(ValidJson());
  assert(parsed.width == kWidth && parsed.height == kHeight);
  assert(std::abs(parsed.position_variance_m2 - kPositionVariance) < 1e-12);
  assert((parsed.camera_to_body_rotation - CameraToBodyRotation()).norm() < 1e-12);
  assert(parsed.small_object_points_m[0] == kSmallPlate[0]);
  assert(parsed.anchor_class_id == -1 && parsed.allowed_class_ids.empty());
  assert(parsed.pipeline_slots == 1);
  assert(!parsed.defer_decode_until_next_forward);

  auto two_slots = ValidJson();
  two_slots["pipeline_slots"] = 2;
  assert(parseNpuVisionConfig(two_slots).pipeline_slots == 2);
  auto deferred = two_slots;
  deferred["defer_decode_until_next_forward"] = true;
  assert(parseNpuVisionConfig(deferred).defer_decode_until_next_forward);
  auto deferred_single_slot = ValidJson();
  deferred_single_slot["defer_decode_until_next_forward"] = true;
  ExpectThrows("defer_requires_two_slots",
               [&] { parseNpuVisionConfig(deferred_single_slot); });
  auto deferred_wrong_type = two_slots;
  deferred_wrong_type["defer_decode_until_next_forward"] = "true";
  ExpectThrows("defer_wrong_type",
               [&] { parseNpuVisionConfig(deferred_wrong_type); });
  auto zero_slots = ValidJson();
  zero_slots["pipeline_slots"] = 0;
  ExpectThrows("pipeline_slots_zero", [&] { parseNpuVisionConfig(zero_slots); });
  auto three_slots = ValidJson();
  three_slots["pipeline_slots"] = 3;
  ExpectThrows("pipeline_slots_three", [&] { parseNpuVisionConfig(three_slots); });

  auto with_anchor = ValidJson();
  with_anchor["allowed_class_ids"] = {1, 3};
  with_anchor["anchor_class_id"] = 3;
  assert(parseNpuVisionConfig(with_anchor).anchor_class_id == 3);
  auto anchor_outside = with_anchor;
  anchor_outside["anchor_class_id"] = 5;
  ExpectThrows("anchor_outside_allowed", [&] { parseNpuVisionConfig(anchor_outside); });
  auto bad_class = with_anchor;
  bad_class["allowed_class_ids"] = {1, 9};
  ExpectThrows("class_out_of_range", [&] { parseNpuVisionConfig(bad_class); });

  auto missing = ValidJson();
  missing.erase("model_path");
  ExpectThrows("missing_model_path", [&] { parseNpuVisionConfig(missing); });
  auto wrong_type = ValidJson();
  wrong_type["width"] = "640";
  ExpectThrows("width_not_integer", [&] { parseNpuVisionConfig(wrong_type); });
  auto short_distortion = ValidJson();
  short_distortion["distortion"] = {0.0, 0.0, 0.0, 0.0};
  ExpectThrows("distortion_length", [&] { parseNpuVisionConfig(short_distortion); });
  auto short_points = ValidJson();
  short_points["small_object_points_m"] = {{0.0, 0.0, 0.0}};
  ExpectThrows("object_points_length", [&] { parseNpuVisionConfig(short_points); });
  auto short_rotation = ValidJson();
  short_rotation["camera_to_body_rotation"] = {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}};
  ExpectThrows("rotation_shape", [&] { parseNpuVisionConfig(short_rotation); });
  // 2^32 + 640：无符号 JSON 整数不能回绕成合法 width。
  auto overflow = ValidJson();
  overflow["width"] = 4294967936u;
  ExpectThrows("width_overflow", [&] { parseNpuVisionConfig(overflow); });
  auto negative = ValidJson();
  negative["height"] = -1;
  ExpectThrows("negative_height", [&] { parseNpuVisionConfig(negative); });
  auto huge_color = ValidJson();
  huge_color["my_color"] = 4294967296u;
  ExpectThrows("my_color_overflow", [&] { parseNpuVisionConfig(huge_color); });
  auto huge_class = ValidJson();
  huge_class["allowed_class_ids"] = {4294967305u};
  ExpectThrows("class_overflow", [&] { parseNpuVisionConfig(huge_class); });
  // 己方颜色必须显式给出，缺字段不得自动沿用离线演示的 both。
  auto no_color = ValidJson();
  no_color.erase("my_color");
  ExpectThrows("missing_my_color", [&] { parseNpuVisionConfig(no_color); });

  auto config = BaseConfig("detector-u8");
  validateNpuVisionConfig(config);
  auto zero_width = config;
  zero_width.width = 0;
  ExpectThrows("zero_width", [&] { validateNpuVisionConfig(zero_width); });
  auto zero_focal = config;
  zero_focal.fx_px = 0.0;
  ExpectThrows("zero_focal", [&] { validateNpuVisionConfig(zero_focal); });
  auto nan_focal = config;
  nan_focal.fy_px = std::nan("");
  ExpectThrows("nan_focal", [&] { validateNpuVisionConfig(nan_focal); });
  auto nan_distortion = config;
  nan_distortion.distortion[2] = std::nan("");
  ExpectThrows("nan_distortion", [&] { validateNpuVisionConfig(nan_distortion); });
  auto collinear = config;
  collinear.small_object_points_m = {Eigen::Vector3d(-0.10, 0.0, 0.0),
                                     Eigen::Vector3d(-0.03, 0.0, 0.0),
                                     Eigen::Vector3d(0.03, 0.0, 0.0),
                                     Eigen::Vector3d(0.10, 0.0, 0.0)};
  ExpectThrows("collinear_points", [&] { validateNpuVisionConfig(collinear); });
  auto off_plane = config;
  off_plane.large_object_points_m[2].z() = 0.001;
  ExpectThrows("off_plane_points", [&] { validateNpuVisionConfig(off_plane); });
  auto empty_definition = config;
  empty_definition.object_points_definition.clear();
  ExpectThrows("empty_definition", [&] { validateNpuVisionConfig(empty_definition); });
  auto scaled_rotation = config;
  scaled_rotation.camera_to_body_rotation *= 1.5;
  ExpectThrows("non_orthonormal", [&] { validateNpuVisionConfig(scaled_rotation); });
  auto reflected_rotation = config;
  reflected_rotation.camera_to_body_rotation.row(0) *= -1.0;
  ExpectThrows("reflected_rotation", [&] { validateNpuVisionConfig(reflected_rotation); });
  auto nan_translation = config;
  nan_translation.camera_to_body_translation_m.y() = std::nan("");
  ExpectThrows("nan_translation", [&] { validateNpuVisionConfig(nan_translation); });
  auto zero_variance = config;
  zero_variance.position_variance_m2 = 0.0;
  ExpectThrows("zero_variance", [&] { validateNpuVisionConfig(zero_variance); });
  auto negative_variance = config;
  negative_variance.position_variance_m2 = -1e-3;
  ExpectThrows("negative_variance", [&] { validateNpuVisionConfig(negative_variance); });
  auto bad_threshold = config;
  bad_threshold.decode.score_threshold = 1.5f;
  ExpectThrows("score_threshold", [&] { validateNpuVisionConfig(bad_threshold); });
  auto bad_color = config;
  bad_color.decode.my_color = static_cast<research::ArmorSelfColor>(7);
  ExpectThrows("my_color_enum", [&] { validateNpuVisionConfig(bad_color); });
  auto unspecified_color = config;
  unspecified_color.decode.my_color = kArmorSelfColorUnspecified;
  ExpectThrows("unspecified_my_color", [&] { validateNpuVisionConfig(unspecified_color); });
  // 解码布局与张量长度属于模型契约，程序化配置也要在加载前拒绝。
  auto bad_features = config;
  bad_features.decode.features = 20;
  ExpectThrows("decode_features", [&] { validateNpuVisionConfig(bad_features); });
  auto bad_candidates = config;
  bad_candidates.decode.candidates = 6301;
  ExpectThrows("decode_candidates", [&] { validateNpuVisionConfig(bad_candidates); });
  auto bad_tensor = config;
  bad_tensor.decode.tensor_length = 132301;
  ExpectThrows("decode_tensor_length", [&] { validateNpuVisionConfig(bad_tensor); });
  auto explicit_tensor = config;
  explicit_tensor.decode.tensor_length = 132300;
  validateNpuVisionConfig(explicit_tensor);
  auto invalid_slots = config;
  invalid_slots.pipeline_slots = 3;
  ExpectThrows("pipeline_slots_validation", [&] { validateNpuVisionConfig(invalid_slots); });
  std::cout << "config validation ok" << std::endl;
}

void CheckSmallPlatePipeline() {
  const std::string tensor_path = ScratchPath("npu_vision_small.f32");
  const auto pixels = ProjectPlate(kSmallPlate);
  CheckFixtureGeometry(pixels);
  WriteTensor(tensor_path, BuildTensor({{3, 0, 0.9f, pixels}}));
  VisionWorker worker(BaseConfig("tensor-file:" + tensor_path));
  const auto result = RunFrame(worker, 1000000);
  assert(result.has_value());
  assert(result->frame_valid && result->npu);
  assert(result->error.empty());
  assert(result->npu_detections == 1);
  for (double milliseconds : result->npu_stage_ms) assert(milliseconds >= 0 && std::isfinite(milliseconds));
  // 计时只核验已执行/未执行与有限非负，不设性能阈值。
  assert(result->npu_pnp_ms >= 0.0 && std::isfinite(result->npu_pnp_ms));
  assert(result->npu_world_ms >= 0.0 && std::isfinite(result->npu_world_ms));
  assert(result->compute_ms >= 0.0 && std::isfinite(result->compute_ms));
  assert(result->npu_class_id == 3 && result->npu_color_id == 0);
  assert(std::abs(result->npu_score - 0.9) < 1e-6);
  assert(result->pnp.valid && result->world_valid);
  assert(result->pnp.reprojection_error_px <= 3.0);
  // 无噪声合成投影的数值复原：这里的容差只说明这条链路算得对，不代表实机精度。
  assert((result->pnp.position_camera_m - kBoardCameraM).norm() < 1e-4);
  assert((result->pnp_body_m - BoardBodyM()).norm() < 1e-4);
  assert((result->world - BoardWorldM()).norm() < 1e-4);
  assert(result->world_covariance(0, 0) >= kPositionVariance - 1e-12);
  assert(result->world_covariance(1, 1) >= kPositionVariance - 1e-12);
  const Eigen::Matrix3d symmetric =
      0.5 * (result->world_covariance + result->world_covariance.transpose());
  assert((symmetric - result->world_covariance).cwiseAbs().maxCoeff() < 1e-15);
  assert(Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(symmetric).eigenvalues().minCoeff() > -1e-12);
  std::cout << "small plate camera=" << result->pnp.position_camera_m.transpose()
            << " body=" << result->pnp_body_m.transpose()
            << " world=" << result->world.transpose()
            << " rms=" << result->pnp.reprojection_error_px << std::endl;
}

void CheckConfiguredVarianceFlowsIntoWorldCovariance() {
  const std::string tensor_path = ScratchPath("npu_vision_variance.f32");
  const auto pixels = ProjectPlate(kSmallPlate);
  WriteTensor(tensor_path, BuildTensor({{3, 0, 0.9f, pixels}}));
  auto low = BaseConfig("tensor-file:" + tensor_path);
  low.position_variance_m2 = 1.0e-3;
  auto high = low;
  high.position_variance_m2 = 4.0e-3;
  VisionWorker low_worker(low), high_worker(high);
  const auto first = RunFrame(low_worker, 1000000);
  const auto second = RunFrame(high_worker, 1000000);
  assert(first && second && first->world_valid && second->world_valid);
  for (int axis = 0; axis < 3; ++axis) {
    const double difference = second->world_covariance(axis, axis) - first->world_covariance(axis, axis);
    assert(std::abs(difference - (high.position_variance_m2 - low.position_variance_m2)) < 1e-9);
  }
  std::cout << "configured position variance propagates" << std::endl;
}

void CheckLargePlateUsesLargeObjectPoints() {
  const std::string tensor_path = ScratchPath("npu_vision_large.f32");
  const auto pixels = ProjectPlate(kLargePlate);
  CheckFixtureGeometry(pixels);
  WriteTensor(tensor_path, BuildTensor({{1, 0, 0.7f, pixels}}));
  VisionWorker worker(BaseConfig("tensor-file:" + tensor_path));
  const auto result = RunFrame(worker, 2000000);
  assert(result && result->pnp.valid && result->world_valid);
  assert(result->npu_size == 1 && result->npu_class_id == 1);
  assert((result->pnp.position_camera_m - kBoardCameraM).norm() < 1e-4);
  assert((result->world - BoardWorldM()).norm() < 1e-4);
  std::cout << "large plate camera=" << result->pnp.position_camera_m.transpose() << std::endl;
}

void CheckSelectionAndClassFilter() {
  const std::string tensor_path = ScratchPath("npu_vision_select.f32");
  // class_id 1 是大装甲板（size=1），必须配大板对象点；class_id 3 用小板对象点。
  const auto small = ProjectPlate(kSmallPlate);
  // 大板放在另一处，两个候选的图像框不重叠，避免 NMS 抑制后一个。
  const Eigen::Vector3d kLargeCameraM = kBoardCameraM + Eigen::Vector3d(0.30, 0.12, 0.06);
  const auto large = ProjectPlate(kLargePlate, kLargeCameraM);
  // 候选 0 分数更高但关键点共线，PnP 必须拒绝；候选 1 有效。
  const std::array<Eigen::Vector2d, 4> collinear{
      Eigen::Vector2d(40.0, 100.0), Eigen::Vector2d(70.0, 100.0), Eigen::Vector2d(100.0, 100.0),
      Eigen::Vector2d(130.0, 100.0)};
  WriteTensor(tensor_path, BuildTensor({{3, 0, 0.95f, collinear}, {1, 1, 0.8f, large}}));
  VisionWorker worker(BaseConfig("tensor-file:" + tensor_path));
  const auto result = RunFrame(worker, 3000000);
  assert(result && result->npu_detections == 2);
  assert(result->pnp.valid && result->npu_class_id == 1 && result->npu_color_id == 1);
  assert(result->npu_size == 1);
  assert(std::abs(result->npu_score - 0.8) < 1e-6);
  assert((result->pnp.position_camera_m - kLargeCameraM).norm() < 1e-4);

  // 候选 0 有效且分数更高：仍取最高分有效解。
  WriteTensor(tensor_path, BuildTensor({{3, 0, 0.9f, small}, {1, 1, 0.6f, large}}));
  const auto higher = RunFrame(worker, 3000001);
  assert(higher && higher->npu_class_id == 3 && std::abs(higher->npu_score - 0.9) < 1e-6);
  assert(higher->npu_size == 0);

  // allowed_class_ids 只保留 1 号类别。
  auto filtered = BaseConfig("tensor-file:" + tensor_path);
  filtered.allowed_class_ids = {1};
  VisionWorker filtered_worker(filtered);
  const auto selected = RunFrame(filtered_worker, 3000002);
  assert(selected && selected->npu_class_id == 1 && std::abs(selected->npu_score - 0.6) < 1e-6);
  std::cout << "selection and class filter ok" << std::endl;
}

void CheckNoTargetAndNoValidPnp() {
  const std::string empty_path = ScratchPath("npu_vision_empty.f32");
  WriteTensor(empty_path, BuildTensor({}));
  VisionWorker empty_worker(BaseConfig("tensor-file:" + empty_path));
  const auto empty = RunFrame(empty_worker, 4000000);
  assert(empty && empty->frame_valid && empty->error.empty());
  assert(empty->npu_detections == 0 && !empty->pixel.valid);
  assert(!empty->pnp.valid && !empty->world_valid && empty->npu_class_id == -1);
  assert(empty->pnp_body_m.isZero(0.0));
  assert(empty->npu_pnp_ms >= 0.0 && empty->npu_world_ms == -1.0);
  assert(empty->compute_ms >= 0.0 && std::isfinite(empty->compute_ms));

  const std::string degenerate_path = ScratchPath("npu_vision_degenerate.f32");
  const std::array<Eigen::Vector2d, 4> collinear{
      Eigen::Vector2d(40.0, 100.0), Eigen::Vector2d(70.0, 100.0), Eigen::Vector2d(100.0, 100.0),
      Eigen::Vector2d(130.0, 100.0)};
  WriteTensor(degenerate_path, BuildTensor({{3, 0, 0.9f, collinear}}));
  VisionWorker degenerate_worker(BaseConfig("tensor-file:" + degenerate_path));
  const auto degenerate = RunFrame(degenerate_worker, 4000001);
  assert(degenerate && degenerate->npu_detections == 1);
  assert(degenerate->pixel.valid && !degenerate->pixel.range_valid);
  assert(!degenerate->pnp.valid && !degenerate->world_valid);
  assert(degenerate->npu_pnp_ms >= 0.0 && degenerate->npu_world_ms == -1.0);
  std::cout << "no-target and degenerate-PnP paths ok" << std::endl;
}

void CheckGeometryMismatchAndGuideRejection() {
  const std::string tensor_path = ScratchPath("npu_vision_geometry.f32");
  const auto pixels = ProjectPlate(kSmallPlate);
  WriteTensor(tensor_path, BuildTensor({{3, 0, 0.9f, pixels}}));
  VisionWorker worker(BaseConfig("tensor-file:" + tensor_path));

  auto wrong_size = MakeRequest(5000000, BlackImage(320, 160));
  while (!worker.submit(wrong_size)) std::this_thread::yield();
  const auto mismatched = Wait(worker, wrong_size.stamp);
  assert(mismatched && mismatched->frame_valid && mismatched->error == "npu_image_geometry_mismatch");
  assert(!mismatched->pnp.valid && !mismatched->world_valid && mismatched->npu_detections == 0);
  assert(mismatched->npu_pnp_ms == -1.0 && mismatched->npu_world_ms == -1.0);
  assert(mismatched->compute_ms >= 0.0 && std::isfinite(mismatched->compute_ms));

  auto guide = MakeRequest(5000001, BlackImage());
  guide.guide_mode = GuideMode::Fallback;
  while (!worker.submit(guide)) std::this_thread::yield();
  const auto rejected = Wait(worker, guide.stamp);
  assert(rejected && rejected->frame_valid && rejected->error == "guide_unsupported_in_npu_mode");
  assert(!rejected->green_ran && !rejected->world_valid && rejected->npu_detections == 0);

  // 请求标定与 worker 标定不一致时拒绝，不给出该标定下的位置。
  auto wrong_camera = MakeRequest(5000002, BlackImage());
  wrong_camera.camera.fx_px = kFx + 1.0;
  while (!worker.submit(wrong_camera)) std::this_thread::yield();
  const auto calibration = Wait(worker, wrong_camera.stamp);
  assert(calibration && calibration->frame_valid &&
         calibration->error == "npu_camera_calibration_mismatch");
  assert(!calibration->pnp.valid && !calibration->world_valid && calibration->npu_detections == 0);
  std::cout << "geometry mismatch and guide rejection ok" << std::endl;
}

void CheckAnchorUniqueness() {
  const std::string tensor_path = ScratchPath("npu_vision_anchor.f32");
  const auto pixels = ProjectPlate(kSmallPlate);
  const auto large = ProjectPlate(kLargePlate);
  auto config = BaseConfig("tensor-file:" + tensor_path);
  config.allowed_class_ids = {1, 3};
  config.anchor_class_id = 3;
  VisionWorker worker(config);

  // 该帧只有一个 anchor 类候选且被选中：关联唯一。
  WriteTensor(tensor_path, BuildTensor({{3, 0, 0.9f, pixels}}));
  const auto single = RunFrame(worker, 8000000);
  assert(single && single->npu_class_id == 3 && single->npu_anchor_unique);
  assert(single->pnp.valid && single->world_valid);

  // 两个同类 anchor 候选：无法建立唯一关联，只关闭地标融合标志，PnP 与跟踪仍然可用。
  auto shifted = pixels;
  for (auto& pixel : shifted) pixel += Eigen::Vector2d(150.0, 100.0);
  WriteTensor(tensor_path, BuildTensor({{3, 0, 0.9f, pixels}, {3, 0, 0.85f, shifted}}));
  const auto ambiguous = RunFrame(worker, 8000001);
  assert(ambiguous && ambiguous->npu_detections == 2);
  assert(ambiguous->npu_class_id == 3 && !ambiguous->npu_anchor_unique);
  assert(ambiguous->pnp.valid && ambiguous->world_valid);

  // 被选中的不是 anchor 类：不建立关联。
  WriteTensor(tensor_path, BuildTensor({{1, 0, 0.9f, large}}));
  const auto mismatched = RunFrame(worker, 8000002);
  assert(mismatched && mismatched->npu_class_id == 1 && !mismatched->npu_anchor_unique);
  assert(mismatched->pnp.valid && mismatched->world_valid);
  std::cout << "anchor uniqueness ok" << std::endl;
}

void CheckFrameMetadataVerification() {
  const std::string tensor_path = ScratchPath("npu_vision_metadata.f32");
  const auto pixels = ProjectPlate(kSmallPlate);
  WriteTensor(tensor_path, BuildTensor({{3, 0, 0.9f, pixels}}));
  VisionWorker worker(BaseConfig("tensor-file:" + tensor_path));

  // 图像内注释与请求一致：正常执行 NPU 阶段。
  auto matched = MakeRequest(10000000, BlackImage());
  matched.verify_metadata = true;
  auto image = std::make_shared<PpmImage>(*matched.image);
  image->sim_time_us = matched.stamp;
  image->frame_seq = matched.sequence;
  matched.image = image;
  while (!worker.submit(matched)) std::this_thread::yield();
  const auto ok = Wait(worker, matched.stamp);
  assert(ok && ok->frame_valid && ok->error.empty() && ok->pnp.valid);
  assert(ok->npu_pnp_ms >= 0.0 && ok->npu_stage_ms[0] >= 0.0);

  // 曝光时间戳与请求不一致：拒绝，且不执行任何 NPU 阶段。
  auto wrong_stamp = matched;
  wrong_stamp.stamp = 10000001;
  wrong_stamp.sequence = 10000001;
  wrong_stamp.image = std::make_shared<PpmImage>(*image);
  while (!worker.submit(wrong_stamp)) std::this_thread::yield();
  const auto stamp_mismatch = Wait(worker, wrong_stamp.stamp);
  assert(stamp_mismatch && !stamp_mismatch->frame_valid &&
         stamp_mismatch->error == "camera_frame_mismatch");
  assert(stamp_mismatch->npu_pnp_ms == -1.0 && stamp_mismatch->npu_stage_ms[0] == -1.0);
  assert(stamp_mismatch->npu_detections == 0 && !stamp_mismatch->pnp.valid);

  // 帧序号与请求不一致：同样拒绝。
  auto wrong_sequence = matched;
  wrong_sequence.stamp = 10000002;
  wrong_sequence.sequence = 10000003;
  auto sequence_image = std::make_shared<PpmImage>(*image);
  sequence_image->sim_time_us = wrong_sequence.stamp;
  sequence_image->frame_seq = 10000000;
  wrong_sequence.image = sequence_image;
  while (!worker.submit(wrong_sequence)) std::this_thread::yield();
  const auto sequence_mismatch = Wait(worker, wrong_sequence.stamp);
  assert(sequence_mismatch && !sequence_mismatch->frame_valid &&
         sequence_mismatch->error == "camera_frame_mismatch");
  assert(sequence_mismatch->npu_pnp_ms == -1.0 && sequence_mismatch->npu_detections == 0);
  std::cout << "frame metadata verification ok" << std::endl;
}

void CheckColorFilter() {
  const std::string tensor_path = ScratchPath("npu_vision_color.f32");
  const auto pixels = ProjectPlate(kSmallPlate);
  WriteTensor(tensor_path, BuildTensor({{3, 0, 0.9f, pixels}}));  // 蓝色装甲
  auto config = BaseConfig("tensor-file:" + tensor_path);
  // 我方蓝色：丢弃蓝色装甲板。
  config.decode.my_color = research::ArmorSelfColor::kBlue;
  VisionWorker dropped_worker(config);
  const auto dropped = RunFrame(dropped_worker, 9500000);
  assert(dropped && dropped->npu_detections == 0 && !dropped->pnp.valid);
  // 我方红色：保留蓝色装甲板。
  config.decode.my_color = research::ArmorSelfColor::kRed;
  VisionWorker kept_worker(config);
  const auto kept = RunFrame(kept_worker, 9500001);
  assert(kept && kept->npu_detections == 1 && kept->pnp.valid && kept->world_valid);
  std::cout << "configured self color filter ok" << std::endl;
}

void CheckArmorModeControlObservation() {
  const std::string tensor_path = ScratchPath("npu_vision_armor_control.f32");
  const auto pixels = ProjectPlate(kSmallPlate);
  WriteTensor(tensor_path, BuildTensor({{3, 0, 0.9f, pixels}}));
  VisionWorker worker(BaseConfig("tensor-file:" + tensor_path));
  const auto frame = RunFrame(worker, 9000000);
  assert(frame && frame->pnp.valid && frame->world_valid);
  // pnp_body_m 仍保留给地标融合，与显式外参的机体系位置一致。
  assert((frame->pnp_body_m - BoardBodyM()).norm() < 1e-4);

  EstimatorConfig estimator_config;
  estimator_config.vehicle_id = 1;
  estimator_config.initial_pose = kDronePose;
  Estimator estimator(estimator_config);
  estimator.advanceTo(9000000);
  assert(estimator.fuseOpticalFlow({9000000, 0.0, 0.0, 1.0, 1e-4}).accepted);
  const auto estimate = estimator.estimate();
  assert(estimate.xy_valid);
  const Eigen::Vector3d current(estimate.pose.x_m, estimate.pose.y_m, estimate.pose.z_m);

  // 控制观测由缓存的世界目标与当前估计位姿生成：世界位移只绕航向转到水平机体系。
  const auto control = npuArmorControlObservation(frame->world, current, estimate.pose.yaw_rad,
                                                  frame->npu_score);
  assert(control.valid && control.range_valid);
  const Eigen::Vector3d delta = frame->world - current;
  const double expected_forward =
      std::cos(estimate.pose.yaw_rad) * delta.x() + std::sin(estimate.pose.yaw_rad) * delta.y();
  const double expected_left =
      -std::sin(estimate.pose.yaw_rad) * delta.x() + std::cos(estimate.pose.yaw_rad) * delta.y();
  assert(expected_forward > 0.0);
  assert(std::abs(control.range_m - expected_forward) < 1e-12);
  assert(std::abs(control.angular_error_rad - std::atan2(expected_left, expected_forward)) < 1e-12);
  assert(std::abs(control.vertical_error_rad - std::atan2(delta.z(), expected_forward)) < 1e-12);
  assert(std::abs(control.angular_error_rad) > 1e-3);

  // 真正的主入口：armor 模式调用 makeControlIntention 必须给出朝向目标的非零偏航与距离。
  const auto intention = makeControlIntention(9000000, estimate, control, ConfiguredCamera(), {},
                                              {}, nullptr, 0.45, true);
  assert(intention.mode == "GUIDANCE" && intention.target_valid);
  assert(std::abs(intention.target_yaw_error_rad - control.angular_error_rad) < 1e-12);
  assert(std::abs(intention.target_range_m - control.range_m) < 1e-12);
  assert(std::abs(intention.target_yaw_error_rad) > 1e-3);
  // 近处目标已在停车距离内：不给出前向推进。
  assert(control.range_m < 1.2 && intention.velocity_flu_mps.x() == 0.0);
  // 世界目标高于当前位姿：竖向参考为正，且与观测竖向误差同号。
  assert(delta.z() > 0.0);
  assert(intention.velocity_flu_mps.z() > 0.0);

  // 独立常量：当前位姿在原点、航向 0，世界目标前向 1 m 配上方/下方 1 m，竖向角误差为 ±π/4。
  const Eigen::Vector3d origin = Eigen::Vector3d::Zero();
  const auto above = npuArmorControlObservation(Eigen::Vector3d(1.0, 0.0, 1.0), origin, 0.0, 0.5);
  assert(above.valid && std::abs(above.vertical_error_rad - CV_PI / 4.0) < 1e-12);
  const auto below = npuArmorControlObservation(Eigen::Vector3d(1.0, 0.0, -1.0), origin, 0.0, 0.5);
  assert(below.valid && std::abs(below.vertical_error_rad + CV_PI / 4.0) < 1e-12);
  const auto left = npuArmorControlObservation(Eigen::Vector3d(1.0, 1.0, 0.0), origin, 0.0, 0.5);
  assert(left.valid && std::abs(left.angular_error_rad - CV_PI / 4.0) < 1e-12);

  // 非零横滚/俯仰的当前位姿：世界同高度目标不得产生机身倾斜造成的竖向误差。
  const Pose3 tilted_pose{10.6, -2.4, 1.44, 0.35, -0.28, 0.42};
  const Eigen::Vector3d tilted_current(tilted_pose.x_m, tilted_pose.y_m, tilted_pose.z_m);
  const Eigen::Vector3d same_height_target(11.35, -1.85, tilted_pose.z_m);
  for (const double heading : {-0.6, 0.0, 0.7}) {
    const auto observation =
        npuArmorControlObservation(same_height_target, tilted_current, heading, 0.5);
    assert(observation.valid && observation.range_valid);
    assert(std::abs(observation.vertical_error_rad) < 1e-12);
    const auto flat = makeControlIntention(9000002, estimate, observation, ConfiguredCamera(), {},
                                           {}, nullptr, 0.45, true);
    assert(flat.mode == "GUIDANCE" && flat.target_valid);
    assert(flat.velocity_flu_mps.z() == 0.0);
  }

  // 曝光之后位置与航向改变：同一世界目标给出不同的前向深度与偏航误差。
  const Eigen::Vector3d exposure_target(11.4, -1.9, 1.6);
  const auto before =
      npuArmorControlObservation(exposure_target, Eigen::Vector3d(10.6, -2.4, 1.44), 0.0, 0.5);
  const auto after =
      npuArmorControlObservation(exposure_target, Eigen::Vector3d(10.9, -2.2, 1.44), 0.6, 0.5);
  assert(before.valid && after.valid);
  assert(std::abs(before.range_m - 0.8) < 1e-12);
  assert(std::abs(before.angular_error_rad - std::atan2(0.5, 0.8)) < 1e-12);
  assert(std::abs(after.range_m - before.range_m) > 1e-3);
  assert(std::abs(after.angular_error_rad - before.angular_error_rad) > 1e-3);
  const auto moved_intention =
      makeControlIntention(9000003, estimate, after, ConfiguredCamera(), {}, {}, nullptr, 0.45, true);
  assert(moved_intention.mode == "GUIDANCE" && moved_intention.target_valid);

  // 远处目标（约 1.5 m）：主入口必须给出正前向接近速度与正确方向。
  const std::string far_path = ScratchPath("npu_vision_armor_control_far.f32");
  const Eigen::Vector3d kFarCameraM = kBoardCameraM + Eigen::Vector3d(0.0, 0.0, 0.74);
  WriteTensor(far_path, BuildTensor({{3, 0, 0.9f, ProjectPlate(kSmallPlate, kFarCameraM)}}));
  VisionWorker far_worker(BaseConfig("tensor-file:" + far_path));
  const auto far_frame = RunFrame(far_worker, 9000001);
  assert(far_frame && far_frame->pnp.valid && far_frame->world_valid);
  assert((far_frame->pnp.position_camera_m - kFarCameraM).norm() < 1e-4);
  const auto far_control = npuArmorControlObservation(far_frame->world, current,
                                                      estimate.pose.yaw_rad, far_frame->npu_score);
  assert(far_control.valid && far_control.range_m > 1.2);
  const auto far_intention = makeControlIntention(9000001, estimate, far_control, ConfiguredCamera(),
                                                  {}, {}, nullptr, 0.45, true);
  assert(far_intention.mode == "GUIDANCE" && far_intention.target_valid);
  assert(far_intention.velocity_flu_mps.x() > 0.0);
  assert(std::abs(far_intention.target_range_m - far_control.range_m) < 1e-12);
  assert(far_intention.yaw_rate_ref_rad_s * far_control.angular_error_rad > 0.0);

  // 世界目标在前向之后或输入非有限：不产生控制观测，主入口不进入引导模式。
  const std::array<Eigen::Vector3d, 3> rejected_targets{Eigen::Vector3d(9.0, -2.4, 1.44),
                                                        Eigen::Vector3d::Zero(),
                                                        Eigen::Vector3d(std::nan(""), 0.0, 0.0)};
  for (const auto& world_target : rejected_targets) {
    const auto observation =
        npuArmorControlObservation(world_target, Eigen::Vector3d(10.6, -2.4, 1.44), 0.0, 0.5);
    assert(!observation.valid && !observation.range_valid);
    const auto fallback = makeControlIntention(9000000, estimate, observation, ConfiguredCamera(),
                                               {}, {}, nullptr, 0.45, true);
    assert(!fallback.target_valid && fallback.mode != "GUIDANCE");
  }
  // 航向非有限同样拒绝。
  const auto bad_yaw = npuArmorControlObservation(Eigen::Vector3d(11.0, -2.4, 1.44),
                                                  Eigen::Vector3d(10.6, -2.4, 1.44), std::nan(""),
                                                  0.5);
  assert(!bad_yaw.valid);
  std::cout << "armor-mode control observation ok: yaw=" << control.angular_error_rad
            << " range=" << control.range_m << std::endl;
}

void CheckCpuFrameTiming() {
  // CPU 后端的三阶段语义不变，但仍要暴露同一帧的完整耗时。
  VisionWorker worker(false);
  auto request = MakeRequest(9900000, BlackImage());
  request.pixel = false;
  request.pnp = false;
  assert(worker.submit(request));
  const auto result = Wait(worker, request.stamp);
  assert(result && result->frame_valid && !result->npu);
  assert(result->compute_ms >= 0.0 && std::isfinite(result->compute_ms));
  assert(result->npu_pnp_ms == -1.0 && result->npu_world_ms == -1.0);
  std::cout << "cpu frame timing ok" << std::endl;
}

void CheckLibraryAndForwardFailures() {
  auto missing_library = BaseConfig("detector-u8");
  missing_library.library_path = "/nonexistent/npu-vision-libcviruntime.so";
  ExpectThrows("missing_library", [&] { VisionWorker worker(missing_library); });

  // 张量文件缺失：Forward 返回非零，运行库异常必须进入该帧 error。
  const std::string missing = ScratchPath("npu_vision_missing") + "/missing.f32";
  VisionWorker worker(BaseConfig("tensor-file:" + missing));
  const auto result = RunFrame(worker, 6000000);
  assert(result && result->frame_valid);
  assert(result->error.find("Forward") != std::string::npos);
  assert(!result->world_valid && !result->pnp.valid && result->npu_detections == 0);
  std::cout << "library and forward failure paths ok: " << result->error << std::endl;
}

void CheckAsyncReplacementAndExposureStaleness() {
  const std::string tensor_path = ScratchPath("npu_vision_async.f32");
  const auto pixels = ProjectPlate(kSmallPlate);
  WriteTensor(tensor_path, BuildTensor({{3, 0, 0.9f, pixels}}));
  VisionWorker worker(BaseConfig("tensor-file:" + tensor_path), true);

  uint64_t latest = 7000000;
  for (int index = 0; index < 60; ++index) {
    auto request = MakeRequest(latest + 20000, BlackImage());
    while (!worker.submit(request)) std::this_thread::yield();
    latest += 20000;
  }
  const auto last = Wait(worker, latest);
  assert(last && last->world_valid);
  // 最后一帧发布后待处理槽为空：提交数 = 完成数 + 被最新替换数。
  const auto snapshot = worker.stats();
  assert(snapshot.submitted == 60);
  assert(snapshot.completed + snapshot.pending_replaced == snapshot.submitted);

  // 曝光时戳晚于查询时刻：过期 future 结果不发布。
  auto future = MakeRequest(latest + 20000, BlackImage());
  while (!worker.submit(future)) std::this_thread::yield();
  WaitForCompleted(worker, snapshot.completed + 1);
  assert(!PollRetry(worker, future.stamp - 1, 1000000));
  assert(worker.stats().future == 1);

  // 曝光时戳早于查询时刻超过时效窗口：按过期丢弃。
  auto stale = MakeRequest(latest + 40000, BlackImage());
  while (!worker.submit(stale)) std::this_thread::yield();
  WaitForCompleted(worker, snapshot.completed + 2);
  assert(!PollRetry(worker, stale.stamp + 101, 100));
  assert(worker.stats().stale == 1);

  // 非递增曝光时戳在 submit 阶段即被拒绝。
  auto older = MakeRequest(latest, BlackImage());
  assert(!worker.submit(older));
  assert(worker.stats().submit_invalid == 1);
  std::cout << "async replacement and exposure staleness ok" << std::endl;
}

void CheckTwoSlotInFlightAndIsolation() {
  const std::string fifo_path = ScratchFifoPath("npu_vision_two_slot_overlap.fifo");
  const std::string trace_path = ScratchPath("npu_vision_two_slot_overlap.trace");
  std::filesystem::remove(fifo_path);
  std::filesystem::remove(trace_path);
  assert(mkfifo(fifo_path.c_str(), 0600) == 0);
  const auto first_tensor = BuildTensor(HeavyCandidates(0.99f));
  const auto second_tensor = BuildTensor(HeavyCandidates(0.61f));
  auto first = MakeRequest(11000000, BlackImage());
  auto second = MakeRequest(11000001, BlackImage());

  const char* previous_trace = std::getenv("NPU_RUNTIME_MOCK_TRACE");
  const std::string previous = previous_trace == nullptr ? std::string() : previous_trace;
  setenv("NPU_RUNTIME_MOCK_TRACE", trace_path.c_str(), 1);
  auto config = BaseConfig("tensor-file:" + fifo_path);
  config.pipeline_slots = 2;
  VisionWorker worker(config, true);

  std::exception_ptr writer_error;
  std::thread writer([&] {
    try {
      WriteTensorFifo(fifo_path, first_tensor);
      assert(WaitForTrace(trace_path, "tensor_ptr", 2));
      WriteTensorFifo(fifo_path, second_tensor);
    } catch (...) {
      writer_error = std::current_exception();
    }
  });

  assert(worker.submit(first));
  assert(WaitForTrace(trace_path, "forward", 1));
  assert(worker.submit(second));
  const auto first_result = Wait(worker, first.stamp);
  const auto second_result = Wait(worker, second.stamp);
  writer.join();
  if (writer_error) std::rethrow_exception(writer_error);
  assert(first_result && second_result);
  assert(first_result->frame_valid && second_result->frame_valid);
  std::cout << "two-slot scores " << first_result->npu_score << ' '
            << second_result->npu_score << std::endl;
  assert(std::abs(first_result->npu_score - 0.99) < 1e-6);
  assert(std::abs(second_result->npu_score - 0.61) < 1e-6);

  auto snapshot = worker.stats();
  assert(TraceCount(trace_path, "register:tensor-file:") >= 2);
  assert(snapshot.max_inflight == 2);
  assert(snapshot.max_ready <= 2);
  // 该计数只在第二帧 beginInfer 时采样 decode_active；调度顺序可使其为 0，即使两槽
  // 已同时占用。host 只验证计数不超过已观察到的在途帧上界，真实重叠时间由板端阶段
  // 时间线验收。
  assert(snapshot.forward_decode_overlap_samples <= snapshot.max_inflight);
  assert(snapshot.fatal == 0);
  std::cout << "two-slot in-flight samples " << snapshot.forward_decode_overlap_samples
            << " of max inflight " << snapshot.max_inflight << std::endl;

  // 快速模型下持续提交，外部仍只有一份 pending；两个槽和 ready 队列不增长。
  const std::string bounded_path = ScratchPath("npu_vision_two_slot_bounded.f32");
  WriteTensor(bounded_path, BuildTensor({{3, 0, 0.9f, ProjectPlate(kSmallPlate)}}));
  auto bounded_config = BaseConfig("tensor-file:" + bounded_path);
  bounded_config.pipeline_slots = 2;
  VisionWorker bounded_worker(bounded_config);
  uint64_t last_stamp = second.stamp;
  for (int index = 0; index < 16; ++index) {
    last_stamp += 1;
    auto request = MakeRequest(last_stamp, BlackImage());
    while (!bounded_worker.submit(request)) std::this_thread::yield();
  }
  assert(Wait(bounded_worker, last_stamp).has_value());
  snapshot = bounded_worker.stats();
  assert(snapshot.max_inflight <= 2 && snapshot.max_ready <= 2);
  assert(snapshot.completed + snapshot.pending_replaced == snapshot.submitted);

  if (previous_trace != nullptr)
    setenv("NPU_RUNTIME_MOCK_TRACE", previous.c_str(), 1);
  else
    unsetenv("NPU_RUNTIME_MOCK_TRACE");
  std::cout << "two-slot in-flight, isolation and bounded queue ok" << std::endl;
}

void CheckTwoSlotErrorFifoAndShutdown() {
  const std::string fifo_path = ScratchFifoPath("npu_vision_two_slot_error.fifo");
  const std::string trace_path = ScratchPath("npu_vision_two_slot_fifo.trace");
  std::filesystem::remove(fifo_path);
  std::filesystem::remove(trace_path);
  assert(mkfifo(fifo_path.c_str(), 0600) == 0);
  const auto first_tensor = BuildTensor(HeavyCandidates(0.99f));
  const auto second_tensor = BuildTensor(HeavyCandidates(0.77f));
  auto good = MakeRequest(12000000, BlackImage());
  auto second_good = MakeRequest(12000001, BlackImage());
  auto invalid = MakeRequest(12000002, BlackImage(320, 160));

  const char* previous_trace = std::getenv("NPU_RUNTIME_MOCK_TRACE");
  const std::string previous = previous_trace == nullptr ? std::string() : previous_trace;
  setenv("NPU_RUNTIME_MOCK_TRACE", trace_path.c_str(), 1);
  auto config = BaseConfig("tensor-file:" + fifo_path);
  config.pipeline_slots = 2;
  {
    VisionWorker worker(config);
    std::exception_ptr writer_error;
    std::thread writer([&] {
      try {
        WriteTensorFifo(fifo_path, first_tensor);
        assert(WaitForTrace(trace_path, "tensor_ptr", 2));
        WriteTensorFifo(fifo_path, second_tensor);
      } catch (...) {
        writer_error = std::current_exception();
      }
    });

    assert(worker.submit(good));
    assert(WaitForTrace(trace_path, "forward", 1));
    assert(worker.submit(second_good));
    assert(WaitForTrace(trace_path, "forward", 2));
    assert(WaitForTrace(trace_path, "tensor_ptr", 4));

    // 该帧在 forward 前失败，无 token；仍排在两个旧成功帧之后。
    assert(worker.submit(invalid));
    WaitForCompleted(worker, 3);
    writer.join();
    if (writer_error) std::rethrow_exception(writer_error);

    // 两个 good 结果可能合法地被后一个成功结果或最终错误结果替换；这里只验证最终
    // FIFO 顺序、错误计数和可消费结果，不假定每个中间结果都能被 poll 到。
    const auto invalid_result = PollRetry(worker, invalid.stamp, 30000000);
    assert(invalid_result && invalid_result->stamp == invalid.stamp);
    assert(invalid_result->frame_valid);
    assert(invalid_result->error == "npu_image_geometry_mismatch");
    const auto snapshot = worker.stats();
    assert(snapshot.submitted == 3 && snapshot.completed == 3);
    assert(snapshot.pending_replaced == 0);
    assert(snapshot.failed == 1 && snapshot.fatal == 0);
  }

  // 新 trace 从零开始，先确认活动 frame 已进入 forward，再立即析构；另有 pending
  // frame 只验证停机优先结束已接受任务，不把“取消 pending”当作活跃任务等待证据。
  const std::string shutdown_tensor_path =
      ScratchPath("npu_vision_two_slot_shutdown.f32");
  const std::string shutdown_trace_path =
      ScratchPath("npu_vision_two_slot_shutdown.trace");
  std::filesystem::remove(shutdown_trace_path);
  WriteTensor(shutdown_tensor_path, BuildTensor(HeavyCandidates(0.93f)));
  setenv("NPU_RUNTIME_MOCK_TRACE", shutdown_trace_path.c_str(), 1);
  auto shutdown_config = BaseConfig("tensor-file:" + shutdown_tensor_path);
  shutdown_config.pipeline_slots = 2;
  auto shutdown_worker = std::make_unique<VisionWorker>(shutdown_config);
  auto active = MakeRequest(13000000, BlackImage());
  auto pending = MakeRequest(13000001, BlackImage());
  assert(shutdown_worker->submit(active));
  assert(WaitForTrace(shutdown_trace_path, "forward", 1));
  assert(shutdown_worker->submit(pending));
  shutdown_worker.reset();

  if (previous_trace != nullptr)
    setenv("NPU_RUNTIME_MOCK_TRACE", previous.c_str(), 1);
  else
    unsetenv("NPU_RUNTIME_MOCK_TRACE");
  std::cout << "two-slot error FIFO and shutdown ok" << std::endl;
}

}  // namespace

int main() {
  std::cout.precision(12);
  CheckBackendParsing();
  CheckConfigValidation();
  CheckSmallPlatePipeline();
  CheckConfiguredVarianceFlowsIntoWorldCovariance();
  CheckLargePlateUsesLargeObjectPoints();
  CheckSelectionAndClassFilter();
  CheckNoTargetAndNoValidPnp();
  CheckGeometryMismatchAndGuideRejection();
  CheckAnchorUniqueness();
  CheckFrameMetadataVerification();
  CheckColorFilter();
  CheckArmorModeControlObservation();
  CheckCpuFrameTiming();
  CheckLibraryAndForwardFailures();
  CheckAsyncReplacementAndExposureStaleness();
  CheckTwoSlotInFlightAndIsolation();
  CheckTwoSlotErrorFifoAndShutdown();
  std::cout << "test_npu_vision passed" << std::endl;
  return 0;
}
