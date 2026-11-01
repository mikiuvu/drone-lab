/** @file vision_worker.hpp
 * @brief 独立处理图像，保留一份执行任务和一份最新待处理帧。
 */
#pragma once
#include "companion/vision.hpp"
#include "companion/rm_auto_aim.hpp"
#ifdef COMPANION_WITH_CVI_NPU
#include "companion/npu_vision.hpp"
#endif
#include <memory>

namespace companion {
enum class GuideMode { Disabled, Fallback, Always };
/** @brief 视觉后端选择；cvi_npu 需要 COMPANION_WITH_CVI_NPU 构建。 */
enum class VisionBackend { Cpu, CviNpu };
/** @brief 解析 companion.vision.backend；"cpu" 与 "cvi_npu" 之外抛出 std::invalid_argument。 */
VisionBackend parseVisionBackend(const std::string& name);
/** @brief 本构建是否编入 CVI NPU 后端。 */
constexpr bool visionNpuCompiled() {
#ifdef COMPANION_WITH_CVI_NPU
  return true;
#else
  return false;
#endif
}
struct VisionRequest {
  uint64_t stamp{0}, sequence{0};
  std::shared_ptr<const PpmImage> image, guide_image;
  std::string image_path;
  bool verify_metadata{true}, pixel{true}, pnp{true}, pose_valid{false};
  CameraConfig camera;
  ArmorDetectionConfig detection;
  double strip_height_m{.055}, bottom_separation_m{0}, camera_forward_m{.052};
  Pose3 exposure_pose;
  Eigen::Matrix4d exposure_covariance{Eigen::Matrix4d::Zero()}; // [x,y,z,yaw]；零矩阵用于精确位姿输入。
  double pnp_variance_m2{.0009},guide_variance_m2{.0064};
  GuideMode guide_mode{GuideMode::Disabled};
  double guide_x_px{0}, guide_y_px{0}, guide_radius_px{0};
  Eigen::Vector3d guide_center{Eigen::Vector3d::Zero()}, guide_offset{Eigen::Vector3d::Zero()};
  double guide_y_gate_m{std::numeric_limits<double>::infinity()};
  double guide_z_gate_m{std::numeric_limits<double>::infinity()};
};
struct VisionResult {
  uint64_t stamp{0}, sequence{0};
  bool frame_valid{false}, world_valid{false}, green{false}, green_ran{false};
  ArmorObservation pixel;
  RmArmorDetection pnp;
  GuideObservation guide;
  // 板参考点经显式外参换算后的机体系位置 m；CPU 路径沿用原有相机对齐算术。
  Eigen::Vector3d pnp_body_m{Eigen::Vector3d::Zero()};
  Eigen::Vector3d world{Eigen::Vector3d::Zero()};
  Eigen::Matrix3d world_covariance{Eigen::Matrix3d::Zero()}; // world_valid 时为完整世界位置观测协方差，m²。
  bool npu{false}; // 本帧由 NPU 后端产生
  // preprocess/forward/output_copy/decode 阶段耗时 ms，仅 NPU 后端填写。-1 表示本帧没有可用的
  // 适配层计时（前置拒绝，或适配层抛出不返回部分计时），不代表对应阶段没有执行。
  std::array<double, 4> npu_stage_ms{-1, -1, -1, -1};
  // 候选筛选与 PnP 解算、world 投影与协方差耗时 ms；-1 表示本帧没有执行该步。
  double npu_pnp_ms{-1.0}, npu_world_ms{-1.0};
  // 本帧完整处理耗时 ms，取自同一帧的 Completed.compute_ms，不是主线程 stats 估算。
  double compute_ms{-1.0};
  int npu_detections{0}; // 实际解码候选数
  int npu_class_id{-1}, npu_color_id{-1}, npu_size{-1};
  double npu_score{0.0};
  // 该帧的静态地标关联唯一：anchor 类别恰好一个候选，且被选中的就是它。
  bool npu_anchor_unique{false};
  std::string error;
};
struct VisionStageStats {
  std::vector<double> milliseconds;
  uint64_t accepted{0}, rejected{0};
};
struct VisionWorkerStats {
  uint64_t submitted{0}, completed{0}, pending_replaced{0}, result_replaced{0};
  uint64_t submit_invalid{0}, submit_busy{0}, submit_stopped{0}, poll_busy{0};
  uint64_t stale{0}, future{0}, failed{0}, fatal{0};
  // 此处统计占用槽/在途帧，不表示 NPU 硬件利用率。单槽 NPU 取到任务后 max_inflight 至少为 1，
  // max_ready 仍为 0；overlap_samples 只统计 beginInfer 启动时解码线程仍活跃的次数，不表示
  // 重叠时长。
  uint64_t max_inflight{0}, max_ready{0}, forward_decode_overlap_samples{0};
  std::string fatal_error;
  int worker_nice{-1};
  double last_compute_ms{0}, max_compute_ms{0};
  std::array<VisionStageStats, 3> stages;
};
/** @brief submit/poll/stats 由同一控制线程调用；图像和检测配置在任务内保持不变。
 * @note submit/poll 只尝试消息锁。stats 用于停止测量后的统计快照。
 *       poll 以曝光时间检查时效；完成时间不替换曝光时间。
 */
class VisionWorker {
 public:
  explicit VisionWorker(bool asynchronous = true, bool record_timings = false);
#ifdef COMPANION_WITH_CVI_NPU
  /** @brief NPU 后端：构造时在调用线程加载一个或两个模型。
   * @note pipeline_slots=1 保留原有单 worker 串行链路；pipeline_slots=2 使用两个独立检测器，
   *       由一个线程串行执行 SDK 同步 forward，另一个线程执行 decode/PnP。两种模式都固定使用
   *       异步提交，submit/poll 不执行加载或推理。
   */
  explicit VisionWorker(const NpuVisionConfig& config, bool record_timings = false);
#endif
  ~VisionWorker();
  VisionWorker(const VisionWorker&) = delete;
  VisionWorker& operator=(const VisionWorker&) = delete;
  bool submit(VisionRequest request);
  std::optional<VisionResult> poll(uint64_t now, uint64_t timeout);
  VisionWorkerStats stats() const;
 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
  uint64_t last_submitted_{0}, last_published_{0};
  uint64_t submit_invalid_{0}, submit_busy_{0}, submit_stopped_{0}, poll_busy_{0};
};
}  // namespace companion
