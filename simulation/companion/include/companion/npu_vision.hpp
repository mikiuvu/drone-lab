/**
 * @file npu_vision.hpp
 * @brief NPU 装甲检测的显式相机几何、外参、类别关联配置，以及单帧 PnP 到世界观测的映射。
 * @note 本模块不提供默认标定：内参、畸变、对象点、外参、位置测量方差与物理点定义都必须由
 *       调用方显式给出。过程图像尺寸与内参必须与配置一致，否则不产生任何位置。
 */
#pragma once

#include "companion/rm_auto_aim.hpp"
#include "companion/types.hpp"
#include "companion/vision.hpp"
#include "npu_armor_detector.hpp"

#include <Eigen/Core>
#include <array>
#ifdef COMPANION_DEFER_TEST_HOOKS
#include <cstdint>
#include <functional>
#endif
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <vector>

namespace companion {

/** @brief 未指定的己方颜色；validateNpuVisionConfig 拒绝该值，避免缺字段时静默保留双方目标。 */
constexpr drone_sim::research::ArmorSelfColor kArmorSelfColorUnspecified =
    static_cast<drone_sim::research::ArmorSelfColor>(-1);

/**
 * @brief NPU 装甲视觉配置。
 * @note width/height 为过程图像尺寸 px，必须等于送入检测的 PPM 尺寸。
 *       fx_px/fy_px/cx_px/cy_px 为像素内参，distortion 为 Brown-Conrady 5 参数
 *       (k1,k2,p1,p2,k3)。
 *       small_object_points_m/large_object_points_m 各 4 个板平面对象点，单位 m，z 必须为 0，
 *       顺序与 armorPlateCornersInProjectOrder 的输出（左下、左上、右上、右下）一致。
 *       对象点坐标原点就是 PnP 返回、并被跟踪使用的参考点，必须与目标参考点定义一致；
 *       object_points_definition 记录该物理点定义，随配置一起保留。
 *       camera_to_body_rotation/translation_m 为相机系（右、下、前）到机体系（前、左、上）的
 *       显式外参，旋转为 3×3 正交矩阵且行列式为 +1。
 *       position_variance_m2 是该位置测量的显式方差 m²，必须为正有限值，不沿用其它来源的默认值。
 *       allowed_class_ids 为允许参与 PnP 的类别集合，空表示不按类别筛选；anchor_class_id 为
 *       静态地标关联使用的类别，-1 表示未指定。
 *       decode.my_color 必须显式给出（0 我方红、1 我方蓝、2 明确选择保留双方用于回放）；
 *       默认 kArmorSelfColorUnspecified 会被校验拒绝，缺字段不自动沿用离线演示的 both。
 *       pipeline_slots 为常驻检测器槽数：1 使用原有单线程链路，2 使用两个独立检测器、一个
 *       前向线程和一个解码/PnP 线程；两种取值下都只保留一份外部待处理帧。
 *       defer_decode_until_next_forward 为 false 时保持原有双槽调度；为 true 时，若下一帧已在
 *       内存且存在空闲槽，上一帧 decode/PnP 延后到下一帧预处理完成、SDK forward 前。
 *       最后一帧、无空闲槽及文件加载等路径立即解码。
 */
struct NpuVisionConfig {
  std::string model_path;
  std::string library_path{"libcviruntime.so"};
  drone_sim::research::ArmorDecodeOptions decode{
      drone_sim::research::kArmorFeatureCount, drone_sim::research::kArmorCandidateCount,
      drone_sim::research::kArmorDefaultScoreThreshold,
      drone_sim::research::kArmorDefaultNmsThreshold, kArmorSelfColorUnspecified, 0};
  int width{0}, height{0};
  double fx_px{0.0}, fy_px{0.0}, cx_px{0.0}, cy_px{0.0};
  std::array<double, 5> distortion{0.0, 0.0, 0.0, 0.0, 0.0};
  std::array<Eigen::Vector3d, 4> small_object_points_m{
      Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
      Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()};
  std::array<Eigen::Vector3d, 4> large_object_points_m{
      Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
      Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()};
  std::string object_points_definition;
  Eigen::Matrix3d camera_to_body_rotation{Eigen::Matrix3d::Zero()};
  Eigen::Vector3d camera_to_body_translation_m{Eigen::Vector3d::Zero()};
  double position_variance_m2{0.0};
  std::vector<int> allowed_class_ids;
  int anchor_class_id{-1};
  int pipeline_slots{1};
  bool defer_decode_until_next_forward{false};
#ifdef COMPANION_DEFER_TEST_HOOKS
  int test_decode_delay_ms{0};
  int test_throw_decode_sequence{-1};
  int test_defer_arm_delay_ms{0};
  bool test_throw_after_defer_arm{false};
  std::uint64_t test_pause_decode_wait_sequence{0};
  std::function<void()> test_after_defer_arm;
  std::function<void()> test_before_decode_wait;
  std::function<void()> test_before_defer_release;
  std::function<void()> test_after_unlocked_defer_release;
  bool test_unlocked_defer_release{false};
#endif
};

/**
 * @brief 校验 NPU 视觉配置。
 * @throw std::invalid_argument 路径为空、尺寸非正、内参/畸变非有限或焦距非正、对象点非有限或
 *        不在 z=0 平面或非凸非退化、物理点定义为空、旋转非正交或行列式不为 +1、平移非有限、
 *        位置方差不正、阈值不在 [0,1]、颜色枚举非法、类别编号越界，或 anchor 类别未列入
 *        allowed_class_ids，或 pipeline_slots 不是 1/2。
 */
void validateNpuVisionConfig(const NpuVisionConfig& config);

/**
 * @brief 解析 companion.vision.npu 配置节点。
 * @param node JSON 对象；model_path、width、height、fx_px、fy_px、cx_px、cy_px、distortion、
 *        small_object_points_m、large_object_points_m、object_points_definition、
 *        camera_to_body_rotation、camera_to_body_translation_m、position_variance_m2 必须显式给出。
 *        my_color 必须显式给出；library_path、score_threshold、nms_threshold、
 *        allowed_class_ids、anchor_class_id、pipeline_slots、
 *        defer_decode_until_next_forward 可选。
 * @throw std::invalid_argument 字段缺失、类型或长度不符，或校验失败。
 */
NpuVisionConfig parseNpuVisionConfig(const nlohmann::json& node);

/** @brief 单帧 NPU 检测映射到项目点序 PnP 的结果。 */
struct NpuArmorPose {
  bool pnp_valid{false};
  int selected_class_id{-1}, selected_color_id{-1}, selected_size{-1};
  double selected_score{0.0};
  RmArmorDetection pnp;
  Eigen::Vector3d position_body_m{Eigen::Vector3d::Zero()};
};

/**
 * @brief 按置信度稳定降序遍历候选，取最高分的有效 PnP。
 * @param detections 解码候选；调用方无需预先排序。
 * @param config 类别筛选、对象点、内参与畸变配置。
 * @return 选中候选的 PnP 与显式外参下的机体系位置；没有通过筛选的有效解时 pnp_valid=false，
 *         其余字段保持默认值。
 * @note 按检测的 size 选择 small/large 对象点；对象点顺序为项目点序。
 */
NpuArmorPose selectNpuArmorPose(
    const std::vector<drone_sim::research::ArmorDetection>& detections,
    const NpuVisionConfig& config);

/**
 * @brief 相机系位置经显式外参到世界系，并给出对曝光状态 [x,y,z,yaw] 的 3×4 雅可比。
 * @param position_camera_m 板参考点在相机系（右、下、前）的位置 m。
 * @param config 提供 camera_to_body 外参。
 * @param pose 曝光时刻的世界位姿。
 * @return 世界位置与雅可比；平移雅可比为单位矩阵，偏航雅可比为 Z×(世界位移)。
 *         任一输入非有限时返回 nullopt。
 */
std::optional<WorldPointProjection> npuArmorWorldProjection(
    const Eigen::Vector3d& position_camera_m, const NpuVisionConfig& config, const Pose3& pose);

/**
 * @brief 由缓存的世界目标与当前估计位姿生成装甲模式的控制观测。
 * @param world_target_m 有效曝光时刻板参考点的世界位置 m（ENU）。
 * @param current_position_m 当前估计的世界位置 m（ENU）。
 * @param yaw_rad 当前估计航向 rad。
 * @param confidence 该帧置信度，仅用于展示。
 * @return 前向深度为世界位移在仅偏航水平机体系下的前向分量（body.x）；任一分量非有限或前向
 *         分量 <=0 时返回默认无效观测。
 * @note 世界位移只绕航向旋转到水平机体系，不叠加横滚/俯仰；偏航误差为 atan2(左,前)（左为正），
 *       竖向误差为 atan2(世界高度差,前)（上为正）。机体系速度参考按 PX4 MAV_FRAME_BODY_NED
 *       只绕航向旋转、垂向直接传递，因此机身倾斜不得混入竖向误差。
 */
ArmorObservation npuArmorControlObservation(const Eigen::Vector3d& world_target_m,
                                            const Eigen::Vector3d& current_position_m,
                                            double yaw_rad, double confidence);

}  // namespace companion
