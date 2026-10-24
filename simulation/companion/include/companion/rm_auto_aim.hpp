#pragma once

#include <array>
#include <limits>
#include <vector>

#include "companion/types.hpp"

namespace companion {

/**
 * @brief 装甲板位姿结果；位置为相机右、下、前坐标，单位 m。
 * @note detectRmArmor 只处理蓝色灯条，solveRmArmorCorners 不限制颜色。
 *       position_camera_m 是对象坐标系原点在相机坐标下的位置：detectRmArmor 的对象原点在
 *       板中心，solveRmArmorCorners 的对象原点由调用方的 object_points_m 决定。
 *       corners 对 detectRmArmor 是灯条中心线端点，顺序为左下、左上、右上、右下；
 *       solveRmArmorCorners 按输入像素顺序原样回填。
 */
struct RmArmorDetection {
  bool valid{false};
  Eigen::Vector3d position_camera_m{Eigen::Vector3d::Zero()};
  double reprojection_error_px{std::numeric_limits<double>::infinity()};
  std::array<Eigen::Vector2d, 4> corners{
      Eigen::Vector2d::Zero(), Eigen::Vector2d::Zero(),
      Eigen::Vector2d::Zero(), Eigen::Vector2d::Zero()};
};

/**
 * @brief 从 RGB 蓝色灯条的四角求 IPPE PnP，相机内参使用 fx_px/fy_px/cx_px/cy_px。
 * @param camera strip_center_separation_m 为两条灯条的真实中心间距 m。
 * @param strip_height_m 灯条中心线的真实端点间距 m。
 * @return 装甲板中心相对相机的位置及四角重投影 RMS px；失败时 valid=false。
 * @note 输入应为无畸变针孔图像；畸变系数为零。头文件不依赖 OpenCV。
 */
RmArmorDetection detectRmArmor(const PpmImage& image, const CameraConfig& camera,
                               double strip_height_m = 0.055,
                               double bottom_separation_m = 0.0);
/** @brief 使用固定 PnP 蓝色门限的预分类前景并接管掩码存储。
 * @note 非零表示前景；尺寸须等于图像像素数，否则返回无效检测。
 */
RmArmorDetection detectRmArmor(const PpmImage& image,const CameraConfig& camera,
    double strip_height_m,double bottom_separation_m,std::vector<uint8_t> mask);

/**
 * @brief 四角 PnP 的相机参数、平面对象点与畸变系数。
 * @note 像素与对象点逐点对应：第 i 个像素与第 i 个对象点描述同一物理点。本结构不识别
 *       点的物理含义，也不重排顺序；模型点序到对象点序的映射由调用方给出。
 *       object_points_m 为板平面对象点，单位 m，z 必须为 0（允许 |z| ≤ 1e-9 m 的数值误差）；
 *       默认全零表示未提供几何，将被拒绝。
 *       distortion 为 Brown-Conrady 5 参数 (k1,k2,p1,p2,k3)；全零表示无畸变。
 */
struct RmCornerPnpConfig {
  CameraConfig camera;  // 使用 fx_px/fy_px/cx_px/cy_px
  std::array<Eigen::Vector3d, 4> object_points_m{
      Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
      Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()};
  std::array<double, 5> distortion{0.0, 0.0, 0.0, 0.0, 0.0};
};

/**
 * @brief 由四个原图像素点与对应平面对象点求 IPPE PnP。
 * @param pixels_px 四个原图像素点，顺序与 config.object_points_m 一一对应。
 * @param config 相机内参、对象点与畸变系数；图像未去畸变时传入真实标定畸变，已去畸变
 *        图像传入匹配的新内参与全零畸变，本接口不推断图像状态。
 * @return 对象坐标系原点在相机坐标（右、下、前）的位置 m 与四角重投影 RMS px；corners
 *         按输入顺序原样回填。需要板中心位置的调用方须以板中心为对象坐标系原点。任一
 *         输入非法、几何退化、无正深度解或 RMS 超过 3 px 时 valid=false，不抛出异常。
 * @note 头文件不依赖 OpenCV。
 */
RmArmorDetection solveRmArmorCorners(const std::array<Eigen::Vector2d, 4>& pixels_px,
                                     const RmCornerPnpConfig& config);

}  // namespace companion
