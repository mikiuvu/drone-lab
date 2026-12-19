/**
 * @file types.hpp
 * @brief 七维估计器内部的地图、传感器观测与状态类型。
 * @note 世界坐标 ENU 为东、北、上；机体坐标 FLU 为前、左、上。时间戳均为飞控开机时间 us。
 *       字段后缀 m/rad/mps 分别表示 m/rad/m/s，sigma 表示标准差，quality 为 0..1 的质量值。
 */
#pragma once // 同一编译单元只定义一次这些定位类型。

#include <array>    // ToF 像素和安装外参的定长数组。
#include <cstdint>  // 飞控时间戳和像素有效标记的定宽整数。
#include <limits>   // 用正负无穷表示墙段不限制高度。
#include <memory>   // 估计器共享只读三角网格。
#include <optional> // 区分没有观测与观测值恰好为零。
#include <string>   // 定位模式和融合结果的诊断文本。
#include <vector>   // 墙段数由地图决定。

#include <Eigen/Core> // 位移、速度和七维协方差的向量、矩阵类型。

namespace onboard::localization { // 内部融合类型与对外封装类型分开。
class TerrainMap; // 配置只持有地图指针，不必在此展开地图实现。

constexpr int kTofCellCount = 64; // 每只 ToF 有 8 行 × 8 列像素。
constexpr double kPi = 3.14159265358979323846; // 半圈，rad。

/* ===================== 位姿与地图几何 ===================== */

/**
 * @brief 将有限角度折回 [-π,π]，使跨越角度边界的差值保持连续。
 * @param value 有限角度，单位 rad；调用方应先检查有限性。
 * @return 等价角度，单位 rad。
 */
inline double wrapAngle(double value) {
    while (value > kPi) { // 超过正半圈时，从另一侧绕回。
        value -= 2.0 * kPi; // 只减去整圈，物理朝向不变。
    }
    while (value < -kPi) { // 负方向同样允许输入跨越多圈。
        value += 2.0 * kPi; // 加一整圈，直到进入允许区间。
    }
    return value; // 两端 ±π 均保留。
}

/** @brief ENU 位置 m 与 FLU 到 ENU 的姿态 rad，旋转次序为 Rz(yaw)Ry(pitch)Rx(roll)。 */
struct Pose3 {
    double x_m{0.0};       ///< ENU 东向位置，m。
    double y_m{0.0};       ///< ENU 北向位置，m。
    double z_m{0.0};       ///< ENU 高度，m。
    double roll_rad{0.0};  ///< FLU 绕 X 轴的滚转角，rad。
    double pitch_rad{0.0}; ///< FLU 绕 Y 轴的俯仰角，rad。
    double yaw_rad{0.0};   ///< 绕 ENU 上轴的偏航角，rad。
};

/** @brief 平面地图中的有限墙段，端点和有效高度区间均为 m。 */
struct MapLineSegment {
    Eigen::Vector2d start_m{Eigen::Vector2d::Zero()};         ///< ENU 水平面起点，m。
    Eigen::Vector2d end_m{Eigen::Vector2d::Zero()};           ///< ENU 水平面终点，m。
    double z_min_m{-std::numeric_limits<double>::infinity()}; ///< 最低可观测高度，m。
    double z_max_m{std::numeric_limits<double>::infinity()};  ///< 最高可观测高度，m。
};

/* ===================== 传感器观测 ===================== */

/** @brief ToF 8×8 阵列的 FLU 安装外参；正 pitch_down 绕 Y 轴将前向光轴转向下方。 */
struct TofMount {
    Eigen::Vector3d translation_body_m{Eigen::Vector3d::Zero()}; ///< 机体原点到传感器原点，FLU，m。
    double yaw_rad{0.0};           ///< 安装偏航角，绕机体上轴，rad。
    double roll_rad{0.0};          ///< 安装滚转角，rad。
    double pitch_down_rad{0.0};    ///< 安装俯仰角，正值使光轴向下，rad。
    double horizontal_fov_rad{1.22}; ///< 水平全视场角，rad。
    double vertical_fov_rad{1.22};   ///< 竖直全视场角，rad。
    double min_range_m{0.05};        ///< 可用于地图匹配的最小轴向深度，m。
    double max_range_m{4.0};         ///< 可用于地图匹配的最大轴向深度，m。
};

/**
 * @brief 一个传感器的轴向深度帧。
 * @note 数组按行排列，索引为 row*8+col；深度乘未归一化光学射线得到三维位移，
 *       不是沿单位射线的欧氏距离。valid=0 的像素不参与地图匹配。
 */
struct TofFrame {
    uint64_t time_us{0};   ///< 飞控开机微秒时间。
    int sensor_index{-1}; ///< 安装外参索引，-1 表示无帧。
    std::array<double, kTofCellCount> distance_m{}; ///< 轴向深度，m。
    std::array<uint8_t, kTofCellCount> valid{};      ///< 1 表示测距有效。
};

/** @brief 光流模块输出的 FLU 前向/左向速度 m/s，而非原始像素位移。 */
struct FlowSample {
    uint64_t time_us{0};      ///< 飞控开机微秒时间。
    double vx_body_mps{0.0};  ///< FLU 前向速度，m/s。
    double vy_body_mps{0.0};  ///< FLU 左向速度，m/s。
    double quality{0.0};     ///< 光流质量，范围 [0, 1]。
    double variance_m2s2{0.0}; ///< 两个速度分量共用的测量方差，m²/s²，融合时必须为正。
};

/** @brief 下视距离计算的 ENU 高度，单位 m。 */
struct HeightAssistSample {
    uint64_t time_us{0};  ///< 飞控开机微秒时间。
    double z_world_m{0.0}; ///< ENU 高度，m。
};

/**
 * @brief ENU 加速度中随估计地图航向旋转的分量及其参考航向。
 * @note acceleration_enu_mps2 是参考航向下的完整净加速度；rotating_enu_mps2 是其中由机体比力经
 *       参考航向旋转得到、随估计航向变化的部分（已含 roll/pitch，不含固定世界重力与偏置）。
 *       估计航向相对参考偏转 delta 时，实际净加速度为
 *       acceleration_enu_mps2 + (Rz(delta) - I) * rotating_enu_mps2。
 */
struct YawDependentAcceleration {
    double reference_yaw_rad{0.0}; ///< 比力转入 ENU 当时所用的地图航向，rad。
    Eigen::Vector3d rotating_enu_mps2{Eigen::Vector3d::Zero()}; ///< 参考航向下的 ENU 比力，m/s²。
};

/** @brief 姿态 rad、ENU 平动加速度 m/s² 与绝对气压 hPa，分别用有效标志控制使用。 */
struct ImuSample {
    uint64_t time_us{0}; ///< 飞控开机时间，us。
    bool attitude_valid{false}; ///< 姿态角可用于更新。
    double roll_flu_rad{0.0}; ///< FLU 滚转角，rad。
    double pitch_flu_rad{0.0}; ///< FLU 俯仰角，rad。
    double yaw_enu_rad{0.0}; ///< IMU 的 ENU 偏航角，rad；估计器使用相邻帧的角差。
    bool acceleration_valid{false}; ///< 此帧净加速度可用于预测。
    Eigen::Vector3d acceleration_enu_mps2{Eigen::Vector3d::Zero()}; ///< 去零偏、扣除静止比力后的 ENU 加速度，m/s²。
    // 加速度随估计航向旋转的分量。空表示加速度与估计航向无关（独立 ENU 语义）；提供但含非有限
    // 数据时该条加速度被丢弃并清空耦合，不按独立 ENU 处理。
    std::optional<YawDependentAcceleration> acceleration_yaw_dependence; ///< 需要跟随地图航向转动时提供。
    bool pressure_valid{false}; ///< 该样本是否携带可用气压读数。
    double absolute_pressure_hpa{0.0}; ///< 气压计测得的绝对气压，hPa。
};

/* ===================== 估计器参数与输出 ===================== */

/**
 * @brief 估计器的初值、地图、噪声和时效配置。
 * @note initial_covariance 按 [x,y,z,yaw,vx,vy,vz] 排列；terrain 非空时优先使用三角网格，
 *       否则使用 map_lines。sigma 是标准差，进入滤波前平方为方差。
 */
struct EstimatorConfig {
    Pose3 initial_pose; ///< 预测的初始位置（ENU，m）与姿态（rad）。
    Eigen::Matrix<double, 7, 7> initial_covariance = Eigen::Matrix<double, 7, 7>::Identity(); ///< 初始七维误差协方差。
    std::vector<MapLineSegment> map_lines; ///< 无三维网格时用于匹配的 ENU 墙段。
    std::shared_ptr<const TerrainMap> terrain; ///< 可共享的只读 ENU 三角网格。
    double terrain_range_gate_m{0.35};             ///< 实测与地图轴向深度差门限，m。
    double terrain_plane_gate_m{0.15};             ///< 点到面残差及最终 RMS 门限，m。
    double terrain_max_translation_update_m{0.15}; ///< 一次匹配的 XY 总修正量上限，m。
    double terrain_max_yaw_update_rad{0.10};       ///< 一次匹配的航向总修正量上限，rad。
    std::vector<TofMount> tof_mounts; ///< 按传感器编号存放的 FLU 安装外参。
    uint64_t tof_timeout_us{250000}; ///< ToF 观测允许的最大年龄，us。
    uint64_t height_timeout_us{250000}; ///< 辅助高度保持有效的时长，us。
    double tof_sigma_m{0.035}; ///< ToF 匹配使用的测量标准差，m。
    double height_sigma_m{0.025}; ///< 辅助高度的测量标准差，m。
    double baro_sigma_m{0.30}; ///< 气压换算高度后的测量标准差，m。
    double initial_z_sigma_m{0.50}; ///< ENU 初始高度的标准差下限，m。
    double floor_z_m{0.0}; ///< ENU 地面基准高度，m；平面墙段匹配会跳过贴近地面的回波。
    uint64_t prediction_timeout_us{5000000}; ///< 地图位置参考允许的最长预测时间，us；网格模式还有更短的上限。
    uint64_t flow_timeout_us{500000}; ///< 光流速度参考保持有效的时长，us。
    double flow_xy_covariance_limit{4.0}; ///< 光流支撑 XY 有效性时的 Pxx+Pyy 上限，m²。
    uint64_t initial_xy_prior_timeout_us{4000000}; ///< 启动后初始 XY 先验可参与有效性判断的时间窗，us。
    double initial_xy_prior_xy_variance_limit{0.40}; ///< 初始位置先验的 Pxx+Pyy 上限，m²。
    bool use_baro_fallback{true}; ///< 辅助高度不再新鲜时，是否允许用气压补充高度。
};

/**
 * @brief 自身位置、姿态、速度及定位来源快照。
 * @note 七维状态顺序为 [x,y,z,yaw,vx,vy,vz]，单位为 [m,m,m,rad,m/s,m/s,m/s]。
 *       covariance(i,j) 是两维误差的相关程度，单位为对应状态单位的乘积；对角线为方差，
 *       例如位置 m²、航向 rad²、速度 m²/s²。非对角项使速度测量也能修正相关位置误差。
 *       roll/pitch 由 IMU 提供，不属于这七维；xy_valid 汇总来源，不能代替检查来源标志。
 *       初始位姿属于状态初值，不自动构成有效 XY 量测；没有有效来源时应显示 INITIALIZING。
 */
struct Estimate {
    uint64_t time_us{0}; ///< 状态对应的飞控开机时间，us。
    Pose3 pose; ///< ENU 位置（m）和 FLU 到 ENU 的姿态角（rad）。
    Eigen::Vector3d velocity_enu_mps{Eigen::Vector3d::Zero()}; ///< 东、北、上三个方向的速度，m/s。
    Eigen::Matrix<double, 7, 7> covariance = Eigen::Matrix<double, 7, 7>::Identity(); ///< 七维误差协方差。
    bool initialized{false}; ///< 估计器已载入初值。
    bool xy_valid{false}; ///< 地图、初始先验或光流至少有一种能支撑水平定位。
    bool xy_structural_valid{false}; ///< 地图绝对定位仍然新鲜，且水平误差方差足够小。
    bool initial_xy_prior_valid{false}; ///< 已有 XY 观测，初始先验仍在时间窗内且水平误差方差足够小。
    bool z_valid{false}; ///< 有未过期的辅助高度或气压高度参考。
    bool height_assisted{false}; ///< 有未过期的辅助高度观测。
    bool vz_derived_from_height{false}; ///< 垂直速度来自连续辅助高度的时间差分。
    bool degenerate_geometry{false};    ///< ToF 的 [x,y,yaw] 信息秩不足 3，可与融合接受同时为真。
    bool stale_input{false}; ///< 输入过期标志位；对外封装另行按最近 IMU 时间计算时效。
    bool flow_valid{false}; ///< 光流仍在时间窗内且水平误差方差未超限。
    double position_confidence{0.0}; ///< 协方差评分 exp(-0.5*(Pxx+Pyy))，不是统计概率。
    double xy_uncertainty_m{0.0};    ///< 水平两轴方差之和的平方根 sqrt(Pxx+Pyy)，m。
    std::string localization_mode{"INITIALIZING"}; ///< 当前水平定位所用的来源或等待状态。
};

/** @brief 融合接受、时效、门限和几何诊断；reason 给出具体原因。 */
struct FusionReport {
    bool accepted{false}; ///< 这一观测实际用于更新状态。
    bool stale{false}; ///< 时间戳或帧时效不满足融合条件。
    bool gated{false}; ///< 观测未通过当前融合分支的门限。
    bool degenerate{false}; ///< 观测几何无法同时区分全部待修正方向。
    int inliers{0}; ///< 通过匹配检查、用于拟合的观测数。
    double innovation_norm{0.0}; ///< ToF 为残差 RMS，m；其他来源按对应观测报告。
    std::optional<double> // 不把未计算或非有限的 NIS 写成有效的零。
        innovation_nis; ///< 新息归一化平方（NIS），无量纲；空表示没有有限结果。
    int fit_rank{0};    ///< ToF 最后一次匹配能区分的 [x,y,yaw] 独立方向数。
    double fit_translation_m{0.0}; ///< 截断前的 XY 匹配修正量，m。
    double fit_yaw_rad{0.0};       ///< 截断前的有符号航向匹配修正量，rad。
    double fit_dx_m{0.0};          ///< 截断前的有符号东向修正量，ENU X，m。
    double fit_dy_m{0.0};          ///< 截断前的有符号北向修正量，ENU Y，m。
    int support_initial{0};        ///< 首次成功线性化贡献观测的 (sensor,cell) 数；0 表示未统计。
    int support_retained{0};       ///< 末次线性化仍保留的初次支持数；仅在检查保留门限时统计。
    bool bounded_recovery_requested{false}; ///< 调用方请求在限幅条件下尝试恢复地图定位。
    std::string recovery_gate; ///< 恢复分支的门限诊断。
    std::string reason; ///< 本次接受、等待或拒绝的诊断短语。
};

} // namespace onboard::localization
