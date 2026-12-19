/**
 * @file localization.hpp
 * @brief 机载定位接口：配置地图和传感器，输入观测并读取位姿、速度和有效性。
 * @note ENU 为东、北、上；FLU 为前、左、上。输入和输出使用同一飞控开机时间轴，单位 us。
 */
#pragma once // 同一编译单元只声明一次机载定位接口。

#include <Eigen/Core> // 位移和速度向量、估计器协方差矩阵。
#include <Eigen/Geometry> // FLU 到 ENU 的姿态四元数。

#include <array> // ToF 像素和安装外参的定长数组。
#include <cstdint> // 定宽时间戳和有效标志。
#include <filesystem> // 网格文件路径。
#include <limits> // 正负无穷表示墙段不限制高度。
#include <memory> // 定位实例独占内部状态。
#include <vector> // 墙段数随地图变化。

namespace onboard { // 对外类型隔离内部估计器实现。

/* ===================== 外参与观测输入 ===================== */

constexpr std::size_t kTofCells = 64; // 一只 ToF 的 8 行 × 8 列像素数。
using Covariance7 = Eigen::Matrix<double, 7, 7>; // 状态顺序 [x,y,z,yaw,vx,vy,vz]，单位 [m,m,m,rad,m/s,m/s,m/s]。

/** @brief 传感器相对机体的 FLU 安装位姿，角度单位 rad。 */
struct TofMount {
    Eigen::Vector3d translation_m{Eigen::Vector3d::Zero()}; ///< 机体原点到传感器原点，FLU，m。
    double roll_rad{0};                  ///< 传感器横滚角，rad。
    double pitch_down_rad{0};            ///< 正值令传感器光轴朝下，rad。
    double yaw_rad{0};                   ///< 传感器绕机体上轴的偏航角，rad。
    double horizontal_fov_rad{1.22};     ///< 水平全视场角，rad。
    double vertical_fov_rad{1.22};       ///< 垂直全视场角，rad。
    double min_range_m{0.05};            ///< 融合使用的最小轴向深度，m。
    double max_range_m{4.0};             ///< 融合使用的最大轴向深度，m。
};

/** @brief 按 8×8 行主序存放的 ToF 轴向深度和像素有效性。 */
struct TofFrame {
    uint64_t time_us{0};                        ///< 飞控开机时间，us。
    int sensor_index{-1};                       ///< 安装外参索引，-1 表示无帧。
    std::array<double, kTofCells> distance_m{}; ///< 轴向深度，m。
    std::array<uint8_t, kTofCells> valid{};      ///< 像素通过状态和距离检查时为 1。
};

/** @brief ENU 线段与其可观测高度区间，单位 m。 */
struct MapWall {
    Eigen::Vector2d start{Eigen::Vector2d::Zero()}; ///< 墙面投到 ENU 水平面上的线段起点，m。
    Eigen::Vector2d end{Eigen::Vector2d::Zero()}; ///< 墙面投到 ENU 水平面上的线段终点，m。
    double min_z{-std::numeric_limits<double>::infinity()}; ///< 可见墙面的 ENU 高度下界，m。
    double max_z{std::numeric_limits<double>::infinity()}; ///< 可见墙面的 ENU 高度上界，m。
};

/** @brief 初始点、ENU 地图和 ToF 外参；网格存在时优先于墙段。 */
struct Localization_Init_Config_s {
    Eigen::Vector3d initial_position_m{Eigen::Vector3d::Zero()}; ///< ENU 初始位置，m。
    double initial_yaw_rad{0};                                  ///< ENU 初始偏航角，rad。
    double floor_z_m{0};                                        ///< ENU 地面高度，m。
    Covariance7 initial_covariance{Covariance7::Identity()};      ///< x/y/z/yaw/vx/vy/vz 初始协方差。
    std::filesystem::path terrain;                              ///< 原始网格或紧凑地图路径。
    std::vector<MapWall> walls;                                  ///< 平面地图墙段。
    std::vector<TofMount> mounts;                                ///< 按设备顺序排列的安装外参。
};

/* ===================== 七维估计与生命周期 ===================== */

/** @brief ENU 位姿、速度和协方差；协方差顺序为 x/y/z/yaw/vx/vy/vz。 */
struct Estimate {
    uint64_t time_us{0};                      ///< 飞控开机时间，us。
    Eigen::Vector3d position_m{Eigen::Vector3d::Zero()};     ///< ENU 位置，m。
    Eigen::Vector3d velocity_mps{Eigen::Vector3d::Zero()};   ///< ENU 速度，m/s。
    Eigen::Quaterniond orientation_flu_to_enu{Eigen::Quaterniond::Identity()}; ///< 机体到世界的旋转。
    Covariance7 covariance{Covariance7::Identity()};        ///< x/y/z/yaw/vx/vy/vz 协方差。
    double yaw_rad{0};                       ///< ENU 偏航角，rad。
    bool initialized{false};                 ///< 状态已用配置初始化。
    bool xy_valid{false};                    ///< 水平状态具有有效参考。
    bool structural_valid{false};            ///< 水平状态由有效的地图匹配支撑。
    bool z_valid{false};                     ///< 当前存在有效高度参考。
    bool flow_valid{false};                  ///< 当前存在有效光流速度参考。
    bool stale_input{true};                  ///< IMU 观测缺失或过期。
};

/** @brief 飞控开机时间轴上的 IMU 数据；加速度为机体 FLU 比力。 */
struct InertialSample {
    uint64_t time_us{0}; ///< 飞控开机时间，us。
    Eigen::Vector3d attitude_rpy{Eigen::Vector3d::Zero()}; ///< FLU 滚转、FLU 俯仰与 ENU 偏航，rad。
    Eigen::Vector3d specific_force_flu{Eigen::Vector3d::Zero()}; ///< 加速度计的 FLU 比力，m/s²，静止时仍有向上支撑分量和零偏。
    Eigen::Vector3d angular_rate_flu{Eigen::Vector3d::Zero()}; ///< FLU 三轴角速度，rad/s；封装的预测接口不直接积分它。
    bool attitude_valid{false}; ///< 上游已确认姿态可用。
    bool acceleration_valid{false}; ///< 上游已确认三轴比力可用。
    bool stationary{false}; ///< 上游确认飞机不动，可用有效样本估计加速度零偏。
    bool grounded{false}; ///< 已落地，进入落地速度复位路径。
};

/**
 * @brief 封装地图匹配与七维状态估计，对外采用飞控开机微秒时间。
 * @note 先调用 Init 再输入观测或读取状态；DeInit 后需重新初始化。
 */
class LocalizationInstance {
public: // 定位初始化、更新、读数和释放。
    /** @brief 构造尚未装入地图和估计状态的实例。 */
    LocalizationInstance();
    /** @brief 释放实例及其拥有的内部估计状态。 */
    ~LocalizationInstance();

    /** @brief 加载初始位姿、协方差、可选地图及 ToF 外参，开始一轮新的零偏标定。 */
    void Init(const Localization_Init_Config_s& config);
    /** @brief 接收时间递增的 IMU 样本，更新姿态并在零偏就绪后提供 ENU 净加速度。 */
    void Predict(const InertialSample& imu);
    /** @brief 用指定 ToF 的 8×8 轴向深度和有效像素匹配地图。 */
    void FuseTof(const TofFrame& frame);
    /** @brief 以飞控时间 time_us（us）提交 ENU 辅助高度 height_m（m）。 */
    void FuseHeight(uint64_t time_us, double height_m);
    /** @brief 以飞控时间 time_us（us）提交绝对气压 pressure_hpa（hPa）。 */
    void FusePressure(uint64_t time_us, double pressure_hpa);
    /** @brief 提交 FLU 前向和左向光流速度（m/s）、质量（0～1）及飞控时间（us）。 */
    void FuseFlow(uint64_t time_us, const Eigen::Vector2d& body_velocity_mps, double quality);
    /** @brief 直接重设 ENU 航向及其不确定度；角度和标准差用 rad，时间用 us。 */
    bool AlignYaw(uint64_t time_us, double yaw_enu_rad, double sigma_rad);
    /** @brief 带门限地融合外部 ENU 航向；返回观测是否被接受。 */
    bool FuseYaw(uint64_t time_us, double yaw_enu_rad, double sigma_rad, // 飞控时间 us，航向与标准差 rad。
                 double gate_rad, double max_step_rad); // 角差接受门限及单次修正上限，rad。
    /** @brief 将预测推进到 now_us（飞控开机时间，us），并返回当前状态快照。 */
    Estimate Task(uint64_t now_us);
    /** @brief 返回 FLU 加速度零偏是否已经攒够 60 个有效静止样本。 */
    bool BiasReady() const;
    /** @brief 释放地图和估计状态；下次使用前重新调用 Init。 */
    void DeInit();

private: // 传感器适配及滤波细节不暴露给调用方。
    struct State; ///< 估计器、最近的 IMU 时间和零偏标定状态。
    std::unique_ptr<State> state_; ///< Init 创建、DeInit 释放的实例状态。
};

}
