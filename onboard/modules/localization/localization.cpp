/**
 * @file localization.cpp
 * @brief 把飞控传感器观测送进七维估计器，并输出机体在地图中的状态。
 * @note 起飞前保持静止以标定加速度零偏。标定后才把机体系比力转成可积分的 ENU 净加速度。
 */
#include "localization.hpp" // 对外配置、观测和状态。

#include "estimator.hpp" // 七维状态的预测和传感器融合。
#include "terrain.hpp" // 原始网格和预构建 .rmtmap 的加载入口。

#include <cmath> // 检查航向观测的标准差是否有限。

namespace onboard { // 实现机载定位接口。
namespace { // 坐标转换和静止标定常量不对外暴露。

/* ===================== 惯性输入和误差状态 ===================== */

constexpr double kGravity = 9.80665; // 标准重力大小，m/s²；静止时支撑产生同样大小、方向朝上的比力。
constexpr unsigned kBiasSamples = 60; // 一次标定需要攒够的有效静止帧数。

/** @brief 由三个姿态角（rad）组成从机体 FLU 到世界 ENU 的四元数。 */
Eigen::Quaterniond orientation(double roll, double pitch, double yaw) {
    return Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) * // 对向量的作用从右至左；最后绕世界上轴改航向。
           Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) * // 绕 Y 轴加上俯仰。
           Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()); // 最先绕 X 轴加上横滚。
}

}

/** @brief 估计器和每个定位实例独立维护的启动标定状态。 */
struct LocalizationInstance::State {
    explicit State(localization::EstimatorConfig config) : estimator(std::move(config)) {} // 接管配置；零偏与时间从默认值开始。

    localization::Estimator estimator; ///< 七维位置、航向、速度及误差协方差。
    uint64_t last_imu_us{0}; ///< 最近一次接收的 IMU 飞控开机时间，us；0 表示无样本。
    unsigned bias_samples{0}; ///< 当前标定已纳入平均的有效静止帧数。
    Eigen::Vector3d bias_flu{Eigen::Vector3d::Zero()}; ///< FLU 三轴加速度零偏的平均值，m/s²。
};

/* ===================== 初始化与惯性预测 ===================== */

LocalizationInstance::LocalizationInstance() = default; // 构造时不读地图，等 Init 提供配置。
LocalizationInstance::~LocalizationInstance() = default; // 智能指针自动销毁内部状态。

// 将对外配置映射为内部结构，地图加载完成后再替换实例。
void LocalizationInstance::Init(const Localization_Init_Config_s& config) {
    localization::EstimatorConfig estimator; // 未从外部传入的融合门限沿用内置默认值。
    estimator.initial_pose.x_m = config.initial_position_m.x(); // ENU 东向起点，m。
    estimator.initial_pose.y_m = config.initial_position_m.y(); // ENU 北向起点，m。
    estimator.initial_pose.z_m = config.initial_position_m.z(); // ENU 向上起点，m。
    estimator.initial_pose.yaw_rad = config.initial_yaw_rad; // 地图中的初始航向，rad。
    estimator.initial_covariance = config.initial_covariance; // 初始位置、航向和速度的不确定度。
    estimator.floor_z_m = config.floor_z_m; // 平面墙段匹配用来排除地面附近的回波，ENU，m。
    for (const auto& wall : config.walls) { // 保留没有三维网格时可用的墙段地图。
        estimator.map_lines.push_back({wall.start, wall.end, wall.min_z, wall.max_z}); // ENU 水平线段和可见高度，m。
    }
    estimator.tof_mounts.reserve(config.mounts.size());
    for (const auto& mount : config.mounts) {
        auto& output = estimator.tof_mounts.emplace_back(); // 保留安装外参与设备的索引对应关系。
        output.translation_body_m = mount.translation_m; // 射线起点相对机体原点的位置（FLU，m）。
        output.roll_rad = mount.roll_rad; // 阵列安装滚转角，rad。
        output.pitch_down_rad = mount.pitch_down_rad; // 光轴朝下为正，rad。
        output.yaw_rad = mount.yaw_rad; // 光轴相对机体的偏航角，rad。
        output.horizontal_fov_rad = mount.horizontal_fov_rad; // 用水平全视场角展开八列射线，rad。
        output.vertical_fov_rad = mount.vertical_fov_rad; // 用竖直全视场角展开八行射线，rad。
        output.min_range_m = mount.min_range_m; // 近端可用于地图匹配的轴向深度，m。
        output.max_range_m = mount.max_range_m; // 远端可用于地图匹配的轴向深度，m。
    }
    if (!config.terrain.empty()) { // 配置网格时，估计器优先用网格而不是平面墙段。
        estimator.terrain = localization::TerrainMap::load(config.terrain); // 文件头决定读现成的树还是从顶点建树。
    }
    state_ = std::make_unique<State>(std::move(estimator)); // 新实例状态从零开始积攒静止帧。
}

// 静止时加速度计测到的是向上支撑产生的比力，再叠加芯片零偏，并不直接输出零。
void LocalizationInstance::Predict(const InertialSample& imu) {
    if (imu.time_us <= state_->last_imu_us) { // 重复或倒序的帧不能再次积分，也不能多算一次静止样本。
        return; // 保留现有姿态、标定进度和时间。
    }
    state_->last_imu_us = imu.time_us; // 记录最新帧时间，状态发布时用它判断 IMU 时效。
    localization::ImuSample sample; // 默认不提供可积分的加速度。
    sample.time_us = imu.time_us; // 滤波器和标定共用飞控时间，us。
    sample.attitude_valid = imu.attitude_valid && imu.attitude_rpy.allFinite(); // 数据源标志有效且三轴角均有限才允许用。
    sample.roll_flu_rad = imu.attitude_rpy.x(); // FLU 滚转角，rad。
    sample.pitch_flu_rad = imu.attitude_rpy.y(); // FLU 俯仰角，rad。
    sample.yaw_enu_rad = imu.attitude_rpy.z(); // 飞控航向，rad；估计器使用帧间变化，不拿它覆盖地图航向。
    if (sample.attitude_valid && imu.acceleration_valid && imu.specific_force_flu.allFinite()) { // 旋转和比力都有效才能标定或去重力。
        const auto attitude = orientation(sample.roll_flu_rad, sample.pitch_flu_rad, // 保留飞控给出的滚转和俯仰。
                                          state_->estimator.yawAfterImu(sample)); // 用纳入本帧航向增量后的地图航向确定 ENU 方向。
        const Eigen::Vector3d gravity = Eigen::Vector3d::UnitZ() * kGravity; // 此变量是静止时向上的比力参考 (+9.80665 m/s²)，不是向下的重力加速度。
        // 起飞前保持静止，平均 60 个有效样本；有效运动帧会打断未完成的标定。
        if (imu.stationary && !BiasReady()) { // 只在静止且还没攒够样本时更新零偏。
            const Eigen::Vector3d bias = imu.specific_force_flu - attitude.conjugate() * gravity; // 用逆旋转把向上参考转回 FLU，量测减去它才是芯片偏差。
            state_->bias_flu += (bias - state_->bias_flu) / ++state_->bias_samples; // 第 n 帧只补上（新读数－旧均值）/n，不必保存全部样本。
        } else if (!imu.stationary && !BiasReady()) { // 有效帧确认已动，不能拼接这前后的静止数据。
            state_->bias_flu.setZero(); // 丢弃尚未收齐样本算出的暂存均值。
            state_->bias_samples = 0; // 下一次静止从第 1 帧重算。
        }
        if (BiasReady() && !imu.stationary) { // 校准完成后，只有运动时才提供净加速度给预测器。
            const Eigen::Vector3d rotating = attitude * (imu.specific_force_flu - state_->bias_flu); // 先在 FLU 扣除零偏，再把校正后的比力转到 ENU。
            sample.acceleration_enu_mps2 = rotating - gravity; // 减去静止时也会量到的向上分量，得到真正改变 ENU 速度的加速度，m/s²。
            sample.acceleration_yaw_dependence = localization::YawDependentAcceleration{ // 保留会随地图航向重转的分量；竖直重力参考固定在 ENU。
                state_->estimator.yawAfterImu(sample), rotating}; // 记录当前地图航向和这一航向下的 ENU 比力。
            sample.acceleration_valid = true; // 净加速度和航向关联信息已填好，可以参与预测。
        }
    }
    state_->estimator.predict(sample); // 即使没有可用加速度，也把时序和合格的姿态送入估计器。
    if (imu.grounded) { // 落地标志独立于静止标定标志。
        state_->estimator.resetInertialVelocityWhileLanded(); // 落地后复位惯性速度，免得残留速度继续推着位置走。
    }
}

/* ===================== 测量更新与状态发布 ===================== */

void LocalizationInstance::FuseTof(const TofFrame& frame) { // 将一台 ToF 的阵列帧交给地图匹配。
    state_->estimator.fuseTof({frame.time_us, frame.sensor_index, frame.distance_m, frame.valid}); // 保留编号、轴向深度（m）和逐像素有效性。
}

void LocalizationInstance::FuseHeight(uint64_t time_us, double height_m) { // 辅助模块已经换算好 ENU 高度。
    state_->estimator.fuseHeightAssist({time_us, height_m}); // 时间用 us，高度用 m。
}

void LocalizationInstance::FusePressure(uint64_t time_us, double pressure_hpa) { // 将绝对气压交给气压高度分支。
    localization::ImuSample sample; // 借用同一种样本格式，但不提供姿态和比力。
    sample.time_us = time_us; // 气压采样对应的飞控时间，us。
    sample.pressure_valid = true; // 指明该样本携带气压；数值合法性由估计器检查。
    sample.absolute_pressure_hpa = pressure_hpa; // 输入是 hPa，不是已换算的高度。
    state_->estimator.fuseBaroPressure(sample); // 使用气压参考换算相对高度并判断是否融合。
}

void LocalizationInstance::FuseFlow(uint64_t time_us, const Eigen::Vector2d& velocity, double quality) { // 输入已换算为 FLU 水平速度。
    state_->estimator.fuseOpticalFlow({time_us, velocity.x(), velocity.y(), quality, 0.09}); // 前向、左向速度用 m/s，两轴共用 0.09 m²/s² 的测量方差。
}

bool LocalizationInstance::AlignYaw(uint64_t time_us, double yaw_enu_rad, double sigma_rad) { // 用已知 ENU 航向直接对齐估计器。
    if (!state_ || !std::isfinite(sigma_rad) || sigma_rad <= 0.0) { // 对齐前必须有实例状态和有效的正标准差。
        return false; // 拒绝不合法的对齐输入。
    }
    return state_->estimator.resetYaw(time_us, yaw_enu_rad, sigma_rad * sigma_rad); // 重置接口用方差 rad²，先对标准差平方。
}

bool LocalizationInstance::FuseYaw(uint64_t time_us, double yaw_enu_rad, double sigma_rad, // 外部航向及标准差，rad。
                                   double gate_rad, double max_step_rad) { // 门限和单次修正上限，rad。
    if (!state_) { // 航向融合依赖已初始化的估计状态。
        return false; // 未初始化时不接受观测。
    }
    return state_->estimator.fuseYaw(time_us, yaw_enu_rad, sigma_rad, gate_rad, max_step_rad).accepted; // 封装只向调用者返回是否接受。
}

Estimate LocalizationInstance::Task(uint64_t now_us) { // 在调用者指定的时间生成状态快照。
    state_->estimator.advanceTo(now_us); // 两帧观测之间也可以把预测推进到当前飞控时刻。
    const auto source = state_->estimator.estimate(); // 取得内部估计，并按当前时效计算各来源的有效性。
    Estimate estimate; // 只发布对外接口定义的字段。
    estimate.time_us = source.time_us; // 使用估计器的实际状态时间，us。
    estimate.position_m = {source.pose.x_m, source.pose.y_m, source.pose.z_m}; // ENU 三轴位置，m。
    estimate.velocity_mps = source.velocity_enu_mps; // ENU 三轴速度，m/s。
    estimate.yaw_rad = source.pose.yaw_rad; // 地图航向，rad。
    estimate.orientation_flu_to_enu = orientation(source.pose.roll_rad, source.pose.pitch_rad, source.pose.yaw_rad); // 组合 IMU 横滚、俯仰和估计航向。
    estimate.covariance = source.covariance; // 保留七维误差规模及各维之间的关联。
    estimate.initialized = source.initialized; // 初值已载入，与是否有外部定位参考分开。
    estimate.xy_valid = source.xy_valid; // 汇总水平定位参考有效性。
    estimate.structural_valid = source.xy_structural_valid; // 单独标记地图匹配是否支撑 XY。
    estimate.z_valid = source.z_valid; // 高度是否有新鲜的辅助或气压参考。
    estimate.flow_valid = source.flow_valid; // 光流是否仍能支撑水平状态。
    estimate.stale_input = !state_->last_imu_us || // 一帧 IMU 都没收到也算输入过期。
                           (now_us >= state_->last_imu_us && now_us - state_->last_imu_us > 250000); // 先比较时间顺序再做无符号减法；超过 250 ms 标记过期。
    return estimate; // 返回独立快照，下次预测不会改动这次的结果。
}

bool LocalizationInstance::BiasReady() const { // 检查是否可以使用已标定的 FLU 零偏。
    return state_->bias_samples >= kBiasSamples; // 有效静止样本达到 60 帧时就绪。
}

void LocalizationInstance::DeInit() { // 结束当前定位及标定周期。
    state_.reset(); // 释放滤波器并放开它持有的地图；再次使用须调用 Init。
}

}
