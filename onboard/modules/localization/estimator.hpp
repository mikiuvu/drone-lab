/**
 * @file estimator.hpp
 * @brief 用七维扩展卡尔曼滤波器（EKF）融合惯导、ToF、光流、气压和视觉航向。
 * @note 世界坐标为东、北、上（ENU），状态行列下标固定如下：
 *         0：东向位置 x（m）        1：北向位置 y（m）        2：高度 z（m）
 *         3：偏航角 yaw（rad）     4：东向速度 vx（m/s）    5：北向速度 vy（m/s）
 *         6：升降速度 vz（m/s）。
 *       飞控六轴 IMU 能用重力方向稳住横滚 roll 和俯仰 pitch，这里直接取飞控的角度，不另占滤波下标。
 *       重力不能告诉飞机朝东还是朝北；室内又没有 GPS，磁罗盘容易受大电流干扰。光靠惯导积分，
 *       上述七项都会积累误差，因此要靠 ToF、气压、光流和 AprilTag 从不同方向把误差拉回来。
 */
#pragma once
#include "types.hpp"
#include <Eigen/Geometry>
#include <optional>

namespace onboard::localization {

/* ===================== 七维滤波与多源融合 ===================== */

/**
 * @brief 维护单架飞机的 ENU 状态、协方差和定位参考来源。
 * @note 七维协方差的对角线是各项方差，其他格记录两项误差如何一同变化。
 *       调用方应尽量按飞控开机时间顺序交付样本；迟到量测只在相应接口允许的窗口内处理。
 */
class Estimator {
public:
    /**
     * @brief 保存配置并复位；ToF 标准差不大于 0 或协方差含非有限数时抛出 invalid_argument。
     * @param config 初始状态、地图、安装外参及测量噪声配置。
     */
    explicit Estimator(EstimatorConfig config);
    /**
     * @brief 恢复初始状态，清空测量缓存与去重记录。
     * @param now_us 飞控开机时间（us）；0 表示等待首个有效时间戳。
     */
    void reset(uint64_t now_us = 0);
    /**
     * @brief 按匀加速模型推进位置、速度和协方差，零时间戳或过去的时间不推进。
     * @param now_us 目标时间（us）；间隔超过 2 s 时跳过积分，扩大各项方差并丢弃旧加速度。
     * @note 若加速度中有随航向转动的部分，就用当前航向转它，并在传播时计入航向误差对位置和速度的影响。
     */
    void advanceTo(uint64_t now_us);
    /**
     * @brief 用上一份加速度推进，再接收 IMU 姿态增量和新加速度。
     * @param sample ENU 加速度（m/s²）、姿态（rad）和飞控开机时间（us）；重复 IMU 时间戳被忽略。
     * @note sample.acceleration_yaw_dependence 给出加速度中随估计航向旋转的分量及其参考航向；
     *       留空表示加速度不随航向转动。提供但含非有限数时丢弃这次加速度，仍处理有效姿态。
     */
    void predict(const ImuSample& sample);
    /**
     * @brief 预览接收这条 IMU 后的地图航向，不改状态。
     * @param sample 待接收的 IMU 样本。
     * @return 当前估计航向加上飞控两次姿态间的转角（rad）；首帧、无效或重复样本不加转角。
     */
    double yawAfterImu(const ImuSample& sample) const;
    /**
     * @brief 在确认着陆且已解除武装时清除惯性速度和保持加速度。
     * @param now_us 可选飞控开机时间（us）；早于当前状态时忽略，0 表示不推进时间。
     * @note 调用方负责确认着陆状态；位置和地图参考保留。
     */
    void resetInertialVelocityWhileLanded(uint64_t now_us = 0);
    /**
     * @brief 把深度端点和地图墙段或三角面配对，只把确实量得到的 x、y、yaw 组合交给滤波器。
     * @param frame 三个传感器之一的 8×8 轴向深度帧（m）。
     * @param bounded_recovery 允许使用连续多帧一致、能同时约束 x/y/yaw 的解逐步恢复，每一步仍有限幅。
     * @return 内点数、残差均方根（m）及退化/拒绝原因；只有部分方向可观测时仍可能融合。
     * @note 历史曝光需落在姿态缓冲内，插值只使用间隔不超过 100 ms 的相邻姿态。
     *       晚于最新姿态时沿用最新姿态；没有 IMU 姿态历史时使用固定姿态模型。
     */
    FusionReport fuseTof(const TofFrame& frame, bool bounded_recovery = false);
    /**
     * @brief 用机体 FLU 前向、左向速度约束世界系速度。
     * @param sample 速度（m/s）及其正方差（m²/s²）；质量至少 0.5 才融合。
     * @return 时效、质量、新息检查及融合结果。
     * @note 投影使用采样姿态并保留地图航向修正。采样早于历史或插值间隔超过 100 ms 时拒绝；
     *       最新姿态之后保持最新姿态，无历史时使用状态姿态。更新当前速度，不重放历史。
     */
    FusionReport fuseOpticalFlow(const FlowSample& sample);
    /**
     * @brief 用辅助高度直接替换 z；相邻两次高度的间隔合适时，用差分重算升降速度。
     * @param sample 下视距离计算的 ENU 高度（m）。
     * @return 来源、时间检查及更新结果。
     * @note 两次高度都有误差，Var(vz)=2σh²/dt²；这次高度也参与速度差分，Cov(z,vz)=σh²/dt。
     */
    FusionReport fuseHeightAssist(const HeightAssistSample& sample);
    /**
     * @brief 高度辅助过期时，用气压变化算相对高度，作为后备观测。
     * @param sample 绝对气压（hPa）；首个有效值与当时的估计高度绑定。
     * @return 接受或跳过原因，是否启用由配置决定。
     */
    FusionReport fuseBaroPressure(const ImuSample& sample);
    /**
     * @brief 起飞前用静态视觉结果直接设定地图航向和方差，保留飞控下一帧计算转角用的参考。
     * @param time_us       对齐时刻的飞控开机时间，us
     * @param yaw_enu_rad   圆均值求得的世界 ENU 偏航角，rad
     * @param variance_rad2 对齐后的偏航方差，rad²
     * @return 输入角度有限且方差为有限正数时成功。
     */
    bool resetYaw(uint64_t time_us, double yaw_enu_rad, double variance_rad2);
    /**
     * @brief 飞行中用 AprilTag 修正航向：先把曝光后的转角补回，再拒绝异常角差、限制单次修正。
     * @param stamp_us     图像曝光对应的飞控开机时间，us
     * @param yaw_enu_rad  曝光时刻靶标反解的世界 ENU 偏航角，rad
     * @param sigma_rad    航向观测标准差，rad
     * @param gate_rad     新息绝对值门控上限，rad
     * @param max_step_rad 单次更新对状态航向的最大修正步长，rad
     * @return 过期、门控或融合结果，以及实际航向修正量（rad）。
     */
    FusionReport fuseYaw(uint64_t stamp_us, double yaw_enu_rad, double sigma_rad,
                         double gate_rad, double max_step_rad);
    /**
     * @brief 返回状态副本，按当前时间和协方差重新判定定位来源有效性。
     * @return 位置、速度、不确定度及参考来源快照。
     */
    Estimate estimate() const;
    /**
     * @brief 取得实例持有的配置只读引用，引用随实例销毁而失效。
     */
    const EstimatorConfig& config() const {
        return config_;
    }
    /**
     * @brief 由像素中心和安装角生成 FLU 射线。
     * @param mount 视场和旋转外参（rad），平移由观测函数另行处理。
     * @param row 行号 0..7，向下增加。
     * @param col 列号 0..7，向右增加。
     * @return 未归一化射线，乘轴向深度（m）即为相对传感器的机体系位移（m）。
     */
    static Eigen::Vector3d tofRayBody(const TofMount& mount, int row, int col);

private:
    /* ===================== 地图匹配与滤波工具 ===================== */

    // 一个深度像素和地图配对后的误差，以及移动飞机会怎样改变这个误差。
    struct LineObservation {
        double residual{0}; // 端点到墙线或三角面的带符号距离（m）。
        Eigen::RowVector3d jacobian{Eigen::RowVector3d::Zero()}; // 三列依次表示改动 x、y（m）、yaw（rad）时残差的变化率。
        Eigen::Vector3d normal{Eigen::Vector3d::Zero()}; // 三角网格面在 ENU 中的单位法向；墙段匹配不使用。
    };
    // 给有效像素找最近的有限墙段，输出点到墙线的距离和三个匹配方向的导数。
    bool lineObservation(const TofFrame&, int, const Pose3&, const Eigen::Matrix3d&, LineObservation&) const;
    // 沿像素射线找地图三角面，范围和残差都过门时输出点到面的观测。
    bool terrainObservation(const TofFrame&, int, const Pose3&, const Eigen::Matrix3d&,
                            LineObservation&) const;
    // 将曝光时机体向量转到最新 IMU 机体系；stamp 为 us，查不到所需历史时返回空。
    std::optional<Eigen::Matrix3d> attitudeDelta(uint64_t stamp) const;
    // 求曝光时刻 stamp（us）到最新姿态的偏航转角（rad），供视觉延迟补偿；历史不够时返回空。
    std::optional<double> yawDeltaSince(uint64_t stamp) const;
    // 通用 EKF 更新：M 条观测对应 M×7 的 H、M×1 的实测减预测残差和 M×M 的测量噪声协方差。
    void update(const Eigen::MatrixXd&, const Eigen::VectorXd&, const Eigen::MatrixXd&);
    // stamp 与 timeout 均为 us；时间非零、不在未来且未超时才有效。
    bool fresh(uint64_t stamp, uint64_t timeout) const;
    // 地形只约束部分方向时，相邻候选须保持 3 cm/0.03 rad 内一致，且有效观测连续覆盖至少 50 ms。
    bool confirmLowRankTerrainCandidate(uint64_t observation_us, const Pose3& candidate);
    // 能约束三个方向但测点偏少时，先把上一候选按速度、航向变化对齐，再按同样的阈值确认。
    bool confirmSparseTerrainCandidate(uint64_t observation_us, uint64_t state_us, const Pose3& candidate);

    /* ===================== 状态与各来源缓存 ===================== */

    EstimatorConfig config_; // 初始位姿、地图、安装外参和融合参数；静态航向对齐也更新初始 yaw。
    std::vector<std::array<Eigen::Vector3d, kTofCellCount>> tof_rays_; // 每路各 8×8 条固定机体系射线。
    Estimate state_; // 当前位姿、速度、7×7 误差协方差和来源状态；时间以飞控开机 us 计。
    std::vector<TofFrame> tof_cache_; // 每路最后收到的深度帧，尚未融合的帧可等其他方向补足信息。
    std::vector<uint64_t> last_tof_us_; // 每路最后接收时间（us），防止重复或倒序收帧。
    std::vector<uint64_t> assimilated_tof_us_; // 每路最后计入滤波的帧时间（us），防止重复给同一帧加权。
    struct StampedAttitude { // 同一时刻的飞控时间与原始姿态成对保存。
        uint64_t stamp{0}; // 飞控开机时间（us）。
        Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()}; // 原始飞控机体系到 ENU 的旋转。
    };
    // 固定容量保存原始 IMU 姿态；地图匹配的航向修正不写入这段相对运动历史。
    std::array<StampedAttitude, 128> attitude_history_; // 环形表装满后覆盖最早的姿态。
    std::size_t attitude_begin_{0}, attitude_count_{0}; // 分别为最早样本的物理下标、有效样本数。
    Eigen::Matrix3d structural_information_{Eigen::Matrix3d::Zero()}; // [x,y,yaw] 的衰减累计信息，用于判断累计约束了几个方向。
    uint64_t structural_information_us_{0}; // 累计信息上次更新的帧时间（us）。
    // 分别为最新 IMU、辅助高度、已融合气压、完整 XY 绝对结构观测的时间（us）；0 表示还没有。
    uint64_t last_imu_us_{0}, last_height_us_{0}, last_baro_us_{0}, last_absolute_us_{0};
    uint64_t startup_time_us_{0}; // 初始位置先验窗口的开始时间（us）。
    uint64_t last_local_tof_us_{0}; // 最近一次局部 ToF 融合的触发帧时间（us），允许只约束部分方向。
    uint64_t last_flow_us_{0}; // 最近融合的光流时间（us）。
    Pose3 terrain_recovery_candidate_; // 超过正常步长、等待确认的最新恢复候选位姿。
    uint64_t terrain_recovery_since_us_{0}, terrain_recovery_last_us_{0}; // 恢复候选链的首帧和尾帧时间（us）。
    Pose3 low_rank_candidate_; // 只能约束部分方向的候选链尾位姿。
    uint64_t low_rank_since_us_{0}, low_rank_last_us_{0}; // 低秩候选链的起止有效观测时间（us）。
    Pose3 sparse_candidate_; // 约束方向齐全但有效点少的候选链尾位姿。
    uint64_t sparse_since_us_{0}, sparse_last_us_{0}; // 低支持候选链的起止有效观测时间（us）。
    uint64_t sparse_state_us_{0}; // 上个低支持候选的状态时间（us），用于用速度外推候选位置。
    double sparse_state_yaw_{0}; // 记录上个候选时的状态航向（rad），用于扣除帧间正常转弯。
    bool flow_valid_{false}; // 已有成功融合的光流；输出时另查时间和水平协方差。
    // 依次为上一 IMU 航向 rad、基准气压 hPa、基准高度 m、上一辅助高度 m。
    double last_imu_yaw_{0}, baro_reference_hpa_{0}, baro_reference_z_{0}, previous_height_m_{0};
    uint64_t previous_height_us_{0}; // 上次辅助高度采样时间（us），与本次相减得到差分间隔。
    // ENU 加速度，单位 m/s²；预测期间零阶保持，IMU 超过 100 ms 未更新时不再使用。
    Eigen::Vector3d held_acceleration_{Eigen::Vector3d::Zero()};
    // 保持加速度中随估计航向旋转的分量及其参考航向；空表示加速度与航向无关。
    std::optional<YawDependentAcceleration> held_acceleration_yaw_;
};
} // namespace onboard::localization
