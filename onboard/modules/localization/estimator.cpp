/**
 * @file estimator.cpp
 * @brief 七维状态预测、协方差传播及多源定位观测融合实现。
 * @note ENU 状态及 P 的行列下标：
 *         0：东向位置 x（m）       1：北向位置 y（m）       2：高度 z（m）
 *         3：偏航角 yaw（rad）    4：东向速度 vx（m/s）   5：北向速度 vy（m/s）
 *         6：升降速度 vz（m/s）。
 *       飞控六轴 IMU 用重力方向稳住横滚 roll、俯仰 pitch，这里直接用飞控的角度。
 *       重力不能定偏航；室内没有 GPS，磁罗盘又容易受大电流干扰。惯导单独推算时，
 *       上述七项的误差会累积，ToF、气压计、光流和 AprilTag 分别提供纠偏参考。
 */
#include "estimator.hpp" // 状态、配置与量测接口。
#include "terrain.hpp" // 三角网格、射线命中和法向。
#include <Eigen/Cholesky> // 用 LDLT 解协方差方程。
#include <Eigen/Eigenvalues> // 从地图信息矩阵中找能约束的位姿方向。
#include <Eigen/Geometry> // 旋转、四元数和姿态插值。
#include <algorithm> // 夹住时间步长和误差尺度。
#include <cmath> // 三角函数、有限值和误差范数。
#include <limits> // 标准数值边界定义。
#include <stdexcept> // 非法配置异常。

namespace onboard::localization { // 机载定位模块。
namespace { // 旋转和权重工具只在本文件使用。
/* ===================== 坐标旋转与稳健权重 ===================== */

// R=Rz(y)Ry(p)Rx(r) 将 FLU 向量转到 ENU；Rᵀ 把世界速度或相对位移转回机体。
Eigen::Matrix3d rotation(double r, double p, double y) { // 三个输入分别是横滚、俯仰、偏航（rad）。
    return (Eigen::AngleAxisd(y, Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(p, Eigen::Vector3d::UnitY()) * // 旋转从右往左作用，俯仰之后最后绕世界竖轴转偏航。
            Eigen::AngleAxisd(r, Eigen::Vector3d::UnitX())) // 最右边的横滚先作用。
        .toRotationMatrix(); // 得到可直接乘三维向量的 3×3 矩阵。
}
// Huber 权重：2.5σ 内保持二次代价，外侧按 1/|残差| 降权，使离群深度不主导匹配。
double huber(double e, double s) { // e 是带符号的距离误差，s 是测距标准差，两者都是 m。
    const double a = std::abs(e) / s; // 先看离地图偏了几倍标准差，不受残差正负影响。
    return a <= 2.5 ? 1.0 : 2.5 / a; // 小误差正常计权，大误差越离谱就越少听它的。
}
// 绕世界 Z 轴的航向旋转 Rz；用于按当前估计航向旋转加速度中随航向变化的分量。
Eigen::Matrix3d yawRotation(double yaw) { // 输入世界系偏航转角（rad）。
    const double c = std::cos(yaw), s = std::sin(yaw); // 正余弦决定水平向量转动后的东西、南北分量。
    Eigen::Matrix3d m; // 三行依次输出东、北、上。
    m << c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0; // x'=cx−sy，y'=sx+cy，z 不变。
    return m; // 交给预测步骤转动加速度对应的水平分量。
}
} // namespace

/* ===================== 初始化与定位有效性 ===================== */

/**
 * @brief 校验估计器配置并从初始位姿、协方差开始工作。
 * @param c 将被保存的估计器配置。
 * @note 构造时立即调用 reset，因此缓存、参考序号和保持加速度均为空。
 */
Estimator::Estimator(EstimatorConfig c)
    : config_(std::move(c)),
      tof_rays_(config_.tof_mounts.size()),
      tof_cache_(config_.tof_mounts.size()),
      last_tof_us_(config_.tof_mounts.size()),
      assimilated_tof_us_(config_.tof_mounts.size()) {
    if (config_.tof_sigma_m <= 0 || !config_.initial_covariance.allFinite()) { // ToF 权重要除以标准差的平方，P 也不能带 NaN 或无穷。
        throw std::invalid_argument("invalid estimator config"); // 配置有问题时不启动滤波器。
    }
    for (std::size_t sensor = 0; sensor < tof_rays_.size(); ++sensor) {
        for (int cell = 0; cell < kTofCellCount; ++cell) { // 每路缓存 8×8 个像素的射线。
            tof_rays_[sensor][cell] = tofRayBody(config_.tof_mounts[sensor], cell / 8, cell % 8); // 整除取行、取余得列，把安装角一次算进射线。
        }
    }
    reset(); // 用初始位姿和协方差起步，量测从空缓存开始。
}
void Estimator::reset(uint64_t now) { // 从给定开机时间重新建立滤波状态。
    state_ = Estimate{}; // 丢掉上一段的速度、估计结果和输出标志。
    state_.pose = config_.initial_pose; // 先拿配置里的位置和朝向作推算起点。
    state_.covariance = config_.initial_covariance; // 装载七项初始误差及其相关性。
    // 初始位姿只是滤波器状态初值；在收到有效 XY 来源前不能把它当作定位量测。
    state_.covariance(2, 2) = // (2,2) 是高度 z 的方差，单位 m²。
        std::max(state_.covariance(2, 2), config_.initial_z_sigma_m * config_.initial_z_sigma_m); // 不比配置要求的高度噪声下限更自信。
    state_.initialized = true; // 滤波器存储已能供预测和量测使用。
    state_.xy_valid = false; // 刚复位还没有能说明 XY 实际在哪的测量。
    state_.localization_mode = "INITIALIZING"; // 对外标记正在等定位来源。
    state_.time_us = now; // 记录新状态的时间，0 时由首个有效样本建立时间轴。
    std::fill(assimilated_tof_us_.begin(), assimilated_tof_us_.end(), 0);
    terrain_recovery_since_us_ = terrain_recovery_last_us_ = 0; // 清掉受限恢复候选链的头和尾。
    low_rank_since_us_ = low_rank_last_us_ = 0; // 清掉只约束部分方向的候选链。
    sparse_since_us_ = sparse_last_us_ = sparse_state_us_ = 0; // 清掉少点候选链首尾及位姿表达时刻。
    sparse_state_yaw_ = 0; // 丢弃用来补偿少点候选帧间转动的航向。
    attitude_begin_ = attitude_count_ = 0; // 历史环形表从头开始、有效样本数清零。
    last_imu_us_ = last_height_us_ = last_baro_us_ = last_absolute_us_ = 0; // IMU、高度、气压和绝对 XY 都等新输入。
    startup_time_us_ = now; // 初始位置先验的计时起点与复位时间一致。
    last_local_tof_us_ = last_flow_us_ = 0; // 另外清掉部分结构约束和光流的有效时间。
    flow_valid_ = false; // 不能继承上一段的光流结论。
    previous_height_us_ = 0; // 新段首个辅助高度不与旧段高度做差。
    baro_reference_hpa_ = 0; // 让下一条有效气压重建基准。
    last_imu_yaw_ = 0; // 首条有效姿态会另设飞控航向基准。
    std::fill(last_tof_us_.begin(), last_tof_us_.end(), 0);
    std::fill(tof_cache_.begin(), tof_cache_.end(), TofFrame{});
    structural_information_.setZero(); // 不沿用旧地图匹配累积出来的方向约束。
    structural_information_us_ = 0; // 清掉累积矩阵的上次更新时间。
    held_acceleration_.setZero(); // 复位后不靠旧加速度推速度。
    held_acceleration_yaw_.reset(); // 一并丢掉旧加速度的旋转分量和参考航向。
}
bool Estimator::fresh(uint64_t t, uint64_t timeout) const { // 用状态时间判断量测是否还可用，两者都用 us。
    return t && t <= state_.time_us && state_.time_us - t <= timeout; // 排除缺时间、未来样本和超时样本，避免无符号减法下溢。
}
Estimate Estimator::estimate() const { // 对外输出按当前时间重新评估后的定位状态。
    Estimate e = state_; // 在副本上打标志，不改内部预测状态。
    const double xy_trace = std::max(0.0, e.covariance(0, 0) + e.covariance(1, 1)); // 东、北位置方差之和（m²），避免舍入误差使它小于零。
    e.xy_structural_valid = // 最近完整 XY 地图约束仍有效、位置误差又没变太大，才叫结构定位。
        fresh(last_absolute_us_, config_.terrain ? std::min<uint64_t>(config_.prediction_timeout_us, 500000) // 地形参考的窗口最多 500 ms。
                                                 : config_.prediction_timeout_us) && // 墙线参考使用普通预测窗口。
        xy_trace < 2.0; // 方差合计达到 2 m² 时不再标为结构定位。
    const bool flow = fresh(last_flow_us_, config_.flow_timeout_us) && flow_valid_ && // 光流要融合过且没超时。
                      xy_trace <= config_.flow_xy_covariance_limit; // 光流推算出来的水平位置仍须落在允许误差内。
    const bool within_initial_window = // 仅在有开机起点且时间未倒退时检查初值窗口。
        startup_time_us_ != 0 && state_.time_us >= startup_time_us_ && // 先查时钟在启动时刻之后，避免减出下溢值。
        state_.time_us - startup_time_us_ <= config_.initial_xy_prior_timeout_us; // 过了窗口便不能用初始位置撑住输出。
    const bool has_xy_measurement = last_local_tof_us_ || last_absolute_us_ || last_flow_us_; // 至少曾收到一条真正约束水平状态的输入。
    // 初始位置先验门限仍保留；没有任何有效 XY 来源时，初始位姿不能触发 INITIAL_XY_PRIOR。
    e.initial_xy_prior_valid = !e.xy_structural_valid && !flow && has_xy_measurement && // 没有更新鲜的来源时才考虑初始先验。
                               within_initial_window && // 初值也必须仍在启动时间窗内。
                               xy_trace <= config_.initial_xy_prior_xy_variance_limit; // 初始先验还要在自己的水平误差门限内。
    e.flow_valid = flow; // 把实时算出的光流有效标志放进输出。
    e.xy_valid = e.xy_structural_valid || e.initial_xy_prior_valid || flow; // 三类可用水平参考有一个成立即可。
    e.z_valid = fresh(last_height_us_, config_.height_timeout_us) || fresh(last_baro_us_, 500000); // 下视高度新鲜，或者 500 ms 内有气压更新。
    e.height_assisted = fresh(last_height_us_, config_.height_timeout_us); // 单独告诉上层下视高度是否仍在接管。
    e.vz_derived_from_height = e.height_assisted && state_.vz_derived_from_height; // 高度还有效才对外保留差分 vz 标志。
    // 该值只描述协方差规模，保留原始公式用于诊断，不能解释为概率或校准置信度。
    e.position_confidence = std::exp(-0.5 * xy_trace); // 水平不确定度越大，这个诊断分数越小。
    e.xy_uncertainty_m = std::sqrt(xy_trace); // 把 m² 开方成 m，便于读图或显示。
    e.localization_mode = // 按地图、光流、初始先验的顺序选最可用的水平定位模式。
        e.xy_structural_valid // 地图来源优先。
            ? "STRUCTURAL" // 地图能同时约束东、北位置。
            : (flow ? "FLOW_DRIFT" // 光流能限住速度，但积分出来的位置会漂。
                    : (e.initial_xy_prior_valid ? "INITIAL_XY_PRIOR" // 暂时还能用启动位置先验。
                                                : (has_xy_measurement ? "INVALID" : "INITIALIZING"))); // 有过水平观测却已失效，和还没收到观测分开显示。
    return e; // 带上新算的标志和不确定度返回快照。
}

/* ===================== 惯导预测与姿态采样 ===================== */

/**
 * @brief 将七维状态从当前时间推进到目标时间。
 * @note 正常间隔按不超过 20 ms 的小步长积分，并用 FPFᵀ+Q 传播协方差；每多推一点时间，
 *       就加上这一小段的过程误差。间隔超过 2 s 时放弃旧加速度，扩大不确定度后跳到目标时刻。
 * @note 保持加速度带随估计航向旋转的分量时，均值按当前航向旋转该分量（固定世界重力与偏置不旋转），
 *       并把均值对航向的导数写入 F 的航向列；无该分量时按与状态无关的外部加速度处理。
 */
void Estimator::advanceTo(uint64_t now) { // now 是调用方要求的飞控时刻（us）。
    if (!now || now <= state_.time_us) { // 没有有效时间，或者已经走过这个时刻，不倒推。
        return; // 保留当前状态和时间。
    }
    if (state_.time_us == 0) { // 首次拿到有效时间，只立时钟基准。
        state_.time_us = now; // 不能把飞控此前的上电时间当成积分步长。
        if (!startup_time_us_) { // 没有另设启动时刻才用首帧。
            startup_time_us_ = now; // 从此开始计算初始位置先验的有效期。
        }
        return; // 时间基准刚立好，没有过去的一段轨迹需要推算。
    }
    double remain = (now - state_.time_us) * 1e-6; // 目标时刻与当前状态的间隔，us 转成 s。
    if (remain > 2.0) { // 状态时间断档超过 2 s，不再猜这段时间飞了多远。
        state_.covariance.diagonal().array() += remain; // 把七项方差一起放大，让上层看到估计变得不可靠。
        state_.time_us = now; // 跳过断档区间，不重放旧惯导。
        held_acceleration_.setZero(); // 旧加速度不能继续用。
        held_acceleration_yaw_.reset(); // 连同它依赖的旧航向参考一起丢弃。
        return; // 不改断档前的位置和速度均值。
    }
    while (remain > 1e-8) { // 只处理比浮点余数更大的剩余时间。
        double dt = std::min(remain, 0.02); // 每次最多推 20 ms，最后一步走剩下的时间。
        // 保持加速度：与航向无关时直接使用；带旋转分量时按当前航向旋转该分量，固定世界重力与偏置不旋转。
        // 均值对航向的导数 da/dyaw=[z]×(Rz(delta)·a_rot)，其中 delta=当前航向−参考航向。
        const bool acceleration_fresh = fresh(last_imu_us_, 100000); // 100 ms 没 IMU 就不再沿用旧加速度。
        const bool coupled = acceleration_fresh && held_acceleration_yaw_.has_value(); // 只有新鲜并带旋转分量的样本才受估计航向影响。
        Eigen::Vector3d a = acceleration_fresh ? held_acceleration_ : Eigen::Vector3d::Zero(); // 过期就按匀速推，不沿旧方向持续加速。
        Eigen::Vector3d da_dyaw = Eigen::Vector3d::Zero(); // 默认转一下飞机并不会改变这份世界系输入。
        if (coupled) { // 有一部分加速度要跟新航向一起转。
            const Eigen::Vector3d rotated = // 只转会跟航向变化的那部分，固定的重力与偏置不一起转。
                yawRotation(state_.pose.yaw_rad - held_acceleration_yaw_->reference_yaw_rad) * // 只补航向相比参考角的变化。
                held_acceleration_yaw_->rotating_enu_mps2; // 以原来换算的角度为起点，把水平加速度转到现在。
            a += rotated - held_acceleration_yaw_->rotating_enu_mps2; // 从总量减去旧旋转分量，再加上新分量。
            da_dyaw = Eigen::Vector3d(-rotated.y(), rotated.x(), 0.0); // 航向多一点时，北分量带来负的东向变化，东分量带来正的北向变化，高度不受影响。
        }
        // 由有限输入算出的均值或雅可比若出现非有限，丢弃保持加速度与耦合，本步按 a=0、da=0 推进。
        if (!a.allFinite() || !da_dyaw.allFinite()) { // 旋转后若溢出，别让 NaN 或无穷传播到整张 P。
            a.setZero(); // 当前小步退回匀速。
            da_dyaw.setZero(); // 既不使用加速度，也不传播它和航向的相关性。
            held_acceleration_.setZero(); // 后续小步也不再尝试同一份坏数据。
            held_acceleration_yaw_.reset(); // 原来的旋转信息同时作废。
        }
        Eigen::Matrix<double, 7, 7> q = Eigen::Matrix<double, 7, 7>::Zero(); // Q 记下闭着眼靠惯导推这一步多欠了多少误差。
        for (int i = 0; i < 3; i++) { // i=0、1、2 依次是东、北、上三个位置。
            const int v = 4 + i; // 同方向的速度在下标 4、5、6。
            q(i, i) = .25 * dt * dt * dt / 3; // 加速度噪声积分到位置，位置方差随 dt³ 增长。
            q(v, v) = .25 * dt; // 同轴速度方差随 dt 增长。
            q(i, v) = q(v, i) = .25 * dt * dt / 2; // 同一份噪声同时影响位置和速度，两个交叉格成对填。
        }
        q(3, 3) = .003 * dt; // 下标 3 是偏航；没有外部参考时陀螺积分也会让这格变大（rad²）。
        // 一步传播：均值 p+=v·dt+0.5a·dt²、v+=a·dt，协方差 FPFᵀ+Q；F 的航向列含均值对航向的导数
        // （状态顺序 [x,y,z,yaw,vx,vy,vz]）。
        const auto propagate = [&](const Eigen::Vector3d& acc, const Eigen::Vector3d& dacc, // 可传入正常加速度，也可传零走匀速回退。
                                   Eigen::Vector3d& out_p, Eigen::Vector3d& out_v, // 传回下一步的位置、速度均值。
                                   Eigen::Matrix<double, 7, 7>& out_P) { // 另传回均值对应的误差协方差。
            Eigen::Matrix<double, 7, 7> f = Eigen::Matrix<double, 7, 7>::Identity(); // F(行,列) 表示旧的第列项偏一点，新的第行项会偏多少；先保留各项自身。
            f(0, 4) = f(1, 5) = f(2, 6) = dt; // x 对 vx、y 对 vy、z 对 vz 的变化率都是 dt，因为位移中有 v·dt。
            f(0, 3) = .5 * dacc.x() * dt * dt; // yaw 偏差经东向加速度影响 x。
            f(1, 3) = .5 * dacc.y() * dt * dt; // yaw 偏差经北向加速度影响 y。
            f(2, 3) = .5 * dacc.z() * dt * dt; // yaw 到高度 z 的同一公式；纯绕竖轴时 dacc.z() 为 0。
            f(4, 3) = dacc.x() * dt; // yaw 偏差经东向加速度影响 vx。
            f(5, 3) = dacc.y() * dt; // yaw 偏差经北向加速度影响 vy。
            f(6, 3) = dacc.z() * dt; // yaw 到升降速度 vz 的同一公式；纯绕竖轴时也是 0。
            out_p = Eigen::Vector3d(state_.pose.x_m, state_.pose.y_m, state_.pose.z_m) + // 以旧的东、北、高度位置为起点。
                    state_.velocity_enu_mps * dt + .5 * acc * dt * dt; // 加上原速度走过的距离，再加匀加速多走的距离。
            out_v = state_.velocity_enu_mps + acc * dt; // 高中物理：新速度等于旧速度加加速度乘时间。
            out_P = f * state_.covariance * f.transpose() + q; // 用 F 把旧误差传到新状态，再加本步惯导没把握的部分 Q。
        }; // 同一小步可以用不同加速度重算，不必先改状态。
        Eigen::Vector3d p, v_next; // 分别接收三轴位置（m）和速度（m/s）。
        Eigen::Matrix<double, 7, 7> p_next; // 暂存下一个时刻的 7×7 协方差。
        propagate(a, da_dyaw, p, v_next, p_next); // 先按刚算出的加速度和航向依赖试走一步。
        if (coupled && (!p.allFinite() || !v_next.allFinite() || !p_next.allFinite())) { // 随航向转动的分支若把均值或 P 算到溢出，就放弃这份加速度。
            held_acceleration_.setZero(); // 后续不再继续使用当前样本的加速度。
            held_acceleration_yaw_.reset(); // 同时停止使用它的参考航向。
            propagate(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), p, v_next, p_next); // 用零加速度和零航向依赖重算，保留速度惯性和本步 Q。
        }
        state_.pose.x_m = p.x(); // 写回东向位置，下标 0。
        state_.pose.y_m = p.y(); // 写回北向位置，下标 1。
        state_.pose.z_m = p.z(); // 写回高度，下标 2。
        state_.velocity_enu_mps = v_next; // 一次写回东、北、上速度，下标 4..6；本步不另积分 yaw。
        state_.covariance = p_next; // 新位置和速度对应的是新 P。
        remain -= dt; // 从总等待时间扣掉已推的一小步。
        state_.time_us += static_cast<uint64_t>(std::llround(dt * 1e6)); // 小步秒数转回 us，更新供新鲜度检查使用的时钟。
    }
    state_.time_us = now; // 最终对齐调用目标，消除每步取整带来的微秒误差。
}
double Estimator::yawAfterImu(const ImuSample& s) const { // 预览这条 IMU 会把地图航向推进多少。
    if (!s.time_us || s.time_us <= last_imu_us_ || !s.acceleration_enu_mps2.allFinite() || !attitude_count_ || // 时间、加速度或上一姿态参考不够用，
        !s.attitude_valid || !std::isfinite(s.yaw_enu_rad) || !std::isfinite(s.roll_flu_rad) || // 或本帧姿态标志、偏航、横滚无效，
        !std::isfinite(s.pitch_flu_rad)) { // 或俯仰无效，都不能用这帧算转角。
        return state_.pose.yaw_rad; // 沿用当前地图航向，不被坏样本拉走。
    }
    return wrapAngle(state_.pose.yaw_rad + wrapAngle(s.yaw_enu_rad - last_imu_yaw_)); // 只添飞控的相邻转角，跨越 ±π 也不会误算成转了一整圈。
}
/**
 * @brief 接收 IMU 姿态和 ENU 加速度，并交给下一次时间推进使用。
 * @note 航向只累加相邻 IMU 样本的包角差；加速度在两次样本之间零阶保持，超过 100 ms
 *       未更新则由 advanceTo 使用零加速度，防止陈旧加速度持续推演速度。
 */
void Estimator::predict(const ImuSample& s) { // 收 IMU 后继续用陀螺转角和加速度填补外部量测之间的空白。
    if (!s.time_us || s.time_us <= last_imu_us_ || !s.acceleration_enu_mps2.allFinite()) { // 防止重复积分或把非有限数写进状态。
        return; // 不推进，也不换掉手里的有效 IMU。
    }
    const double yaw_after_imu = yawAfterImu(s); // 旧的飞控航向参考还在，先算出接收本帧后的地图航向。
    advanceTo(s.time_us); // 这帧之前的一段仍用上次加速度，新样本不能提前生效。
    if (s.attitude_valid && std::isfinite(s.yaw_enu_rad) && std::isfinite(s.roll_flu_rad) && // 飞控明确标记姿态有效，航向、横滚可算，
        std::isfinite(s.pitch_flu_rad)) { // 俯仰也能参与旋转时才更新姿态历史。
        state_.pose.yaw_rad = yaw_after_imu; // 用相邻航向增量推进下标 3，保留已有的地图修正。
        last_imu_yaw_ = s.yaw_enu_rad; // 保存原始飞控角度，下次从这里算转角。
        state_.pose.roll_rad = s.roll_flu_rad; // 横滚直接信飞控，不在七维 P 里估。
        state_.pose.pitch_rad = s.pitch_flu_rad; // 俯仰也直接取飞控，供深度和光流坐标转换。
        const auto orientation = // 历史只存飞控原始姿态；视觉或地图纠偏不能被误当成机体真的转动。
            Eigen::Quaterniond(Eigen::AngleAxisd(s.yaw_enu_rad, Eigen::Vector3d::UnitZ()) * // Z 轴偏航最后作用。
                               Eigen::AngleAxisd(s.pitch_flu_rad, Eigen::Vector3d::UnitY()) * // Y 轴俯仰在中间。
                               Eigen::AngleAxisd(s.roll_flu_rad, Eigen::Vector3d::UnitX())); // X 轴横滚先作用，组合后得到机体系到世界的旋转。
        const std::size_t slot = (attitude_begin_ + attitude_count_) % attitude_history_.size(); // 取逻辑队尾的物理格，写到末尾后回到开头。
        attitude_history_[slot] = {s.time_us, orientation}; // 记录时间和旋转，迟到量测会回来按时间查。
        if (attitude_count_ < attitude_history_.size()) { // 缓冲没满时还有空格。
            ++attitude_count_; // 增加可查的样本数。
        } else { // 写入位置已经覆盖了最早一帧。
            attitude_begin_ = (attitude_begin_ + 1) % attitude_history_.size(); // 下一个格成为历史开头。
        }
    }
    // 空 optional 表示加速度与估计航向无关（独立 ENU）；提供但含非有限元数据时丢弃本条加速度并清空
    // 耦合，不把坏元数据降格为可信独立输入；姿态与陀螺增量仍照常处理。
    const bool metadata_present = s.acceleration_yaw_dependence.has_value(); // 区分独立的 ENU 输入和需要跟航向转的输入。
    const bool metadata_valid = metadata_present && // 有旋转信息时，角度和分量都必须可以计算。
                                std::isfinite(s.acceleration_yaw_dependence->reference_yaw_rad) && // 转动起点得是可算的角度（rad）。
                                s.acceleration_yaw_dependence->rotating_enu_mps2.allFinite(); // 要转的东西、南北、竖直分量都得有限。
    const bool use_acceleration = s.acceleration_valid && (!metadata_present || metadata_valid); // 采样标志和旋转信息都可信才使用加速度。
    held_acceleration_ = use_acceleration ? s.acceleration_enu_mps2 : Eigen::Vector3d::Zero(); // 留给这帧之后的预测，不可信就改为匀速。
    if (use_acceleration && metadata_present) { // 好样本且存在要随航向转的分量。
        held_acceleration_yaw_ = s.acceleration_yaw_dependence; // 把旋转分量和换算时的航向一起存下。
    } else { // 独立 ENU 或无可用加速度。
        held_acceleration_yaw_.reset(); // 不能把上一帧的旋转关系套给这帧。
    }
    last_imu_us_ = s.time_us; // 下次用来拒绝旧帧并判断保持加速度是否超过 100 ms。
}
void Estimator::resetInertialVelocityWhileLanded(uint64_t now_us) { // 落地停稳后，不留一份惯导假速度供起飞使用。
    if (now_us && now_us < state_.time_us) { // 过期的着陆指令可能属于过去一次停机。
        return; // 不把较新的速度误清掉。
    }
    state_.velocity_enu_mps.setZero(); // 东、北、上三个方向都静止，位置不清零。
    held_acceleration_.setZero(); // 清掉可能让预测重新积出速度的输入。
    held_acceleration_yaw_.reset(); // 一并清掉该输入的旋转信息。
    if (now_us) { // 调用方提供时间时，将滤波时钟推进到该时刻。
        advanceTo(now_us); // 用零速度和零加速度推进，仍正常传播不确定度。
    }
}

/* ===================== ToF 射线与地图配对 ===================== */

Eigen::Vector3d Estimator::tofRayBody(const TofMount& m, int row, int col) { // 由 8×8 网格的一个像素构造机体 FLU（前、左、上）射线。
    double u = (col - 3.5) / 4.0 * std::tan(m.horizontal_fov_rad / 2), // 列中心相对视场中线的水平斜率；正数指向图像右侧。
           v = (row - 3.5) / 4.0 * std::tan(m.vertical_fov_rad / 2); // 行中心相对视场中线的垂直斜率；正数指向图像下侧。
    return rotation(m.roll_rad, m.pitch_down_rad, m.yaw_rad) * Eigen::Vector3d(1, -u, -v); // 右、下要在 FLU 取负，再按安装角转入机体；前向系数保持 1 后再旋转，不归一化。
}
bool Estimator::lineObservation(const TofFrame& f, int cell, const Pose3& pose, const Eigen::Matrix3d& r, // 用给定位置和机体到世界旋转落出一个像素的端点。
                                LineObservation& o) const { // 仅配对成功时提供残差和墙距导数。
    // 轴向深度经安装外参和机体姿态转成世界端点，匹配有限墙段并检查高度范围。
    // 点到线残差 n·(endpoint-start) 的导数为 [nx,ny,n·(-off_y,off_x)]。
    if (f.sensor_index < 0 || static_cast<std::size_t>(f.sensor_index) >= config_.tof_mounts.size() || !f.valid[cell]) {
        return false; // 无有效像素就没有墙线观测。
    }
    const auto& m = config_.tof_mounts[f.sensor_index]; // 取对应一路的安装位置和可靠量程。
    double d = f.distance_m[cell]; // 读轴向深度（m），不是斜边长度。
    if (!std::isfinite(d) || d < m.min_range_m || d > m.max_range_m) { // 剔除量程外和非有限读数。
        return false; // 不拿失真的距离去找墙。
    }
    Eigen::Vector3d off = r * (m.translation_body_m + d * tof_rays_[f.sensor_index][cell]); // 射线乘深度，加传感器相对机身的偏移，再转到世界轴。
    const Eigen::Vector3d ep = Eigen::Vector3d(pose.x_m, pose.y_m, pose.z_m) + off; // 加飞机世界位置得到实际端点。
    if (ep.z() < config_.floor_z_m + .12) { // 地面以上 12 cm 内的回波不当墙面。
        return false; // 防止地板回波把水平定位拉偏。
    }
    double best = .6; // 只考虑垂直距离小于 0.6 m 的墙，之后逐步缩小到最近一面。
    bool found = false; // 没通过几何筛选前，不对外给出配对。
    for (const auto& w : config_.map_lines) { // 遍历地图上有限长的墙段，不把墙无限延长。
        const Eigen::Vector2d line = w.end_m - w.start_m; // 得到墙从起点指向终点的水平向量。
        const double len = line.norm(); // 这是墙段长度（m），也用于算单位方向。
        if (len < 1e-5 || ep.z() < w.z_min_m || ep.z() > w.z_max_m) { // 太短无法定方向，端点超出墙面高度也不能配对。
            continue; // 试下一面。
        }
        const Eigen::Vector2d t = line / len, n(-t.y(), t.x()); // t 沿墙；t 逆时针转 90° 得单位法向 n。
        const double along = (ep.head<2>() - w.start_m).dot(t), res = n.dot(ep.head<2>() - w.start_m); // along 看投影落墙上哪儿；res 是带符号的垂直距离。
        if (along >= 0 && along <= len && std::abs(res) < best) { // 投影要落在有限墙段上，且比前一候选近。
            best = std::abs(res); // 缩小下一面墙需要胜过的距离。
            found = true; // 至少已有一面合适的墙。
            o.residual = res; // 保留正负号，以便判断该往墙哪侧修。
            o.jacobian << n.x(), n.y(), n.dot(Eigen::Vector2d(-off.y(), off.x())); // 三列依次是挪东、挪北、转 yaw 会让墙距变多少。
        }
    }
    return found; // true 时由最近一面候选墙提供残差和导数。
}
bool Estimator::terrainObservation(const TofFrame& f, int cell, const Pose3& pose, const Eigen::Matrix3d& r, // 给定某个像素及曝光位置和旋转。
                                   LineObservation& o) const { // 若地图里有合适三角面，输出点到面误差、导数和法向。
    if (!config_.terrain || f.sensor_index < 0 ||
        static_cast<std::size_t>(f.sensor_index) >= config_.tof_mounts.size() || !f.valid[cell]) {
        return false; // 不对缺地图或坏像素做点到面匹配。
    }
    const auto& m = config_.tof_mounts[f.sensor_index]; // 对应传感器的量程和安装外参。
    const double d = f.distance_m[cell]; // 像素测到的轴向深度（m）。
    if (!std::isfinite(d) || d < m.min_range_m || d > m.max_range_m) { // 距离应有限且在这一传感器的量程内。
        return false; // 不用失真像素与地图比对。
    }
    // 1. 保留未归一化射线，使 raycast 的参数仍与传感器轴向深度 d 一致。
    const auto& body_ray = tof_rays_[f.sensor_index][cell]; // 安装倾角已算进机体系射线。
    const Eigen::Vector3d off = r * m.translation_body_m; // 机身到传感器的平移也要转到世界轴。
    const Eigen::Vector3d ray = r * body_ray, origin = Eigen::Vector3d(pose.x_m, pose.y_m, pose.z_m) + off; // ray 是世界方向；origin 是传感器在世界中的原点。
    // 2. 地图射线找最近面，先筛轴向深度差，再用面法向得到点到面残差。
    TerrainMap::Hit hit; // 接收预测命中的深度、表面交点和法向。
    if (!config_.terrain->raycast(origin, ray, d + config_.terrain_range_gate_m, hit)) { // 只往实测深度加容差这么远找地图面。
        return false; // 地图没有相近的预测回波。
    }
    if (std::abs(d - hit.depth_m) > config_.terrain_range_gate_m) { // 预测回波太近同样不能认为是同一面。
        return false; // 可能打到了地图里没有的物体或另一面墙。
    }
    const Eigen::Vector3d endpoint = origin + d * ray; // 用实测深度落出端点，而不是拿地图交点当实测。
    o.residual = hit.normal.dot(endpoint - hit.point); // 只量端点离面多远，沿面滑动不改变这个距离。
    // 3. 航向绕世界 Z 轴旋转，端点导数为 (-lever_y,lever_x,0)，与法向点乘得到 yaw 列。
    const Eigen::Vector3d lever = off + d * ray, yaw_derivative(-lever.y(), lever.x(), 0.0); // lever 从机身指向端点；绕竖直轴微转时，端点沿水平切线移动。
    o.jacobian << hit.normal.x(), hit.normal.y(), hit.normal.dot(yaw_derivative); // x、y 各移 1 m 或 yaw 微转时，沿面法向的距离变化率。
    o.normal = hit.normal; // 保存面法向，后面判断是不是只看到了朝向相同的面。
    return std::isfinite(o.residual) && std::abs(o.residual) <= config_.terrain_plane_gate_m && // 垂面距离也要落在配置容差内。
           o.jacobian.allFinite(); // 数值都可算时才贡献匹配。
}

/* ===================== 通用量测更新 ===================== */

void Estimator::update(const Eigen::MatrixXd& h, const Eigen::VectorXd& r, const Eigen::MatrixXd& rc) { // 把已通过来源检查的量测换成状态修正。
    // M 条观测要能走同一套方程：H 为 M×7，新息 r 为 M×1，观测噪声 Rc 为 M×M，且都不能有非有限值。
    if (h.cols() != 7 || h.rows() == 0 || r.size() != h.rows() || rc.rows() != h.rows() || // 对不上七维状态，或者量测数不一致，
        rc.cols() != h.rows() || !h.allFinite() || !r.allFinite() || !rc.allFinite()) { // 或噪声不是对应方阵、数据含非有限值，都不能更新。
        return; // 量测不合法时保持原估计。
    }
    // 创新为测量减预测：S=HPHᵀ+R，K=PHᵀS⁻¹，δx=K*创新。LDLT 用于求解 S。
    // H 未直接观测的状态也可能通过 P 的相关项被修正，例如速度观测可修正相关位置。
    const Eigen::Matrix<double, 7, 7> p = state_.covariance; // 取预测阶段的 P 作先验，后面的增益与误差更新用的是同一份。
    const Eigen::MatrixXd s = h * p * h.transpose() + rc; // S 把状态误差投到量测轴，再叠上传感器自己的误差。
    if (!s.allFinite()) { // 总不确定度的任意一格若溢出就不能可靠分配权重。
        return; // 不用这条量测改状态。
    }
    const Eigen::MatrixXd k = // 卡尔曼增益决定每条新息该拉动七项状态多少；这里的量测已经由调用方检查。
        p * h.transpose() * s.ldlt().solve(Eigen::MatrixXd::Identity(s.rows(), s.cols())); // 通过分解解出 S⁻¹ 对单位阵的作用，而不是直接调用求逆。
    const Eigen::VectorXd d = k * r; // 把「实测减预测」按增益换成七项状态各自要补的量。
    state_.pose.x_m += d(0); // 下标 0：东向位置加修正（m）。
    state_.pose.y_m += d(1); // 下标 1：北向位置加修正（m）。
    state_.pose.z_m += d(2); // 下标 2：高度加修正（m）。
    state_.pose.yaw_rad = wrapAngle(state_.pose.yaw_rad + d(3)); // 下标 3：偏航加修正后再折回一个圆周（rad）。
    state_.velocity_enu_mps += d.segment<3>(4); // 下标 4、5、6：东、北、升降速度一起补（m/s）。
    // Joseph 公式：(I−KH)P(I−KH)ᵀ+KRKᵀ。把两份误差都写成加法，比直接用 (I−KH)P 更不易因舍入减出负方差。
    const Eigen::Matrix<double, 7, 7> a = Eigen::Matrix<double, 7, 7>::Identity() - k * h; // A=I−KH：听完测量后，旧误差还有多少没被改掉。
    state_.covariance = a * p * a.transpose() + k * rc * k.transpose(); // A·P·Aᵀ 是剩余旧误差，K·R·Kᵀ 是测量自己带入的误差。
    state_.covariance = .5 * (state_.covariance + state_.covariance.transpose()).eval(); // 两侧镜像格取平均，去掉计算留下的微小不对称。
}
/* ===================== 曝光姿态与视觉航向 ===================== */

std::optional<Eigen::Matrix3d> Estimator::attitudeDelta(uint64_t stamp) const { // 给 ToF 和光流查从曝光机体系到最新机体系的相对旋转。
    if (!attitude_count_) { // 没有姿态历史时，按机体姿态没变处理。
        return Eigen::Matrix3d::Identity(); // 单位旋转等同于不补偿。
    }
    const auto at = [&](std::size_t i) -> const StampedAttitude& { // 二分按从旧到新的逻辑顺序找，不直接看内存顺序。
        return attitude_history_[(attitude_begin_ + i) % attitude_history_.size()]; // 越过环尾时把物理下标折回开头。
    }; // 查历史时不搬动记录。
    const auto& latest = at(attitude_count_ - 1); // 最后一条真实飞控姿态。
    if (stamp >= latest.stamp) { // 最新姿态之后没有新的可用旋转。
        return Eigen::Matrix3d::Identity(); // 保持最后一条数据，不往未来猜姿态。
    }
    if (stamp < at(0).stamp) { // 曝光早于缓冲中最早一条。
        return std::nullopt; // 有历史但不够长，不能假装没转过。
    }
    std::size_t low = 0, high = attitude_count_ - 1; // 在整个有效历史范围内找第一条不早于曝光的姿态。
    while (low < high) { // 每次排除一半，直到只剩一个时间下标。
        const auto middle = (low + high) / 2; // 用中点时间和曝光时间比较。
        if (at(middle).stamp < stamp) { // 中点仍在曝光之前，目标只能更靠后。
            low = middle + 1; // 丢掉中点及之前。
        } else { // 中点可能就是第一条不早于曝光的姿态。
            high = middle; // 保留中点，收紧右边界。
        }
    }
    const auto& right = at(low); // 找到曝光右侧那条姿态，可能正好同一时刻。
    Eigen::Quaterniond exposure = right.orientation; // 时间完全相同时直接用它。
    if (stamp != right.stamp) { // 否则曝光夹在前后两条飞控姿态之间。
        const auto& left = at(low - 1); // 紧挨右边之前的那条一定早于曝光。
        if (right.stamp - left.stamp > 100000) { // 间隔超过 100 ms，不能假定中间平滑转过去。
            return std::nullopt; // 告诉调用方没有可靠的曝光姿态。
        }
        const double fraction = static_cast<double>(stamp - left.stamp) / (right.stamp - left.stamp); // 曝光处在这段时间的几成。
        exposure = left.orientation.slerp(fraction, right.orientation); // 按四元数球面插值，不逐个欧拉角硬插。
    }
    if ((exposure.coeffs().array() == latest.orientation.coeffs().array()).all()) { // 曝光时和现在记录的旋转完全一样。
        return Eigen::Matrix3d::Identity(); // 直接使用精确单位矩阵，不让舍入造出一个假转角。
    }
    return (latest.orientation.conjugate() * exposure).toRotationMatrix(); // 先从曝光机体系转进世界，再用最新姿态的逆转回现在机体系。
}

std::optional<double> Estimator::yawDeltaSince(uint64_t stamp) const { // 给 AprilTag 单独查从曝光到最新飞控姿态实际转了多少航向。
    if (!attitude_count_) { // 没有任何原始姿态可供比较。
        return 0.0; // 按未观测到转动处理。
    }
    const auto at = [&](std::size_t i) -> const StampedAttitude& { // 按时间从旧到新访问姿态环。
        return attitude_history_[(attitude_begin_ + i) % attitude_history_.size()]; // 逻辑下标加上队头后取模得到实际存储格。
    }; // 只读取原始飞控姿态，不混入地图纠偏。
    const auto& latest = at(attitude_count_ - 1); // 视觉要追到最新一条有凭据的姿态。
    if (stamp >= latest.stamp) { // 曝光跟最新姿态一样新，或者更晚。
        return 0.0; // 保持最后一条姿态，对未知的转角不作外推。
    }
    if (stamp < at(0).stamp) { // 曝光比环里第一条还老。
        return std::nullopt; // 不允许把这一帧旧角度直接当成现在的角度。
    }
    std::size_t low = 0, high = attitude_count_ - 1; // 从整段历史开始二分查找。
    while (low < high) { // 保留可能含第一条不早于曝光的姿态的那半边。
        const auto middle = (low + high) / 2; // 取候选区间中间的逻辑下标。
        if (at(middle).stamp < stamp) { // 当前位置还在曝光之前。
            low = middle + 1; // 把左边界挪到中点下一条。
        } else { // 中点已到或越过曝光。
            high = middle; // 向左收缩而不丢掉中点。
        }
    }
    const auto& right = at(low); // 找到时间等于曝光或紧接在曝光之后的记录。
    Eigen::Quaterniond exposure = right.orientation; // 先按恰好命中该姿态处理。
    if (stamp != right.stamp) { // 时间不一致时要在前后两条之间插值。
        const auto& left = at(low - 1); // 右边那条前面就是曝光左侧的记录。
        if (right.stamp - left.stamp > 100000) { // 这段空白超过 100 ms，不可信。
            return std::nullopt; // 这帧视觉角度无法稳妥推到现在。
        }
        const double fraction = static_cast<double>(stamp - left.stamp) / (right.stamp - left.stamp); // 用曝光在两个时间戳之间的比例。
        exposure = left.orientation.slerp(fraction, right.orientation); // 先还原完整曝光姿态，再从中取航向，跨 ±π 也能处理。
    }
    const auto quatYaw = [](const Eigen::Quaterniond& q) { // 从机体到 ENU 的整套旋转中抽出航向。
        return std::atan2(2.0 * (q.w() * q.z() + q.x() * q.y()), // 第一项是机体前向轴投到北向的分量。
                          1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z())); // 第二项是东向分量，两项一起确定航向和所在象限。
    }; // 两个时刻都用同一航向定义。
    return wrapAngle(quatYaw(latest.orientation) - quatYaw(exposure)); // 最新减曝光得到有符号转角（rad），用短圆弧避免跨 ±π 跳变。
}

bool Estimator::resetYaw(uint64_t time_us, double yaw_enu_rad, double variance_rad2) { // 静态对齐已由上游算好，不在这里用曝光历史追帧。
    if (!std::isfinite(yaw_enu_rad) || !std::isfinite(variance_rad2) || variance_rad2 <= 0.0) { // 航向得是有效角度，误差方差得是正数。
        return false; // 不让坏基准覆盖当前地图航向。
    }
    if (time_us > state_.time_us) { // 给的对齐时间比内部时钟新时先对齐时间。
        advanceTo(time_us); // 推进位置和速度，不倒放旧状态。
    }
    const double wrapped = wrapAngle(yaw_enu_rad); // 先用短圆弧表示新基准角。
    state_.pose.yaw_rad = wrapped; // 直接替换状态下标 3，位置、速度不跟着转，IMU 的上一帧参考保留。
    config_.initial_pose.yaw_rad = wrapped; // 以后整滤波器复位也从这个地图航向起步。
    state_.covariance.row(3).setZero(); // 新绝对航向不继承旧的 yaw 到其他状态的误差关系。
    state_.covariance.col(3).setZero(); // 清掉镜像列，保证协方差两边仍对称。
    state_.covariance(3, 3) = variance_rad2; // 只填新航向自己的方差（rad²）。
    held_acceleration_yaw_.reset(); // 航向基准换了，不再把旧加速度旋转关系套上来。
    return true; // 静态地图航向基准已生效。
}

FusionReport Estimator::fuseYaw(uint64_t stamp_us, double yaw_enu_rad, double sigma_rad, // 输入曝光时间、曝光航向和量测标准差。
                                double gate_rad, double max_step_rad) { // 角差门限防野值，最大步长防单帧跳变。
    FusionReport report{}; // 记录本帧航向新息、补了多少和拒绝原因。
    // 曝光时间必须存在，角度必须有限，标准差、门限和限制步长都必须是有限正数。
    if (!stamp_us || !std::isfinite(yaw_enu_rad) || !std::isfinite(sigma_rad) || sigma_rad <= 0.0 || // 缺时间、角度不可算，或标准差不能表示正噪声，
        !std::isfinite(gate_rad) || gate_rad <= 0.0 || !std::isfinite(max_step_rad) || max_step_rad <= 0.0) { // 或门限、限幅不是正的有限角度，都不接受。
        report.reason = "invalid_yaw_input"; // 标出参数无效，而不是把它当成角度跳变。
        return report; // 不推进时间也不用这帧。
    }
    if (stamp_us > state_.time_us) { // 量测比滤波状态更新，就先把状态推到曝光时间。
        advanceTo(stamp_us); // 当前状态的时钟不能落在量测后面。
    }
    if (state_.time_us > stamp_us && state_.time_us - stamp_us > 500000ULL) { // 延迟超过 500 ms 直接判过期。
        report.stale = true; // 告诉上层不是质量门控，而是来得太晚。
        report.reason = "stale_yaw"; // 区分超时和历史丢失。
        return report; // 不处理半秒以前的视觉角度。
    }
    const auto dyaw = yawDeltaSince(stamp_us); // AprilTag 解算完成时飞机可能已转过一段，用飞控原始姿态历史查这段转角。
    if (!dyaw) { // 需要的姿态可能已被覆盖，或两条历史之间缺口太大。
        report.stale = true; // 无法对齐时间的旧观测不能参与融合。
        report.reason = "attitude_history_miss"; // 报告卡在补偿所需的历史。
        return report; // 留待下一张有历史覆盖的图像。
    }
    const double obs_now_yaw = wrapAngle(yaw_enu_rad + *dyaw); // 曝光航向加上拍照之后的转角，得到可以和当前状态比的航向。
    const double innov = wrapAngle(obs_now_yaw - state_.pose.yaw_rad); // 量测减预测，取较短的有符号角差（rad）。
    const double r_var = sigma_rad * sigma_rad; // 视觉标准差平方才是量测方差 R（rad²）。
    const double p_yaw = std::max(0.0, state_.covariance(3, 3)); // 取预测的偏航方差 P(3,3)，这个标量统计不使用负值。
    const double s_var = p_yaw + r_var; // 预测和量测两边的方差加起来，才是角差的总方差 S。
    report.innovation_norm = std::abs(innov); // 保留原始角差大小，限幅也不把诊断数字改小。
    if (s_var > 0.0 && std::isfinite(s_var)) { // 总方差可用才按几个标准差衡量偏差。
        report.innovation_nis = (innov * innov) / s_var; // NIS 等于偏离标准差倍数的平方；这里上报，不用它作拒绝门限。
    }
    if (std::abs(innov) > gate_rad) { // 航向用角差的绝对值门限；差得太多的单帧不信。
        report.gated = true; // 标为通过时效但未过角差检查。
        report.reason = "yaw_gate"; // 让上层看到拒绝的是角度偏离。
        return report; // 不突然把飞机朝向拉到可疑角度。
    }

    Eigen::Matrix<double, 1, 7> h = Eigen::Matrix<double, 1, 7>::Zero(); // 一条角度观测，七列对应七维状态，先全置零。
    h(0, 3) = 1.0; // 第 0 条观测直接读下标 3 的 yaw；其他状态若与 yaw 有误差相关性，仍可能间接受修正。
    Eigen::Matrix<double, 1, 1> rc; // 一条观测只有一个噪声格。
    rc(0, 0) = r_var; // 填视觉这条角度的方差（rad²）。

    /* 单步最大修正限幅：限制 K_yaw * effective_innov 幅度不超过 max_step_rad */
    double effective_innov = innov; // 先照原始角差计算。
    const double k_yaw = s_var > 1e-12 ? (p_yaw / s_var) : 0.0; // 该角度修正的份额是预测方差除以总方差，过小则不拿来算限幅。
    if (k_yaw > 1e-9 && std::abs(k_yaw * innov) > max_step_rad) { // 实际会改的角度太大时才限幅，避免一帧让飞控接到突变。
        effective_innov = std::copysign(max_step_rad / k_yaw, innov); // 反推可接受的新息大小，同时保留原修正方向。
        if (std::abs(effective_innov) > std::abs(innov)) { // 舍入也不能让这次限幅反而把误差放大。
            effective_innov = innov; // 最多恢复原来的角差。
        }
    }
    Eigen::VectorXd r_vec(1); // 只有一条 yaw 新息。
    r_vec(0) = effective_innov; // 把限幅后的角差交给滤波器。
    update(h, r_vec, rc); // 用统一增益纠偏和传播协方差。

    report.accepted = true; // 这帧航向通过所有检查并已交给滤波器。
    report.inliers = 1; // 这次只有一条有效偏航观测。
    report.fit_yaw_rad = k_yaw * effective_innov; // 返回限幅后实际要加的偏航量（rad）。
    report.reason = "accepted"; // 标记正常接受。
    return report; // 返回原始偏差、NIS 和实际修正量。
}

/* ===================== 地形候选跨帧确认 ===================== */

/**
 * @brief 多帧确认只能约束部分方向的地形候选。
 * @param observation_us 本次匹配真正贡献观测的最新帧时间，us。
 * @param candidate 本次匹配在信任域内收敛到的绝对位姿。
 * @return 连续候选已保持至少 50 ms 且相邻位置、航向差小于 3 cm、0.03 rad 时为 true。
 * @note 只维护确认状态，不修改滤波器状态；确认计时只由贡献非零观测的帧时间推进，其他传感器的
 *       空帧触发缓存重匹配时观测时间不变，不推进计时。前后两帧候选距离超过 ToF 超时窗口时重新起算。
 *       确认后保留链尾候选，后续帧仍按相邻差检查，出现跳变即重新等待确认。
 */
bool Estimator::confirmLowRankTerrainCandidate(uint64_t observation_us, const Pose3& candidate) { // 部分方向可用的候选按真实观测时间（us）确认。
    if (observation_us <= low_rank_last_us_) { // 重新匹配同一缓存帧时，既不推进计时也不覆盖上一候选。
        return false; // 没有新的支撑帧，不能把旧候选算成又确认了一次。
    }
    const bool consistent = // 需要已有候选链、前后没断太久，且新的位姿和上一帧接近。
        low_rank_since_us_ && observation_us - low_rank_last_us_ <= config_.tof_timeout_us && // 已有候选链，且本条与链尾间隔没超时。
        std::hypot(candidate.x_m - low_rank_candidate_.x_m, candidate.y_m - low_rank_candidate_.y_m) < .03 && // 平移差小于 3 cm。
        std::abs(wrapAngle(candidate.yaw_rad - low_rank_candidate_.yaw_rad)) < .03; // 航向短圆弧差小于 0.03 rad。
    if (!consistent) { // 断帧或跳变都不能沿用旧的确认时长。
        low_rank_since_us_ = observation_us; // 从本次真实观测开始重新等。
    }
    low_rank_candidate_ = candidate; // 留着这次的位姿与下次比。
    low_rank_last_us_ = observation_us; // 同时记下候选来自哪次观测，防止缓存重用虚增时间。
    return observation_us - low_rank_since_us_ >= 50000; // 真正有支撑的观测连续覆盖 50 ms 才通过。
}

/**
 * @brief 低支持全秩地形候选的跨帧确认。
 * @param observation_us 本次匹配真正贡献观测的最新帧时间，us。
 * @param state_us 候选表达的状态时间，us，用于按状态速度、状态航向变化补偿帧间运动。
 * @param candidate 本次匹配在信任域内收敛到的绝对位姿。
 * @return 观测时间连续保持至少 50 ms 且相邻候选对齐后位置、航向差小于 3 cm、0.03 rad 时为 true。
 * @note 只维护确认状态，不修改滤波器状态。确认计时只由贡献非零观测的帧时间推进：处理时间流逝、
 *       其他传感器的空帧或零信息帧都不能替代新的支撑观测。候选是按各自状态时间表达的绝对位姿，
 *       两帧之间机体已在运动，因此比较前用状态速度把上一候选对齐到本次状态时间；否则正常巡飞
 *       速度就会让正确候选互相判为跳变。航向同样按状态航向的变化补偿帧间正常转弯：曝光姿态补偿
 *       只把射线换到曝光时刻，不消除两帧候选之间机体实际转过的角度。
 */
bool Estimator::confirmSparseTerrainCandidate(uint64_t observation_us, uint64_t state_us, // 两个 us 时钟各有用途：观测时间用于确认，状态时间用于补正常运动。
                                              const Pose3& candidate) { // candidate 是这次从少量测点配出的绝对位姿。
    if (observation_us <= sparse_last_us_) { // 不论处理时钟走了多久，同一帧不能证明候选又稳定了一次。
        return false; // 回看旧帧不算追加新证据。
    }
    bool consistent = false; // 没有可比较的上次候选，默认不能确认。
    if (sparse_since_us_ && observation_us - sparse_last_us_ <= config_.tof_timeout_us) { // 只有旧候选仍接得上时才值得比较。
        const double gap = state_us > sparse_state_us_ ? (state_us - sparse_state_us_) * 1e-6 : 0.0; // 两份候选表达时刻之差（s），不把旧候选倒推。
        const double predicted_x = sparse_candidate_.x_m + state_.velocity_enu_mps.x() * gap; // 补上间隔内正常的东向运动。
        const double predicted_y = sparse_candidate_.y_m + state_.velocity_enu_mps.y() * gap; // 补上间隔内正常的北向运动。
        const double predicted_yaw = // 先把上一候选也转到本次状态时刻，再拿来和新候选比。
            sparse_candidate_.yaw_rad + wrapAngle(state_.pose.yaw_rad - sparse_state_yaw_); // 两次状态航向的短圆弧差代表帧间正常转弯。
        consistent = std::hypot(candidate.x_m - predicted_x, candidate.y_m - predicted_y) < .03 && // 去掉正常平移后还差不到 3 cm。
                     std::abs(wrapAngle(candidate.yaw_rad - predicted_yaw)) < .03; // 去掉正常转弯后还差不到 0.03 rad。
    }
    if (!consistent) { // 新候选与正常运动后应该到的位置不符。
        sparse_since_us_ = observation_us; // 重新起算连续确认时长。
    }
    sparse_candidate_ = candidate; // 留下本次匹配结果作下次的比较对象。
    sparse_last_us_ = observation_us; // 用真正贡献信息的帧时间去重。
    sparse_state_us_ = state_us; // 留下本候选的状态时刻用于下次外推。
    sparse_state_yaw_ = state_.pose.yaw_rad; // 记住当前状态航向，供下次算出期间的转角。
    return observation_us - sparse_since_us_ >= 50000; // 候选连续一致至少 50 ms 才允许进入滤波。
}

/* ===================== ToF 结构融合 ===================== */

FusionReport Estimator::fuseTof(const TofFrame& frame, bool bounded_recovery) { // 从深度配对找能说明位姿偏差的方向，再交给滤波器纠正。
    FusionReport report; // 保存几何、残差、接受或拒绝及恢复条件。
    report.bounded_recovery_requested = bounded_recovery; // 记录这帧是否允许尝试超出正常步长的候选。
    if (!bounded_recovery) { // 切回普通匹配时不继承恢复模式的确认进度。
        terrain_recovery_since_us_ = terrain_recovery_last_us_ = 0; // 清空恢复候选链的首尾时间。
    }
    // 低秩与低支持全秩候选链只在“等待确认”或“确认后融合”两种结果中保留。其余返回（帧过期、
    // 重复、姿态缺失、样本不足、法向不独立、支持流失、残差、信任域、恢复门限、结构不可观测）
    // 都中断候选链，下一次匹配重新计时，不能继承中断前的 50 ms。
    struct CandidateChainGuard { // 从函数任意出口离开时收尾，防止某个早退漏掉清理。
        uint64_t& since; // 引用候选链的首帧时间（us）。
        uint64_t& latest; // 引用最近一次贡献观测的时间（us）。
        uint64_t* state{nullptr}; // 少点候选还需清掉位姿的状态时刻；其他候选不需要。
        bool keep{false}; // 默认认为这次匹配没有延续证据链。
        ~CandidateChainGuard() { // 正常返回、等待确认和提前拒绝都会走到这里。
            if (!keep) { // 只有匹配流程明确保留时才留下进度。
                since = latest = 0; // 清空候选链的起止。
                if (state) { // 这一类候选保存了额外的表达时刻。
                    *state = 0; // 一并丢掉用于运动补偿的时间。
                }
            }
        }
    } low_rank_guard{low_rank_since_us_, low_rank_last_us_}, // 单独维护只能约束部分方向的候选。
        sparse_guard{sparse_since_us_, sparse_last_us_, &sparse_state_us_}; // 单独维护点太少但三方向齐全的候选。
    // 先确认传感器下标合法再访问它的最近时间；零时间、倒序或重复帧都不进缓存。
    const std::size_t sensor_count = config_.tof_mounts.size();
    if (frame.sensor_index < 0 || static_cast<std::size_t>(frame.sensor_index) >= sensor_count || !frame.time_us ||
        frame.time_us <= last_tof_us_[frame.sensor_index]) { // 同一路时间没往前走也不是新帧。
        report.stale = true; // 这帧不能当作新输入。
        report.reason = "tof_invalid_or_duplicate"; // 提示时间或来源检查失败。
        return report; // 保留已有 ToF 缓存不动。
    }
    advanceTo(frame.time_us); // 新帧可推进滤波时钟，迟到帧不会让状态倒退。
    if (!fresh(frame.time_us, config_.tof_timeout_us)) { // 和推进后的状态时刻比，太旧就不能参与当前匹配。
        report.stale = true; // 标记已超过 ToF 保鲜窗口。
        report.reason = "tof_stale"; // 与尚在窗口内的重复帧区分。
        return report; // 不用过时深度替掉该路缓存。
    }
    last_tof_us_[frame.sensor_index] = frame.time_us; // 只更新收到这一路的去重时钟。
    tof_cache_[frame.sensor_index] = frame; // 存下整帧，允许等其他方向的回波互补。
    struct ConfirmationGuard { // 受限恢复的全秩候选有自己的确认链。
        uint64_t& since; // 引用本链首帧时间（us）。
        uint64_t& latest; // 引用本链最后一帧时间（us）。
        bool keep{false}; // 只有仍在等待连续确认时需要保留这条链。
        ~ConfirmationGuard() { // 这个守卫从成功收到当前帧后开始生效。
            if (!keep) { // 不处于确认等待时清进度。
                since = latest = 0; // 不让别的匹配继承旧头尾。
            }
        }
    } confirmation{terrain_recovery_since_us_, terrain_recovery_last_us_}; // 把守卫绑到恢复候选的两个时间字段。
    std::vector<std::optional<Eigen::Matrix3d>> attitude_deltas(sensor_count); // 每路待用帧各有一个曝光相对旋转，缺失用空值区分。
    std::vector<bool> rotated(sensor_count); // 标记哪一路确实需要转矩阵。
    bool missing_attitude = false, exposure_ready = false; // 分别记录有帧缺历史、有帧可做曝光对齐。
    for (const auto& cached : tof_cache_) {
        // 无效、过期、或已进过 EKF 的帧不能再贡献一次信息。
        if (cached.sensor_index < 0 || !fresh(cached.time_us, config_.tof_timeout_us) || // 缓存可能还空着，也可能放过期了。
            cached.time_us <= assimilated_tof_us_[cached.sensor_index]) { // 已经计权过的帧也不用。
            continue; // 这一路先留空，检查其余方向。
        }
        const auto index = cached.sensor_index; // 用硬件方向把旋转和深度缓存对应起来。
        attitude_deltas[index] = attitudeDelta(cached.time_us); // 找到曝光时的机体朝向相对现在转过多少。
        if (!attitude_deltas[index]) { // 有历史但覆盖不到这帧，不能猜它拍下时的角度。
            missing_attitude = true; // 后面如果都无法匹配，可以据此报告历史不足。
            continue; // 不妨碍另一路有历史的帧参与。
        }
        exposure_ready = true; // 至少一路具有可用的曝光姿态。
        rotated[index] = !attitude_deltas[index]->isIdentity(0); // 相对角度是精确单位矩阵就不为它多乘一次。
    }
    // 1. 以预测位姿为起点，对缓存中的新鲜帧做最多五轮鲁棒点到线/点到面匹配。
    const Pose3 prior = state_.pose; // 匹配前的预测位姿仍是 EKF 的先验。
    Pose3 working = prior; // 只在这份副本上试着贴近地图，过门前不改正式状态。
    Eigen::Matrix3d info = Eigen::Matrix3d::Zero(), modes = Eigen::Matrix3d::Identity(); // info 累加 x/y/yaw 信息；modes 每列存一个组合方向。
    Eigen::Vector3d values = Eigen::Vector3d::Zero(); // 各方向的特征值，越大说明沿该方向越能看出误差。
    int count = 0, rank = 0; // count 是配对点数；rank 是真正看得清的位姿方向数（0..3）。
    double sum_squared = 0; // 保存所有通过配对的距离误差平方和（m²）。
    // 迭代支持保留：记录每次线性化真正贡献观测的 (sensor,cell) 集合，与首次成功线性化比较。
    const std::size_t cell_count = sensor_count * kTofCellCount;
    std::vector<bool> pass_support(cell_count), initial_support(cell_count); // 按每路 64 个像素排开，分别记录本轮与初轮配对。
    int pass_support_count = 0, initial_support_count = 0; // 统计本轮配对数和初次配对数。
    // 对 [x,y,yaw] 一阶有信息的 (sensor,cell) 集合：地面回波等零雅可比返回只算支持与内点，
    // 不算结构信息，不能用来把候选凑到整秩稠密门限，也不能推进候选确认的观测时间。
    std::vector<bool> pass_informative(cell_count); // 标出确实能提供 x、y 或 yaw 信息的像素。
    int informative_count = 0; // 统计真正有定位信息的点数，不靠地面回波凑数。
    bool initial_support_taken = false; // 首轮成功匹配的支持表只截取一次。
    const auto linearize = [&](Eigen::Vector3d& step) { // 在当前试探位姿附近，算往哪边挪一点会更贴地图。
        info.setZero(); // 每次位姿变动都重新配对，不能把同一批像素重复累加进信息矩阵。
        Eigen::Vector3d gradient = Eigen::Vector3d::Zero(); // 存东移、北移、转航向分别会怎样改变这轮总误差。
        count = 0; // 从头数本轮匹配到几个有效点。
        sum_squared = 0; // 从头累加本轮距离平方。
        int independent_normals = 0; // 到 2 才表示看到了不近似平行的两种表面。
        Eigen::Vector3d first_normal = Eigen::Vector3d::Zero(); // 暂存第一面法向，后面的面跟它比朝向。
        std::fill(pass_support.begin(), pass_support.end(), false);
        pass_support_count = 0; // 配对数随新位姿重新统计。
        std::fill(pass_informative.begin(), pass_informative.end(), false);
        informative_count = 0; // 新一轮也重新统计有效约束点。
        const auto current_rotation = rotation(working.roll_rad, working.pitch_rad, working.yaw_rad); // 用试探朝向把机体点转到 ENU。
        for (const auto& cached : tof_cache_) { // 只遍历已通过年龄和曝光姿态检查的方向。
            if (cached.sensor_index < 0 || !attitude_deltas[cached.sensor_index]) { // 没有对应的旋转条目就不作匹配。
                continue; // 检查下一路缓存。
            }
            // 各传感器帧可能在不同时间采样；按当前速度回退到曝光时刻，避免把运动误当成地图误差。
            const double age = (state_.time_us - cached.time_us) * 1e-6; // 距采样过了多少秒。
            Pose3 exposure_pose = working; // 从本轮试探位置回算到这一路的采样时刻。
            exposure_pose.x_m -= state_.velocity_enu_mps.x() * age; // 减去这段的东向位移。
            exposure_pose.y_m -= state_.velocity_enu_mps.y() * age; // 减去这段的北向位移。
            exposure_pose.z_m -= state_.velocity_enu_mps.z() * age; // 减去这段的升降位移。
            Eigen::Matrix3d exposure_rotation = current_rotation; // 没有相对转动就沿用当前姿态。
            if (rotated[cached.sensor_index]) { // 有相对转动时，射线先从曝光机体系转到当前机体系。
                exposure_rotation *= *attitude_deltas[cached.sensor_index]; // 再由当前试探姿态转进世界系，组合为一次矩阵乘法。
            }
            for (int cell = 0; cell < kTofCellCount; ++cell) { // 一路 ToF 的 8×8 束光逐束尝试配对。
                LineObservation observation; // 接收这一束的距离误差、导数和地形法向。
                const bool observed = // 有三角网格就配对到面，否则配对到有限墙段。
                    config_.terrain // 地图类型决定怎么解释这束回波。
                        ? terrainObservation(cached, cell, exposure_pose, exposure_rotation, observation) // 按射线找三角面，再量到面的距离。
                        : lineObservation(cached, cell, exposure_pose, exposure_rotation, observation); // 没有网格时，用落点找平面图上的墙段。
                if (!observed) { // 无回波、范围不合适或找不到对应物，就不参加。
                    continue; // 一束光失败不用丢整帧。
                }
                const auto support_index = static_cast<std::size_t>(cached.sensor_index) * kTofCellCount + cell;
                if (!pass_support[support_index]) { // 这束光首次在本轮配上地图。
                    pass_support[support_index] = true; // 做个标记，后续检查试探位姿有没有丢掉它。
                    ++pass_support_count; // 统计已配对的像素。
                }
                if (!pass_informative[support_index] && observation.jacobian.norm() > 1e-9) { // 如果挪 x、y 或转 yaw 真的能改这个误差才算有信息。
                    pass_informative[support_index] = true; // 与仅仅有有效回波的支持表分开。
                    ++informative_count; // 用有效约束点的总数判断几何证据够不够。
                }
                if (config_.terrain) { // 三角网格还要确认看到的表面朝向不全一样。
                    if (first_normal.squaredNorm() < 0.5) { // 起初法向是零，首次找到有效单位法向时存起来。
                        first_normal = observation.normal; // 后面的点以这一面为基准。
                    } else if (independent_normals < 2 && // 已找到第二个独立朝向就不再比较。
                               first_normal.cross(observation.normal).norm() > 0.20) { // 单位法向的叉积大小是夹角正弦，够大才不算近似平行。
                        independent_normals = 2; // 找到至少两种方向的表面。
                    }
                }
                // 信息矩阵 I=ΣwJᵀJ、梯度 g=ΣwJᵀr；这里只优化 [x,y,yaw]，高度由独立观测提供。
                const double weight = // 少数射线若打到移动物体，大残差会被 Huber 降权，不让它们主导对齐。
                    huber(observation.residual, config_.tof_sigma_m) / std::pow(config_.tof_sigma_m, 2); // 先按残差可靠性降权，再除以测距方差。
                info += weight * observation.jacobian.transpose() * observation.jacobian; // JᵀJ 给出这束光说明了哪些改动方向、各有多强。
                gradient += weight * observation.jacobian.transpose() * observation.residual; // Jᵀr 指出各方向再走一点会让误差增还是减。
                sum_squared += observation.residual * observation.residual; // 诊断保留原误差大小，不被降权掩盖。
                ++count; // 记一个地图配对成功的回波。
            }
        }
        if (count < (config_.terrain ? 8 : 2)) { // 地形至少 8 个回波，墙线至少 2 个，才考虑求位姿。
            report.stale = missing_attitude && !exposure_ready; // 有帧缺历史、其余都不可用时，归因为缺曝光姿态。
            report.degenerate = !report.stale; // 否则是有可用曝光，配对几何却不足。
            report.reason = report.stale ? "tof_attitude_history_missing" : "too_few_structural_returns"; // 两类问题提供不同诊断。
            return false; // 这轮无法给出可信的修正方向。
        }
        // 相邻像素共享系统误差，按每 8 个像素最多贡献一个独立样本，避免信息量虚高。
        const double correlated = std::max(1.0, count / 8.0); // 少量点不额外缩放，点多时不把每像素都当成独立凭据。
        info /= correlated; // 下调总信息量，滤波器不会因为同一面墙的相邻像素太多而过度自信。
        gradient /= correlated; // 梯度也用同一尺度，避免平白改掉这轮应走的步长。
        // 2. I 的特征向量给出约束方向，特征值表示信息强度。单墙通常缺沿墙方向信息；
        //    例如东西走向的北墙只能直接看出南北墙距和航向，沿墙滑动的 x 不由这面墙观测。
        //    只在看得清的方向求 δ=−I⁺g，不拿微弱信息硬除出一个很大的位移。
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(info); // 对称的 3×3 信息矩阵可拆成三个互相垂直的方向。
        if (solver.info() != Eigen::Success) { // 方向和强度没算出来时没有可靠步长。
            report.reason = "structure_eigen_failure"; // 报告分解失败，而不是说传感器没点。
            return false; // 不走这一步。
        }
        values = solver.eigenvalues(); // 从弱到强的三个信息强度，values(2) 最大。
        modes = solver.eigenvectors(); // 每列各带东、北、偏航三个分量，与对应特征值同序。
        const double threshold = std::max(0.1, values(2) * (config_.terrain ? 1e-3 : 1e-4)); // 既看绝对强度，也过滤相对最强方向很弱的项；地形门限更严。
        step.setZero(); // 从零东移、北移和偏航改动开始。
        rank = 0; // 从零个可信方向开始数。
        for (int axis = 0; axis < 3; ++axis) { // 逐个判断三个组合方向。
            if (values(axis) > threshold) { // 这根轴上的误差能从深度变化看出来。
                ++rank; // 保留一维可观测信息。
                step -= modes.col(axis) * (modes.col(axis).dot(gradient) / values(axis)); // 梯度投到这根轴、除以信息强度，朝减小误差的方向走。
            }
        }
        if (!rank) { // 三个组合方向全看不清。
            report.degenerate = true; // 这是有匹配点但没有能用的定位几何。
            report.reason = "structure_unobservable"; // 区分无法定方向和回波不足。
            return false; // 一个方向都不能交给 EKF。
        }
        if (config_.terrain && independent_normals < 2) { // 三角网格只有一类法向时，不接受它给出的位姿。
            report.degenerate = true; // 标出几何退化。
            report.gated = true; // 这条地形观测被额外的表面几何条件拦住。
            report.reason = "terrain_normals_not_independent"; // 解释没有找到不平行的第二类表面。
            return false; // 这与墙线模式允许部分方向融合不同。
        }
        if (config_.terrain && !initial_support_taken) { // 只在首轮地形配对通过检查时记一次。
            initial_support = pass_support; // 保存那时配上的像素编号。
            initial_support_count = pass_support_count; // 保存数量供后面算保留比例。
            initial_support_taken = true; // 后续试探位姿不能覆盖这个对照组。
        }
        return true; // 已得到局部步长和能观察到的方向，可继续试探或融合。
    }; // 当前试探位姿改变后，应重新调用来更新配对和导数。
    for (int iteration = 0; iteration < 5; ++iteration) { // 最多试五轮；位姿动过后，附近的墙或面可能不同。
        Eigen::Vector3d step; // 三项依次是本轮东移、北移和航向改动。
        if (!linearize(step)) { // 这一轮若找不到可靠的方向，不能用旧步长凑数。
            return report; // 详细失败原因已由配对过程填写。
        }
        report.inliers = count; // 保留本轮配上的回波数。
        report.innovation_norm = std::sqrt(sum_squared / count); // 报告各回波距离误差的均方根（m）。
        step *= std::min(1.0, 0.2 / std::max(step.norm(), 1e-9)); // 步长向量的范数最多到 0.2；近零时不给分母除零。
        // 地形匹配的接受位姿必须已经在本轮线性化中评估过：收敛或到达最后一轮都不再施加该步，
        // 否则被检查的 (sensor,cell) 支持与残差对应上一轮位姿，而 shift 已经包含这一轮位移。
        // 点到线匹配保持原有流程，收敛时的微小步仍然施加。
        const bool converged = step.norm() < 1e-5; // 足够小就认为已贴近局部最优解。
        if (config_.terrain && (converged || iteration == 4)) { // 地形最终位姿必须是已实际检查过匹配支持的那个。
            break; // 不再应用没机会重新检查的最后一步。
        }
        working.x_m += step.x(); // 试探候选东向挪一点。
        working.y_m += step.y(); // 试探候选北向挪一点。
        working.yaw_rad = wrapAngle(working.yaw_rad + step.z()); // 试转航向，角度仍收在同一圆周。
        if (converged) { // 墙线模式到这里已经应用了最后微小步。
            break; // 不再重做几乎相同的匹配。
        }
    }
    // 本次匹配真正对 [x,y,yaw] 贡献信息的最新帧时间。候选确认的 50 ms 窗口只由它推进：其他传感器
    // 的空帧或零雅可比帧会重新匹配缓存里的旧帧，观测时间不变，不能用调用时刻的状态时间冒充新观测。
    uint64_t support_latest_us = 0; // 只用真正贡献地图约束的帧推进确认时钟。
    for (const auto& cached : tof_cache_) { // 筛一遍所有缓存。
        if (cached.sensor_index >= 0 && attitude_deltas[cached.sensor_index]) { // 只检查参与本次匹配的有效方向。
            const auto base = static_cast<std::size_t>(cached.sensor_index) * kTofCellCount; // 这一方向的像素在信息表中的起点。
            for (int cell = 0; cell < kTofCellCount; ++cell) { // 逐束查看是否真正提供了位置或航向信息。
                if (pass_informative[base + cell]) { // 一帧只要有一个有效约束点，采样时间就有凭据。
                    support_latest_us = std::max(support_latest_us, cached.time_us); // 保留所有贡献帧中最新的时间（us）。
                    break; // 同一路的其他像素时间相同，不必继续数。
                }
            }
        }
    }
    // 3. 支持保留、残差 RMS 和位姿信任域共同检查匹配可信度，避免错误表面关联引起大幅跳变。
    Eigen::Vector3d shift(working.x_m - prior.x_m, working.y_m - prior.y_m, // 算试出来的位置比先验东、北各挪了多少。
                          wrapAngle(working.yaw_rad - prior.yaw_rad)); // 第三个分量是航向短圆弧差，不是高度。
    report.fit_rank = rank; // 记录匹配看清了几个方向。
    report.fit_translation_m = shift.head<2>().norm(); // 两个水平位移分量合成总改动（m）。
    report.fit_yaw_rad = shift.z(); // 报告原候选相对先验的航向改动（rad）。
    report.fit_dx_m = shift.x(); // 保留候选的有符号东向位移（m）。
    report.fit_dy_m = shift.y(); // 保留候选的有符号北向位移（m）。
    // 信任域内的普通地形匹配比较初次与末次线性化的 (sensor,cell) 支持：位移后残差只在仍然关联
    // 上的少数点上计算，低残差因此不能证明关联正确；支持大面积流失时直接拒绝，不更新状态、
    // 协方差、绝对参考与已融合时间。超出信任域的位移仍由 bounded recovery 的既有候选门槛处理。
    if (config_.terrain && initial_support_count > 0 && // 只对仍在正常允许步长内的地形候选做常规支持保留检查。
        shift.head<2>().norm() <= config_.terrain_max_translation_update_m && // 东北合位移不超过普通限幅（m）。
        std::abs(shift.z()) <= config_.terrain_max_yaw_update_rad) { // 航向改动也不超过普通限幅（rad）。
        int retained = 0; // 数初次配对后最终还配上的像素。
        for (std::size_t index = 0; index < cell_count; ++index) {
            if (initial_support[index] && pass_support[index]) { // 同一束光要在首轮和末轮都留着。
                ++retained; // 新出现的配对不能冒充旧证据仍在。
            }
        }
        report.support_initial = initial_support_count; // 报告开始有多少配对。
        report.support_retained = retained; // 报告最后留下其中多少。
        if (retained * 5 < initial_support_count * 4) { // 少于原来的 80% 时，低残差可能只是挑剩了好看的点。
            report.gated = true; // 不接受缺少支撑的地形候选。
            report.degenerate = true; // 末轮证据不足以支持位姿。
            report.reason = "terrain_support_retention_gate"; // 指明是配对丢得过多。
            return report; // 不让这个候选改变 EKF 状态。
        }
    }
    if (!std::isfinite(sum_squared) || count < 1 || // 总误差必须能算，至少也得有一个匹配点。
        std::sqrt(sum_squared / count) > (config_.terrain ? config_.terrain_plane_gate_m : 0.20)) { // 地形用配置距离门限，墙线用 0.20 m。
        report.gated = true; // 候选与地图整体差得太远，拒绝融合。
        report.degenerate = true; // 这一组地图关系不够可信。
        report.reason = "tof_residual_gate"; // 区分整体残差和回波数之类的问题。
        return report; // 不应用误差过大的候选。
    }
    bool recovering = false; // 默认是正常局部修正，只有过了额外条件才按受限恢复处理。
    if (config_.terrain && (shift.head<2>().norm() > config_.terrain_max_translation_update_m || // 候选东、北合位移太大，
                            std::abs(shift.z()) > config_.terrain_max_yaw_update_rad)) { // 或转得太多，先拒绝直接跳到这份位姿。
        report.gated = true; // 超了普通匹配允许的范围。
        report.degenerate = true; // 暂不把这个大改动视为可信匹配。
        report.reason = "terrain_update_trust_region"; // 报告是位姿改动超限而非距离本身无效。
        if (!bounded_recovery) { // 未开启分步恢复就不再放宽。
            report.recovery_gate = "disabled"; // 记录恢复通道没有打开。
            return report; // 不修改位姿或协方差。
        }
        if (rank < 3 || count < 24) { // 大改动需要三个方向齐全，并且至少 24 个配对。
            report.recovery_gate = "candidate_geometry"; // 当前证据不够支持恢复。
            return report; // 不凭弱匹配跑远。
        }
        if (shift.head<2>().norm() > 2 * config_.terrain_max_translation_update_m) { // 恢复候选最多放宽到正常平移门限的两倍。
            report.recovery_gate = "candidate_translation"; // 这个候选连放宽后也太远。
            return report; // 不尝试把它截短后融合。
        }
        if (std::abs(shift.z()) > config_.terrain_max_yaw_update_rad) { // 平移可放宽，但候选的原始航向不能超限。
            report.recovery_gate = "candidate_yaw"; // 记录超的是转角。
            return report; // 避免靠截短平移掩盖错误航向。
        }
        const Pose3 candidate = working; // 保存未截断的原始位姿，用来与下一帧的大范围候选比。
        const int candidate_count = count; // 记住原候选有多少回波，稍后看截短丢掉多少。
        // 每次实际融合仍限制在原信任域内，并在截断位置重新建立对应面、残差和信息矩阵。
        shift *= config_.terrain_max_translation_update_m / shift.head<2>().norm(); // 等比例缩小东移、北移和转角，让平移正好落回正常步长边界。
        working.x_m = prior.x_m + shift.x(); // 截短后的东向试探位置。
        working.y_m = prior.y_m + shift.y(); // 截短后的北向试探位置。
        working.yaw_rad = wrapAngle(prior.yaw_rad + shift.z()); // 航向也按同一缩放量试转。
        Eigen::Vector3d step; // 接收重算步长；这里主要是重新检查截短位姿的配对和信息。
        if (!linearize(step)) { // 在缩短后的位置，原本看到的墙面可能已不合适。
            report.recovery_gate = "clipped_linearization"; // 标明在截短位置找不到可靠的地图关系。
            return report; // 原候选有证据不能替截短位置过门。
        }
        if (rank < 3 || count < 24 || count * 5 < candidate_count * 4) { // 仍需三个方向、至少 24 点，且配对数至少是原来的 80%。
            report.recovery_gate = "clipped_geometry"; // 缩短步长后几何证据不再够用。
            return report; // 等更稳定的恢复候选。
        }
        if (std::sqrt(sum_squared / count) > config_.tof_sigma_m) { // 恢复步还要求距离均方根不超过 ToF 标准差。
            report.recovery_gate = "clipped_residual"; // 在截短位置仍贴不住地图。
            return report; // 不把这一步交给 EKF。
        }
        const bool consistent = // 比较未缩短的候选，看多帧是否都指向同一个位置。
            terrain_recovery_since_us_ && frame.time_us > terrain_recovery_last_us_ && // 已有候选且时间必须向前走。
            frame.time_us - terrain_recovery_last_us_ <= config_.tof_timeout_us && // 两帧间不能断档。
            std::hypot(candidate.x_m - terrain_recovery_candidate_.x_m, // 计算两候选之间的东向位移。
                       candidate.y_m - terrain_recovery_candidate_.y_m) < .03 && // 候选水平位置差小于 3 cm。
            std::abs(wrapAngle(candidate.yaw_rad - terrain_recovery_candidate_.yaw_rad)) < .03; // 候选航向差小于 0.03 rad。
        if (!consistent) { // 候选不连续或跳得太大。
            terrain_recovery_since_us_ = frame.time_us; // 从本帧重新计时。
        }
        terrain_recovery_candidate_ = candidate; // 下次仍比较未缩短的目标位姿。
        terrain_recovery_last_us_ = frame.time_us; // 记下上一条有效候选来自哪一帧。
        if (frame.time_us - terrain_recovery_since_us_ < 50000) { // 尚未连续观察到 50 ms。
            confirmation.keep = true; // 这次可以续上证据链，早退也不清掉它。
            report.recovery_gate = "confirmation"; // 当前只差消抖确认时间。
            report.reason = "terrain_recovery_pending"; // 对外说明还在等待连续的恢复候选。
            return report; // 有证据但不够长，先不改变滤波状态。
        }
        recovering = true; // 允许以受限位移继续走剩余的滤波检查。
        report.gated = false; // 通过额外条件后撤掉原先的普通步长拒绝标记。
        report.degenerate = false; // 受限匹配仍有三个可信方向。
        terrain_recovery_since_us_ = terrain_recovery_last_us_ = 0; // 下一次大范围恢复必须重新确认。
    }
    // 低秩匹配只约束部分方向：信任域内的单个候选可以沿不可观测方向漂移。
    // 相邻帧候选在 50 ms 观测跨度内未保持 3 cm/0.03 rad 一致时拒绝本次匹配，位姿、协方差、
    // 已融合时间和累计信息都不更新；确认后按相邻差继续检查，出现跳变重新等待确认。
    if (config_.terrain && rank < 3) { // 有些方向看不清，不能信单帧凑出来的解。
        const bool confirmed = confirmLowRankTerrainCandidate(support_latest_us, working); // 用实际贡献信息的帧时间确认候选是否稳定。
        low_rank_guard.keep = true; // 正在等待或刚通过确认时，后续还要沿用链尾作比较。
        if (!confirmed) { // 还不符合候选变化与时间要求。
            report.gated = true; // 当前量测暂缓，不是拒绝缓存这一帧。
            report.degenerate = true; // 报告本来就缺某些几何方向。
            report.reason = "terrain_low_rank_confirmation_pending"; // 区分低秩等待与点少等待。
            return report; // 不把未经确认的约束送进融合。
        }
    }
    // 低支持的整秩候选同样要求跨帧确认：不足 bounded recovery 候选几何门限（24 点）的帧可以用
    // 很少的端点把残差压到毫米级，但按点选最近面的关联在半米级位置上并不唯一，单帧就改写航向会
    // 把关联误差直接写进状态。门限按真正贡献 [x,y,yaw] 信息的返回数计，地面零雅可比回波不能把
    // 低支持帧凑成稠密帧。对比的是按状态速度、状态航向变化对齐后的候选链，与链条相差超过
    // 3 cm/0.03 rad，或贡献信息的帧时间未连续覆盖 50 ms 时只记录候选，不更新位姿、协方差、
    // 已融合时间、绝对定位时间与结构定位等级。
    if (config_.terrain && rank >= 3 && !recovering && informative_count < 24) { // 方向虽全，但有效点少于 24；恢复分支已有独立确认。
        const bool confirmed = confirmSparseTerrainCandidate(support_latest_us, state_.time_us, working); // 先补帧间平移和转弯，再确认前后候选是否一致。
        sparse_guard.keep = true; // 承接这次候选链，供下一帧继续比较。
        if (!confirmed) { // 还不能排除这几束光碰巧配错了面。
            report.gated = true; // 等到更多独立时间的证据再改位姿。
            report.reason = "terrain_low_support_confirmation_pending"; // 说明是匹配支持少导致的等待。
            return report; // 位姿和协方差仍不用这次候选更新。
        }
    }
    if (structural_information_us_ && frame.time_us > structural_information_us_) { // 有旧信息且本帧时间更晚时，先让旧信息随时间变淡。
        const double dt = (frame.time_us - structural_information_us_) * 1e-6; // 换成秒再算衰减。
        structural_information_ *= std::exp(-std::min(dt, 10.0) / 2.0); // 时间常数 2 s，衰减计算最多按 10 s 的间隔。
    }
    structural_information_ += info; // 叠加本次几何信息，供诊断过去有没有从不同角度看过地图。
    structural_information_us_ = frame.time_us; // 留下本次叠加用的帧时间（us）。
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> cumulative_solver(structural_information_); // 对累计量也拆成三个有强弱的方向。
    int cumulative_rank = 0; // 分解失败或方向太弱时保留零。
    if (cumulative_solver.info() == Eigen::Success) { // 拆出了可信的特征值才统计。
        const auto cumulative_values = cumulative_solver.eigenvalues(); // 三个累计方向的强度由小到大排。
        const double cumulative_threshold = std::max(0.1, cumulative_values(2) * 1e-4); // 同时剔除绝对太弱和远弱于最大值的方向。
        for (int axis = 0; axis < 3; ++axis) { // 逐个算累计看清几个方向。
            if (cumulative_values(axis) > cumulative_threshold) { // 该方向的历史信息已超过诊断门槛。
                ++cumulative_rank; // 加一个诊断秩，不用它刷新绝对 XY。
            }
        }
    }
    // 4. 将位移投影到可观测特征方向，作为 EKF 低维伪观测，噪声约为 1/特征值。
    //    rank<3 时仍能更新部分方向，因此 accepted 与 degenerate 可以同时为真。
    Eigen::MatrixXd h = Eigen::MatrixXd::Zero(rank, 7), noise = Eigen::MatrixXd::Zero(rank, rank); // 每个看清的方向占一条量测，H 仍有七列；R 在这些方向上是对角的。
    Eigen::VectorXd residual(rank); // 各方向的新息是拟合改动在该方向上的投影。
    int row = 0; // 只给过门方向占行，不给掉下去的方向塞一条假观测。
    const double threshold = std::max(0.1, values(2) * (config_.terrain ? 1e-3 : 1e-4)); // 使用最终匹配的最大特征值和原筛选门限。
    for (int axis = 0; axis < 3; ++axis) { // 从全部组合方向中挑出能可靠量到的那些。
        if (values(axis) > threshold) { // 这根轴可以变成一条 EKF 量测。
            h(row, 0) = modes(0, axis); // 地图匹配索引 0 是 x，填到七维的第 0 列。
            h(row, 1) = modes(1, axis); // 地图匹配索引 1 是 y，填到七维的第 1 列。
            h(row, 3) = modes(2, axis); // 地图匹配索引 2 是 yaw，放进七维的第 3 列，不是高度第 2 列。
            residual(row) = modes.col(axis).dot(shift); // 拟合结果比预测沿这根轴多走了多少。
            noise(row, row) = std::max(1.0 / values(axis), 1e-4); // 信息越强，等效测量方差越小，但不能信成零误差。
            ++row; // 下一条观测填下一行。
        }
    }
    if (recovering) { // 匹配改动限幅后，还得保证乘过卡尔曼增益的实际改动也没越界。
        const Eigen::VectorXd correction = // 先试算 K·r，不动正式状态。
            state_.covariance * h.transpose() * // 量测方向通过状态相关性影响七项改动。
            (h * state_.covariance * h.transpose() + noise).ldlt().solve(residual); // 这里解 S⁻¹r，再乘左边的 PHᵀ。
        if (!correction.allFinite() || // 任何非有限修正都不能写回。
            correction.head<2>().norm() > config_.terrain_max_translation_update_m || // 实际东、北修正合起来不能跨过正常平移边界。
            std::abs(correction(3)) > config_.terrain_max_yaw_update_rad) { // 第 3 项实际偏航改动也要限住。
            report.gated = true; // 最终滤波步不合格。
            report.recovery_gate = "filter_step"; // 指出失败发生在乘过增益之后。
            report.reason = "terrain_recovery_filter_step_gated"; // 区分最终修正越界与候选越界。
            return report; // 不应用这次状态修正。
        }
    }
    update(h, residual, noise); // 只把有证据的方向交给 EKF；其他分量若相关，只能经 P 间接变化。
    state_.degenerate_geometry = rank < 3; // 有融合不等于三个方向都看清。
    // 每帧深度只计权一次；若本次因几何退化未能单独定位，仍保留缓存等待互补方向。
    for (const auto& cached : tof_cache_) { // 成功融合后检查所有参与这次尝试的缓存帧。
        if (cached.sensor_index >= 0 && attitude_deltas[cached.sensor_index]) { // 只标记通过时效和姿态检查的帧。
            assimilated_tof_us_[cached.sensor_index] = cached.time_us; // 帧打上已用时间，下次不能对同一份数据再次加权。
        }
    }
    // 衰减累计信息只用于诊断，不能把当前不可观测的 XY 方向当作可用的绝对定位来源。
    // 5. Schur 补 Ixy-Ixy,yaw*Iyaw,xy/Iyaw,yaw 消去航向耦合，判断未知航向下 XY 是否可观测。
    //    最小特征值过门限才刷新本机绝对定位时间；累计秩不参与此决定。
    Eigen::Matrix2d xy_information = info.block<2, 2>(0, 0); // 先取匹配索引 0、1 的东、北信息；这个 3×3 的索引 2 是 yaw。
    if (info(2, 2) > 1e-9) { // 航向有足够强度时才做消元，避免除一个近零数。
        xy_information -= info.block<2, 1>(0, 2) * info.block<1, 2>(2, 0) / info(2, 2); // 扣掉能用旋转解释的那部分位置线索，剩下的是航向未知时还能独立确定的平移。
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> xy_solver(xy_information); // 只在水平面里找两个互相垂直的约束方向。
    const bool xy_observable = xy_solver.info() == Eigen::Success && xy_solver.eigenvalues()(0) > threshold; // 连最弱的水平轴也过门，才算地图能独立定 XY。
    if (xy_observable) { // 不能靠累计约束或单墙冒充本次绝对定位。
        last_absolute_us_ = frame.time_us; // 用触发本次匹配的帧时间刷新完整 XY 地图参考。
    }
    last_local_tof_us_ = frame.time_us; // 即使只约束部分方向，也用触发帧时间刷新局部结构更新记录。
    report.accepted = true; // 匹配通过检查并交给 EKF。
    report.degenerate = rank < 3; // 接受与退化可同时为真，少一个方向不等于测量没用。
    report.inliers = count; // 若恢复步重配过，用最终配对数覆盖中间统计。
    report.innovation_norm = std::sqrt(sum_squared / count); // 返回最终参与拟合的距离误差均方根（m）。
    report.reason = (recovering        ? "terrain_bounded_recovery_rank_" // 按受限恢复、
                     : config_.terrain ? "terrain_point_to_plane_rank_" // 普通点到面、
                                       : "point_to_line_rank_") + // 或点到墙线记录融合来源。
                    std::to_string(rank) + "_cumulative_" + std::to_string(cumulative_rank); // 同时携带这次和累计能约束的方向数。
    return report; // 给调用方返回结果和诊断。
}

/* ===================== 光流速度与高度融合 ===================== */

FusionReport Estimator::fuseOpticalFlow(const FlowSample& sample) { // 用光流约束机体系前、左两向速度。
    FusionReport report; // 输出速度新息、信号质量门控或成功原因。
    // 两个速度、质量和方差必须有限，质量应在 0..1，方差为正；时间要比上次有效光流更新。
    if (!sample.time_us || sample.time_us <= last_flow_us_ || !std::isfinite(sample.vx_body_mps) || // 时间缺失或没比已融合帧更新，或前向速度不可算，
        !std::isfinite(sample.vy_body_mps) || !std::isfinite(sample.quality) || // 或左向速度、质量不可算，
        !std::isfinite(sample.variance_m2s2) || sample.quality < 0.0 || sample.quality > 1.0 || // 或方差非有限、质量不在 0..1，
        sample.variance_m2s2 <= 0.0) { // 或方差不为正，这些都不是合法观测。
        report.stale = true; // 非法或重复输入不能当作新量测。
        report.reason = "flow_invalid_or_duplicate"; // 区分输入错误和后续新息过大。
        return report; // 不把坏光流送给预测和融合。
    }
    advanceTo(sample.time_us); // 将状态先推进到新光流的时间，不回放迟到帧。
    if (sample.quality < 0.5 || !fresh(sample.time_us, config_.flow_timeout_us)) { // 质量不到 0.5 或离现在超过窗口就不采用。
        report.gated = true; // 观测未通过质量或时间窗检查。
        report.reason = "flow_quality_gate"; // 上层可分别观察输入是否合法与质量是否够用。
        return report; // 若已推进时钟，只保留那段预测。
    }
    const auto delta = attitudeDelta(sample.time_us); // 光流测的是拍摄时机体前、左方向，用历史补转角。
    if (!delta) { // 缓存中没有可用的拍摄姿态。
        report.stale = true; // 无法把过往机体速度正确投到世界坐标。
        report.reason = "flow_attitude_history_missing"; // 标出所需时间不在可插值的历史内。
        return report; // 不用猜出来的朝向融合速度。
    }
    const Eigen::Matrix3d r = // 得到采样时的机体到 ENU 旋转。
        rotation(state_.pose.roll_rad, state_.pose.pitch_rad, state_.pose.yaw_rad) * (*delta); // 先补相对姿态，再用已经地图纠偏的当前姿态转世界系。
    const Eigen::Vector2d measured(sample.vx_body_mps, sample.vy_body_mps); // 传感器实际看到的前向、左向速度（m/s）。
    Eigen::Matrix<double, 2, 7> h = Eigen::Matrix<double, 2, 7>::Zero(); // 两条速度观测，各自对应七个状态变化率。
    // v_body_xy=(Rᵀ*v_enu).head<2>()；包含 roll/pitch 的旋转让 vz 也能影响机体 XY。
    // yaw 是滤波状态；其导数为 Rᵀ*(vy,-vx,0)，保留航向与世界速度的不确定度耦合。
    h.block<2, 3>(0, 4) = r.transpose().topRows<2>(); // 从第 0 行、第 4 列填 2×3 块：世界三轴速度下标 4..6 投到机体前、左两条观测。
    h.block<2, 1>(0, 3) = // 第 3 列是 yaw；航向有一点误差，看到的前向和左向速度也会一起偏。
        (r.transpose() * Eigen::Vector3d(state_.velocity_enu_mps.y(), -state_.velocity_enu_mps.x(), 0)) // 世界速度不变时，坐标反向微转给出 (vy,−vx,0)。
            .head<2>(); // 将世界系速度在 yaw 转动时的变化转回机体系，只保留前和左。
    const Eigen::Vector2d residual = measured - h.block<2, 3>(0, 4) * state_.velocity_enu_mps; // 光流实测减去世界速度投影得到的新息（m/s）。
    // 较低质量增大方差、减小权重；光流提供速度约束，位置仍随积分漂移。
    Eigen::Matrix2d noise = // 两个速度轴分别填方差，不另设前、左噪声相关项。
        Eigen::Matrix2d::Identity() * std::max(sample.variance_m2s2, 1e-6) / sample.quality; // 方差设正数下限，再随质量降低而增大。
    report.innovation_norm = residual.norm(); // 新息大小仍以 m/s 报告，方便与原速度对照。
    // 协方差感知新息门：S=HPHᵀ+R 归一化残差，与静态地标同一套判据，门限取 2 自由度卡方
    // 99.9% 分位（13.816）。拒绝时不执行测量更新，也不刷新最近有效光流时间与 flow_valid_；
    // advanceTo 已在门控前推进状态，故拒绝帧之后的状态时间是预测后的时间。
    // 报告保留残差范数（m/s）；NIS 仅在有限时写入 innovation_nis，接受与拒绝帧都能定位异常幅度。
    const Eigen::Matrix2d innovation = h * state_.covariance * h.transpose() + noise; // S=HPHᵀ+R；先把估计误差投进前、左，再加光流自己的不准。
    const double mahalanobis = residual.dot(innovation.ldlt().solve(residual)); // NIS=rᵀS⁻¹r；就像把误差按总标准差归一化后算平方距离，也考虑两轴相关性。
    if (std::isfinite(mahalanobis)) { // 有限的平方距离才对外记录。
        report.innovation_nis = mahalanobis; // 接受与拒绝都保留这次偏离的不寻常程度。
    }
    if (!std::isfinite(mahalanobis) || mahalanobis > 13.816) { // 两维新息超过卡方 99.9% 门，或距离根本不可算，按野值拒收。
        report.gated = true; // 之前的预测保留，但这条量测不会改速度。
        report.reason = "flow_innovation_gated"; // 区分幅度异常和传感器质量偏低。
        return report; // 最近有效光流时间也不刷新。
    }
    update(h, residual, noise); // 两轴速度通过增益拉回估计；位置只能经速度相关性间接受益。
    last_flow_us_ = sample.time_us; // 用这帧的采样时间刷新有效光流时钟。
    flow_valid_ = true; // 后续还能用时间和方差判断这一来源有没有过期。
    state_.flow_valid = true; // 在内部状态里也记下成功融合的光流。
    report.accepted = true; // 这条速度观测已应用。
    report.reason = "optical_flow_velocity"; // 指明更新来自光流速度，不是绝对位置。
    return report; // 带回残差和接受结果。
}

FusionReport Estimator::fuseHeightAssist(const HeightAssistSample& s) { // 下视高度直接设 z，合适时顺带估计升降速度。
    FusionReport q; // 记录下视高度独立接管 z 的结果。
    if (!std::isfinite(s.z_world_m) || s.time_us <= last_height_us_) { // 高度必须能算，且采样比上次高度新。
        q.stale = true; // 无效、重复或倒序高度不接管状态。
        q.reason = "height_invalid_or_stale"; // 区分输入问题和正常下视测高。
        return q; // 不更新差分基准。
    }
    advanceTo(s.time_us); // 先让预测时间追上新高度；旧采样不会让状态回退。
    q.innovation_norm = std::abs(s.z_world_m - state_.pose.z_m); // 记录接管前实测和预测差多少米。
    state_.pose.z_m = s.z_world_m; // 下视专门量高度，直接替换状态下标 2，不走卡尔曼增益。
    const double height_variance = std::max(1e-6, config_.height_sigma_m * config_.height_sigma_m); // 这份高度采用自己的方差（m²），并保留数值下限。
    state_.covariance.row(2).setZero(); // 新高度直接来自外部，不保留旧 z 与其他状态的相关误差。
    state_.covariance.col(2).setZero(); // 对称地清掉另一侧。
    state_.covariance(2, 2) = height_variance; // 下标 2 的新高度方差只来自下视测量。
    if (previous_height_us_ && s.time_us > previous_height_us_) { // 有两条不同时间的高度才能算升降速度。
        const double dt = (s.time_us - previous_height_us_) * 1e-6; // 把两次采样的时间差转成秒。
        if (dt > .001 && dt < .25) { // 间隔大于 1 ms 且小于 250 ms：太短会把噪声放大，太久不代表当前速度。
            state_.velocity_enu_mps.z() = (s.z_world_m - previous_height_m_) / dt; // 这段上升或下降多少米，除以时间就是 vz（m/s）。
            state_.vz_derived_from_height = true; // 标明升降速度来自两次测高而不是惯导推算。
            state_.covariance.row(6).setZero(); // 下标 6 的 vz 换成新量，旧误差关系不沿用。
            state_.covariance.col(6).setZero(); // 清同一列以保持协方差对称。
            state_.covariance(6, 6) = std::max(1e-6, 2.0 * height_variance / (dt * dt)); // 两次独立高度误差都进差分，速度方差为两份高度方差除以 dt²。
            state_.covariance(2, 6) = state_.covariance(6, 2) = height_variance / dt; // 本次高度也参与 vz 的正项，所以 z 和 vz 误差正相关。
        }
    }
    previous_height_m_ = s.z_world_m; // 下次从这个高度开始算变化量。
    previous_height_us_ = last_height_us_ = s.time_us; // 同时刷新速度差分和高度保鲜的时钟。
    state_.height_assisted = state_.z_valid = true; // 标记下视高度已接管，z 有有效来源。
    q.accepted = true; // 新高度已写进状态。
    q.reason = "range_height"; // 报告高度来自下视测距。
    return q; // 带回高度接管结果和误差大小。
}
// 首个有效气压绑定当时的估计高度；气压比换算相对高度后，以 z 的标量观测融合。
// 辅助高度仍新鲜时跳过气压更新，避免两类高度来源反复拉动同一状态。
FusionReport Estimator::fuseBaroPressure(const ImuSample& s) { // 没有新鲜下视高度时，气压变化作为高度观测。
    FusionReport q; // 记录气压是跳过还是进入了滤波。
    // 后备必须启用、气压标志有效，气压不低于 100 hPa，且比上一条已用气压更新。
    if (!config_.use_baro_fallback || !s.pressure_valid || !std::isfinite(s.absolute_pressure_hpa) || // 后备没开启、气压无效或不可算，
        s.absolute_pressure_hpa < 100 || s.time_us <= last_baro_us_) { // 或低于 100 hPa、时间没比上次已用气压更新，都不用。
        q.reason = "baro_invalid"; // 配置禁用或本条气压不可信时用同一原因。
        return q; // 不建立参考，也不融合。
    }
    advanceTo(s.time_us); // 推到这次采样时刻，不让气压和更早的预测位置比较。
    if (!baro_reference_hpa_) { // 第一条通过检查的气压负责建相对基准。
        baro_reference_hpa_ = s.absolute_pressure_hpa; // 保存绝对气压（hPa）。
        baro_reference_z_ = state_.pose.z_m; // 把此时估计的 ENU 高度（m）绑到那份气压上。
    }
    if (fresh(last_height_us_, config_.height_timeout_us)) { // 下视高度还在有效期，气压只留作后备。
        q.reason = "baro_skipped_height_assist"; // 区分气压正常没上场和输入故障。
        return q; // 不用两种高度来回拉同一个 z。
    }
    double z = // 由气压比按标准大气关系换算相对初始气压的高差，再加参考高度。
        baro_reference_z_ + 44330 * (1 - std::pow(s.absolute_pressure_hpa / baro_reference_hpa_, .190294957)); // 比参考气压低时，高差为正。
    Eigen::Matrix<double, 1, 7> h = Eigen::Matrix<double, 1, 7>::Zero(); // 气压只有一条高度观测，先让七列都不直接受观测。
    h(0, 2) = 1; // 只在第 0 条观测的第 2 列开通，意思是直接量 z。
    Eigen::VectorXd r(1); // 单条高度观测只需要一个新息。
    r(0) = z - state_.pose.z_m; // 把气压换出的高度减去预测高度（m）。
    Eigen::MatrixXd rc(1, 1); // 一个高度方差格就够。
    rc(0, 0) = config_.baro_sigma_m * config_.baro_sigma_m; // 将气压等效测高标准差换成方差（m²）。
    update(h, r, rc); // 让气压缓慢约束高度，不像下视高度那样直接替换 z。
    last_baro_us_ = s.time_us; // 记录最新已用气压时间，供保鲜和去重用。
    q.accepted = true; // 气压已通过后备分支进入滤波。
    q.reason = "baro_relative_to_initial_prior"; // 指明高度来自相对初始气压，而不是绝对海拔。
    return q; // 返回本帧气压的处理结果。
}
} // namespace onboard::localization
