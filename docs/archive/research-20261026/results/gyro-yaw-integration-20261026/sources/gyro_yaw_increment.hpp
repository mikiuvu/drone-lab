/**
 * @file gyro_yaw_increment.hpp
 * @brief 由连续机体 FLU 角速度与同曝光 roll/pitch 积分出 yaw 增量。
 * @note 只消费相对角速度，不接收绝对 yaw，因此不跟随外部航向参考的重置或渐进校正。
 *       单点 yaw 速率取 ZYX 逆欧拉角速度关系
 *       psi_dot = (w_y * sin roll + w_z * cos roll) / cos pitch；
 *       相邻两个有效点用梯形积分。不对真实 yaw 速率做任何限幅。
 */
#pragma once

#include <cmath>
#include <cstdint>
#include <optional>

#include <Eigen/Core>

namespace companion {

/**
 * @brief 逐样本输出 yaw 增量；锚点与已见时间分开维护。
 * @note source_us 必须严格递增。零时间戳、重复时间戳和乱序时间戳只被丢弃，
 *       既不改变锚点也不推进已见时间。
 *       不可用样本（缺失角速度或姿态、非有限值、|cos pitch| 近奇异）会打断锚点，
 *       其后的下一个有效点重新建锚，不跨失效区间积分。
 *       间隔超过 kMaxGapUs 的样本就地重锚，其后的下一个有效点从该样本起积分，
 *       不跨缺口积分。
 */
class GyroYawIncrement {
 public:
  static constexpr uint64_t kMaxGapUs = 100000;    // 相邻有效点间隔上限，超过则重建锚点
  static constexpr double kMinAbsCosPitch = 1e-3;  // |cos pitch| 下限，低于该值视为近奇异

  /** @brief 一个采样时刻的角速度与同曝光姿态；两个 valid 标志分别表示字段是否携带。 */
  struct Sample {
    uint64_t source_us{0};
    Eigen::Vector3d angular_velocity_flu_rad_s{Eigen::Vector3d::Zero()};  // 机体 FLU rad/s
    double roll_flu_rad{0.0};
    double pitch_flu_rad{0.0};
    bool rate_valid{false};
    bool attitude_valid{false};
  };

  /** @brief 清空已见时间与锚点。 */
  void reset() {
    last_seen_us_ = 0;
    anchor_valid_ = false;
    anchor_source_us_ = 0;
    anchor_yaw_rate_rad_s_ = 0.0;
  }

  /**
   * @brief 送入一个样本。
   * @param sample 带 source_us、机体 FLU 角速度和同曝光 roll/pitch 的采样。
   * @return 本步 yaw 增量 rad；首个有效点、重建锚点、被丢弃或不可用的样本返回 nullopt。
   *         真实静止（角速度为零）会返回带值的 0。
   */
  std::optional<double> add(const Sample& sample) {
    // 零时间戳无效；重复或乱序样本丢弃，且不推进已见时间、不动锚点。
    if (sample.source_us == 0 || sample.source_us <= last_seen_us_) return std::nullopt;
    last_seen_us_ = sample.source_us;

    if (!usable(sample)) {
      anchor_valid_ = false;
      return std::nullopt;
    }
    const double rate_rad_s = yawRate(sample);
    if (!std::isfinite(rate_rad_s)) {  // 有限输入但速率运算溢出：打断锚点
      anchor_valid_ = false;
      return std::nullopt;
    }

    if (!anchor_valid_) {  // 首点或失效后重锚：不产生增量
      anchor_source_us_ = sample.source_us;
      anchor_yaw_rate_rad_s_ = rate_rad_s;
      anchor_valid_ = true;
      return std::nullopt;
    }

    const uint64_t gap_us = sample.source_us - anchor_source_us_;
    if (gap_us > kMaxGapUs) {  // 缺口过大：重锚，不跨缺口积分
      anchor_source_us_ = sample.source_us;
      anchor_yaw_rate_rad_s_ = rate_rad_s;
      return std::nullopt;
    }

    const double dt = static_cast<double>(gap_us) * 1e-6;
    const double increment = 0.5 * (anchor_yaw_rate_rad_s_ + rate_rad_s) * dt;
    if (!std::isfinite(increment)) {  // 有限输入但增量运算溢出：打断锚点
      anchor_valid_ = false;
      return std::nullopt;
    }
    anchor_source_us_ = sample.source_us;
    anchor_yaw_rate_rad_s_ = rate_rad_s;
    return increment;
  }

  /** @brief 当前是否存在可用锚点。 */
  bool anchor_valid() const { return anchor_valid_; }
  /** @brief 已接受过的最大 source_us，用于重复与乱序判定。 */
  uint64_t last_seen_us() const { return last_seen_us_; }

 private:
  static bool usable(const Sample& sample) {
    return sample.rate_valid && sample.attitude_valid &&
        sample.angular_velocity_flu_rad_s.allFinite() &&
        std::isfinite(sample.roll_flu_rad) && std::isfinite(sample.pitch_flu_rad) &&
        std::abs(std::cos(sample.pitch_flu_rad)) >= kMinAbsCosPitch;
  }

  // ZYX 逆欧拉角速度关系：由 w_y、w_z 与 roll/pitch 求世界 Z 轴 yaw 速率。
  static double yawRate(const Sample& sample) {
    return (sample.angular_velocity_flu_rad_s.y() * std::sin(sample.roll_flu_rad) +
            sample.angular_velocity_flu_rad_s.z() * std::cos(sample.roll_flu_rad)) /
        std::cos(sample.pitch_flu_rad);
  }

  uint64_t last_seen_us_{0};
  bool anchor_valid_{false};
  uint64_t anchor_source_us_{0};
  double anchor_yaw_rate_rad_s_{0.0};
};

/**
 * @brief 由 GyroYawIncrement 的增量维护有界相对 yaw 源，作为融合器的相对航向输入。
 * @note 只累积物理相对增量，不接收绝对 yaw：没有可靠增量时源保持不变，绝不回落到
 *       PX4 绝对航向。源值用 std::remainder 收在 [-pi, pi]，两端都取得到。
 *       融合器只用相邻样本的差值：相邻有效点真实增量不超过 pi 时包角不改变差值语义，
 *       上游送入更大的单步增量则会折叠该差值。航向修正由融合器的地图观测负责，
 *       不写回本源。
 */
class GyroYawSource {
 public:
  struct Update {
    std::optional<double> delta_rad;  // 本步增量；首点、重锚或不可用时为空
    double yaw_rad{0.0};              // 本步之后的相对 yaw 源
    bool anchor_valid{false};         // 本步之后是否存在可用锚点
  };

  /**
   * @brief 送入一条 IMU。
   * @param source_us 本条 IMU 的源时间戳。
   * @param gyro_flu_rad_s 机体 FLU 角速度 rad/s。
   * @param rate_valid 角速度字段是否携带。
   * @param roll_flu_rad 同曝光 roll；@param pitch_flu_rad 同曝光 pitch。
   * @param attitude_valid roll/pitch 是否携带且有限。
   */
  Update update(uint64_t source_us, const Eigen::Vector3d& gyro_flu_rad_s, bool rate_valid,
                double roll_flu_rad, double pitch_flu_rad, bool attitude_valid) {
    GyroYawIncrement::Sample sample;
    sample.source_us = source_us;
    sample.angular_velocity_flu_rad_s = gyro_flu_rad_s;
    sample.roll_flu_rad = roll_flu_rad;
    sample.pitch_flu_rad = pitch_flu_rad;
    sample.rate_valid = rate_valid;
    sample.attitude_valid = attitude_valid;
    const std::optional<double> delta_rad = increment_.add(sample);
    if (delta_rad) yaw_rad_ = std::remainder(yaw_rad_ + *delta_rad, kTwoPi);
    return Update{delta_rad, yaw_rad_, increment_.anchor_valid()};
  }

  /**
   * @brief 无可靠输入的样本：打断锚点，下一个有效点重新建锚，源值不变。
   * @note source_us 为 0 时与重复样本同样被丢弃，状态完全不变。
   */
  void breakAnchor(uint64_t source_us) {
    update(source_us, Eigen::Vector3d::Zero(), false, 0.0, 0.0, false);
  }

  /** @brief 当前相对 yaw 源 rad，收在 [-pi, pi]。 */
  double yaw_rad() const { return yaw_rad_; }
  /** @brief 当前是否存在可用锚点。 */
  bool anchor_valid() const { return increment_.anchor_valid(); }

 private:
  static constexpr double kTwoPi = 6.283185307179586476925286766559;
  GyroYawIncrement increment_{};
  double yaw_rad_{0.0};
};

}  // namespace companion
