/**
 * @file board_localization_replay.cpp
 * @brief 板端定位回放：用 TerrainMap::loadCompact 载入完整地形，驱动既有 Estimator 做多帧融合。
 *
 * 数据路径：独立标称（nominal）测距剖面、无通信的 ToF + IMU + 高度辅助回放。没有光流与 UWB
 * 量测；IMU 施加与 localization_study 相同的逐机固定加速度偏置与偏航偏置，roll/pitch 恒为 0。
 * 与 localization_study 共用同一套 ToF 外参、同一份共享噪声模型与同一个 companion::Estimator，
 * 用于在目标板上核对「完整 2027 地图能否载入」与「定位能否按目标频率运行、误差是否正常」。
 *
 * 用法：
 *   board_localization_replay --map <rmtmap> --trajectory <truth.jsonl> --output <json>
 *     [--start 7] [--seconds 24] [--eval-start 3] [--tof-hz 15] [--seed 2027]
 *     [--vehicles 1] [--paced 0]
 *     [--measurements <frames.jsonl>] [--emit-measurements <frames.jsonl>]
 *     [--loop-events <events.jsonl>]
 *
 * --paced 0（默认）以最快速度回放，输出的是吞吐上限，不是定频实录；--paced 1 按 100 Hz 步长
 * 调度，并把「单 tick 计算是否超过预算」与「相对排程时刻是否迟到」分开统计。
 *
 * --emit-measurements 把本机合成的 ToF 帧写到文件；--measurements 读取该文件代替合成射线求交，
 * 使板端不再承担传感器合成成本。两种模式都不改变帧的曝光时间、到达顺序与估计器输入，只把
 * 合成射线求交与噪声施加移出计时。估计器自身对地图的匹配射线不受影响，因此该模式只用于区分
 * 脚手架成本与估计器成本，不代表估计器本身被加速。
 *
 * --loop-events 给出路径时，在每次运行自己的事件文件里写两行 JSON（主循环起点与终点的
 * event=begin/end 与 CLOCK_MONOTONIC 绝对纳秒），写完立即 flush，供外部编排做窗口包含判定；
 * 不给路径则不创建文件、不做任何事件 IO。最终 JSON 的 loop 段始终带
 * clockid/begin_ns/end_ns/elapsed_s。
 */

// clock_gettime(CLOCK_MONOTONIC) 是 POSIX 接口；严格 -std=c++17 下需显式声明特性宏。
#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif

#include "companion/estimator.hpp"
#include "companion/terrain.hpp"
#include "tof_error_model.hpp"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <sys/resource.h>

#include <Eigen/Geometry>

using json = nlohmann::json;
using namespace companion;

namespace
{

constexpr int kMaxVehicles = 4;
constexpr int kTofCells = 64;
constexpr int kSensorCount = 3;
constexpr double kLoopStepS = 0.01;
// 速度、加速度用 ±0.05 s 中心差分，因此窗口两端之外还需要这段覆盖。
constexpr double kKinematicsHalfS = 0.05;
constexpr double kImuAccelBiasMps2 = 0.008;
constexpr double kImuAccelWhiteMps2 = 0.02;
constexpr double kImuYawBiasRad = 0.01;
constexpr double kImuYawWhiteRad = 0.002;
constexpr double kHeightWhiteM = 0.01;
constexpr double kInitOffsetX = 0.08;
constexpr double kInitOffsetY = -0.06;
constexpr double kInitYawOffset = 0.02;
constexpr double kInitCovariance = 0.02;
constexpr int kOutputSchema = 2;
constexpr int kMeasurementSchema = 1;
// 显式命名求值顺序：编译器的函数实参求值顺序未指定，x86-64 与 RISC-V 实测相反，
// 直接写进构造参数会让同一份源码在不同目标上消耗不同的随机数序列。
constexpr const char *kNoiseDrawOrder = "named_yaw_accel_x_accel_y_height";
constexpr const char *kFrameConsumerOrder = "predict_then_due_exposures";

long long PeakRssKiB()
{
  std::ifstream status("/proc/self/status");
  std::string line;
  while (std::getline(status, line))
    if (line.rfind("VmHWM:", 0) == 0)
      return std::stoll(line.substr(6));
  return -1;
}

long long CurrentRssKiB()
{
  std::ifstream status("/proc/self/status");
  std::string line;
  while (std::getline(status, line))
    if (line.rfind("VmRSS:", 0) == 0)
      return std::stoll(line.substr(6));
  return -1;
}

double Since(const std::chrono::steady_clock::time_point &_begin)
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - _begin).count();
}

// 统一时间基准：CLOCK_MONOTONIC 的绝对纳秒。Linux 上 steady_clock 与它同源，这里仍显式取
// 时钟 ID 并写进 JSON 与事件文件，便于跨进程窗口闭合和同板比对，不使用墙钟。
constexpr const char *kClockId = "CLOCK_MONOTONIC";

long long MonotonicNs()
{
  timespec now{};
  if (clock_gettime(CLOCK_MONOTONIC, &now) != 0)
    throw std::runtime_error(std::string("clock_gettime(CLOCK_MONOTONIC) failed: ") + std::strerror(errno));
  return static_cast<long long>(now.tv_sec) * 1000000000ll + static_cast<long long>(now.tv_nsec);
}

// 事件文件每条一行 JSON，写完立即 flush 并检查；写失败直接抛错，不静默降级。
void WriteLoopEvent(std::ofstream &_stream, const char *_event, long long _ns)
{
  _stream << json{{"event", _event}, {"clockid", kClockId}, {"ns", _ns}}.dump() << '\n';
  _stream.flush();
  if (!_stream.good())
    throw std::runtime_error(std::string("failed to write loop event: ") + _event);
}

double ProcessCpuSeconds()
{
  rusage usage{};
  if (getrusage(RUSAGE_SELF, &usage) != 0)
    return -1.0;
  return static_cast<double>(usage.ru_utime.tv_sec) + static_cast<double>(usage.ru_utime.tv_usec) * 1e-6 +
         static_cast<double>(usage.ru_stime.tv_sec) + static_cast<double>(usage.ru_stime.tv_usec) * 1e-6;
}

struct Summary
{
  double p50{0}, p95{0}, p99{0}, max{0}, mean{0};
};

// 最近秩百分位：对 n 个样本取第 ceil(q*n) 个（1 基），小样本下不插值。
Summary Summarize(std::vector<double> _values)
{
  Summary summary;
  if (_values.empty())
    return summary;
  std::sort(_values.begin(), _values.end());
  const auto at = [&](double _q)
  {
    size_t index = static_cast<size_t>(std::ceil(_q * static_cast<double>(_values.size())));
    if (index == 0)
      index = 1;
    if (index > _values.size())
      index = _values.size();
    return _values[index - 1];
  };
  summary.p50 = at(0.50);
  summary.p95 = at(0.95);
  summary.p99 = at(0.99);
  summary.max = _values.back();
  double total = 0;
  for (double value : _values)
    total += value;
  summary.mean = total / static_cast<double>(_values.size());
  return summary;
}

json SummaryJson(const Summary &_summary, double _scale)
{
  return {{"p50", _summary.p50 * _scale},
          {"p95", _summary.p95 * _scale},
          {"p99", _summary.p99 * _scale},
          {"max", _summary.max * _scale},
          {"mean", _summary.mean * _scale}};
}

long long CountOver(const std::vector<double> &_values, double _limit)
{
  long long count = 0;
  for (double value : _values)
    if (value > _limit)
      ++count;
  return count;
}

// FNV-1a 64 位（offset basis 14695981039346656037、prime 1099511628211），
// 把一次运行绑定到具体量测内容；用于配对比较，不是密码学摘要。
// 每个 u64 按小端 8 字节依次喂入，因此外部实现可以按同一字节流复算。
class Fingerprint
{
 public:
  void AddByte(uint8_t _byte)
  {
    hash_ ^= _byte;
    hash_ *= 1099511628211ull;
  }
  void AddU64(uint64_t _value)
  {
    for (int byte = 0; byte < 8; ++byte)
      AddByte(static_cast<uint8_t>((_value >> (8 * byte)) & 0xffu));
  }
  void AddDouble(double _value)
  {
    uint64_t bits = 0;
    std::memcpy(&bits, &_value, sizeof(bits));
    AddU64(bits);
  }
  void AddString(const std::string &_value)
  {
    for (char character : _value)
      AddByte(static_cast<uint8_t>(character));
  }
  std::string Hex() const
  {
    char buffer[17];
    std::snprintf(buffer, sizeof(buffer), "%016llx", static_cast<unsigned long long>(hash_));
    return std::string(buffer);
  }

 private:
  uint64_t hash_{14695981039346656037ull};
};

struct Sample
{
  double t_s{0};
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  double yaw_rad{0};
};

class Trajectory
{
 public:
  static Trajectory Load(const std::string &_path, int _vehicles)
  {
    std::ifstream file(_path);
    if (!file)
      throw std::runtime_error("cannot open trajectory: " + _path);
    Trajectory trajectory;
    trajectory.vehicles_ = _vehicles;
    std::array<std::vector<Sample>, kMaxVehicles> raw;
    std::string line;
    while (std::getline(file, line))
    {
      if (line.empty())
        continue;
      json record;
      try
      {
        record = json::parse(line);
      }
      catch (const std::exception &)
      {
        continue;
      }
      if (!record.contains("vehicle"))
        continue;
      const int vehicle = record.at("vehicle").get<int>();
      if (vehicle < 0 || vehicle >= _vehicles)
        continue;
      Sample sample;
      sample.t_s = record.at("sim_time_us").get<double>() * 1e-6;
      sample.position = Eigen::Vector3d(record.at("x_m").get<double>(), record.at("y_m").get<double>(),
                                        record.at("z_m").get<double>());
      sample.yaw_rad = record.at("yaw_rad").get<double>();
      raw[vehicle].push_back(sample);
    }
    for (int vehicle = 0; vehicle < _vehicles; ++vehicle)
    {
      auto &samples = raw[vehicle];
      if (samples.size() < 2)
        throw std::runtime_error("trajectory has too few samples for selected vehicle " +
                                 std::to_string(vehicle));
      std::sort(samples.begin(), samples.end(),
                [](const Sample &_a, const Sample &_b) { return _a.t_s < _b.t_s; });
      for (size_t i = 1; i < samples.size(); ++i)
        samples[i].yaw_rad = samples[i - 1].yaw_rad + wrapAngle(samples[i].yaw_rad - samples[i - 1].yaw_rad);
      trajectory.samples_[vehicle] = std::move(samples);
      trajectory.sample_count_[vehicle] = trajectory.samples_[vehicle].size();
      trajectory.vehicle_min_[vehicle] = trajectory.samples_[vehicle].front().t_s;
      trajectory.vehicle_max_[vehicle] = trajectory.samples_[vehicle].back().t_s;
    }
    return trajectory;
  }

  // 窗口与运动差分所需覆盖必须落在每架选中车辆各自的记录范围内；
  // 超出即抛异常，不能靠 Position/Yaw 的端点截断把缺失段静默当成常量段。
  // 上界按实际 tick 数计算：回放跑 tick=0.._steps，最后一拍在 start+_steps*0.01，
  // 而不是 start+seconds，否则非 10 ms 整倍数的 seconds 会放行越界的最后一拍。
  void ValidateWindow(double _start_s, int _steps) const
  {
    const double need_lo = _start_s - kKinematicsHalfS;
    const double need_hi = _start_s + _steps * kLoopStepS + kKinematicsHalfS;
    for (int vehicle = 0; vehicle < vehicles_; ++vehicle)
    {
      if (need_lo < vehicle_min_[vehicle] - 1e-9 || need_hi > vehicle_max_[vehicle] + 1e-9)
        throw std::runtime_error(
            "requested window [" + Format(_start_s) + ", " + Format(_start_s + _steps * kLoopStepS) +
            "] s plus +/-" + Format(kKinematicsHalfS) + " s differencing margin is not covered by vehicle " +
            std::to_string(vehicle) + " recorded span [" + Format(vehicle_min_[vehicle]) + ", " +
            Format(vehicle_max_[vehicle]) + "] s");
    }
  }

  Eigen::Vector3d Position(int _vehicle, double _t) const
  {
    const auto &samples = samples_[_vehicle];
    const double clamped = std::min(std::max(_t, samples.front().t_s), samples.back().t_s);
    const auto upper = std::upper_bound(samples.begin(), samples.end(), clamped,
                                       [](double _value, const Sample &_sample) { return _value < _sample.t_s; });
    if (upper == samples.begin())
      return samples.front().position;
    if (upper == samples.end())
      return samples.back().position;
    const Sample &high = *upper;
    const Sample &low = *(upper - 1);
    const double fraction = (clamped - low.t_s) / (high.t_s - low.t_s);
    return low.position + fraction * (high.position - low.position);
  }

  double Yaw(int _vehicle, double _t) const
  {
    const auto &samples = samples_[_vehicle];
    const double clamped = std::min(std::max(_t, samples.front().t_s), samples.back().t_s);
    const auto upper = std::upper_bound(samples.begin(), samples.end(), clamped,
                                       [](double _value, const Sample &_sample) { return _value < _sample.t_s; });
    if (upper == samples.begin())
      return wrapAngle(samples.front().yaw_rad);
    if (upper == samples.end())
      return wrapAngle(samples.back().yaw_rad);
    const Sample &high = *upper;
    const Sample &low = *(upper - 1);
    const double fraction = (clamped - low.t_s) / (high.t_s - low.t_s);
    return wrapAngle(low.yaw_rad + fraction * (high.yaw_rad - low.yaw_rad));
  }

  Eigen::Vector3d Velocity(int _vehicle, double _t) const
  {
    return (Position(_vehicle, _t + kKinematicsHalfS) - Position(_vehicle, _t - kKinematicsHalfS)) /
           (2.0 * kKinematicsHalfS);
  }

  Eigen::Vector3d Acceleration(int _vehicle, double _t) const
  {
    return (Position(_vehicle, _t + kKinematicsHalfS) - 2.0 * Position(_vehicle, _t) +
            Position(_vehicle, _t - kKinematicsHalfS)) /
           (kKinematicsHalfS * kKinematicsHalfS);
  }

  // 选中车辆记录范围的并集，用于报告；校验仍按每架车单独进行。
  double SpanMin() const
  {
    double value = vehicle_min_[0];
    for (int vehicle = 1; vehicle < vehicles_; ++vehicle)
      value = std::min(value, vehicle_min_[vehicle]);
    return value;
  }
  double SpanMax() const
  {
    double value = vehicle_max_[0];
    for (int vehicle = 1; vehicle < vehicles_; ++vehicle)
      value = std::max(value, vehicle_max_[vehicle]);
    return value;
  }
  double VehicleSpanMin(int _vehicle) const { return vehicle_min_[_vehicle]; }
  double VehicleSpanMax(int _vehicle) const { return vehicle_max_[_vehicle]; }
  long long SampleCount(int _vehicle) const { return static_cast<long long>(sample_count_[_vehicle]); }
  int SelectedVehicles() const { return vehicles_; }

 private:
  static std::string Format(double _value)
  {
    char buffer[64];
    std::snprintf(buffer, sizeof(buffer), "%.9g", _value);
    return std::string(buffer);
  }

  std::array<std::vector<Sample>, kMaxVehicles> samples_;
  std::array<size_t, kMaxVehicles> sample_count_{};
  std::array<double, kMaxVehicles> vehicle_min_{};
  std::array<double, kMaxVehicles> vehicle_max_{};
  int vehicles_{1};
};

TofMount Mount(int _sensor)
{
  TofMount mount;
  mount.yaw_rad = _sensor * 2.0 * kPi / 3.0;
  mount.roll_rad = 0.0;
  mount.pitch_down_rad = 0.3490658503988659;
  mount.translation_body_m = Eigen::AngleAxisd(mount.yaw_rad, Eigen::Vector3d::UnitZ()).toRotationMatrix() *
                             Eigen::Vector3d(0.055, 0.0, 0.0);
  mount.horizontal_fov_rad = kPi / 4.0;
  mount.vertical_fov_rad = kPi / 4.0;
  mount.min_range_m = 0.02;
  mount.max_range_m = 4.0;
  return mount;
}

drone_sim::research::TofNoiseProfile NominalProfile()
{
  drone_sim::research::TofNoiseProfile profile;
  profile.noise_std_m = 0.01;
  profile.range_sigma_per_m = 0.005;
  profile.bias_bound_m = 0.015;
  profile.scale_bound = 0.005;
  profile.frame_bias_std_m = 0.005;
  profile.drop_probability = 0.03;
  return profile;
}

// 与 localization_study 相同的逐机固定 IMU 偏置派生。
struct DeviceConstants
{
  std::array<Eigen::Vector3d, kMaxVehicles> accel_bias;
  std::array<double, kMaxVehicles> yaw_bias;
};

DeviceConstants MakeDeviceConstants(int _seed)
{
  std::mt19937 rng(static_cast<uint32_t>(_seed) * 2654435761u + 12345u);
  std::uniform_real_distribution<double> unit(-1.0, 1.0);
  DeviceConstants constants;
  for (int vehicle = 0; vehicle < kMaxVehicles; ++vehicle)
  {
    const double direction_x = unit(rng);
    const double direction_y = unit(rng);
    Eigen::Vector3d direction(direction_x, direction_y, 0.0);
    if (direction.norm() < 1e-6)
      direction = Eigen::Vector3d(1.0, 0.0, 0.0);
    constants.accel_bias[vehicle] = direction.normalized() * kImuAccelBiasMps2;
    constants.yaw_bias[vehicle] = unit(rng) * kImuYawBiasRad;
  }
  return constants;
}

double PositiveArgument(const char *_name, const std::string &_text)
{
  const double value = std::stod(_text);
  if (!std::isfinite(value) || value <= 0.0)
    throw std::runtime_error(std::string(_name) + " must be finite and positive");
  return value;
}

// 一帧预生成量测；顺序与板端合成时的产生顺序一致，用于逐条校验消费配对。
struct MeasurementRecord
{
  int tof_index{-1};
  int vehicle{-1};
  int sensor{-1};
  TofFrame frame;
};

json FrameToJson(const MeasurementRecord &_record)
{
  json valid = json::array();
  json distance = json::array();
  for (int cell = 0; cell < kTofCells; ++cell)
  {
    valid.push_back(_record.frame.valid[cell] ? 1 : 0);
    distance.push_back(_record.frame.distance_m[cell]);
  }
  return {{"i", _record.tof_index},
          {"vehicle", _record.vehicle},
          {"sensor", _record.sensor},
          {"sim_time_us", _record.frame.sim_time_us},
          {"valid", valid},
          {"distance_m", distance}};
}

MeasurementRecord FrameFromJson(const json &_record, const std::array<TofMount, kSensorCount> &_mounts)
{
  MeasurementRecord record;
  record.tof_index = _record.at("i").get<int>();
  record.vehicle = _record.at("vehicle").get<int>();
  record.sensor = _record.at("sensor").get<int>();
  if (record.tof_index < 0 || record.vehicle < 0 || record.sensor < 0 || record.sensor >= kSensorCount)
    throw std::runtime_error("measurement frame carries an out-of-range index");
  record.frame.sim_time_us = _record.at("sim_time_us").get<uint64_t>();
  record.frame.sensor_index = record.sensor;
  const auto &valid = _record.at("valid");
  const auto &distance = _record.at("distance_m");
  if (valid.size() != static_cast<size_t>(kTofCells) || distance.size() != static_cast<size_t>(kTofCells))
    throw std::runtime_error("measurement frame does not carry " + std::to_string(kTofCells) + " cells");
  const TofMount &mount = _mounts[record.sensor];
  for (int cell = 0; cell < kTofCells; ++cell)
  {
    const int flag = valid.at(cell).get<int>();
    if (flag != 0 && flag != 1)
      throw std::runtime_error("measurement frame valid flag is not 0 or 1");
    const double depth = distance.at(cell).get<double>();
    if (flag == 1)
    {
      if (!std::isfinite(depth) || depth < mount.min_range_m - 1e-9 || depth > mount.max_range_m + 1e-9)
        throw std::runtime_error("measurement frame carries an out-of-range valid depth");
    }
    record.frame.valid[cell] = static_cast<uint8_t>(flag);
    record.frame.distance_m[cell] = depth;
  }
  return record;
}

// 仅 ToF 帧的指纹：可由量测文件独立复算，用于校验序列化与消费是否逐位一致。
void AddFrameToFingerprint(Fingerprint &_fingerprint, const MeasurementRecord &_record)
{
  _fingerprint.AddU64(static_cast<uint64_t>(_record.tof_index));
  _fingerprint.AddU64(static_cast<uint64_t>(_record.vehicle));
  _fingerprint.AddU64(static_cast<uint64_t>(_record.sensor));
  _fingerprint.AddU64(_record.frame.sim_time_us);
  for (int cell = 0; cell < kTofCells; ++cell)
  {
    _fingerprint.AddU64(_record.frame.valid[cell] ? 1u : 0u);
    _fingerprint.AddDouble(_record.frame.distance_m[cell]);
  }
}

// 本次实际交付给估计器的全部输入指纹。量测文件只承载 ToF；IMU 与高度辅助仍在本地合成，
// 因此该指纹只用于同一目标上的前后配对，不代表两台不同目标的输入逐位一致。
void AddImuHeightToFingerprint(Fingerprint &_fingerprint, const ImuSample &_imu, const HeightAssistSample &_height)
{
  _fingerprint.AddU64(_imu.sim_time_us);
  _fingerprint.AddU64(_imu.attitude_valid ? 1u : 0u);
  _fingerprint.AddU64(_imu.acceleration_valid ? 1u : 0u);
  _fingerprint.AddU64(_imu.pressure_valid ? 1u : 0u);
  _fingerprint.AddDouble(_imu.roll_flu_rad);
  _fingerprint.AddDouble(_imu.pitch_flu_rad);
  _fingerprint.AddDouble(_imu.yaw_enu_rad);
  _fingerprint.AddDouble(_imu.acceleration_enu_mps2.x());
  _fingerprint.AddDouble(_imu.acceleration_enu_mps2.y());
  _fingerprint.AddDouble(_imu.acceleration_enu_mps2.z());
  _fingerprint.AddU64(_height.sim_time_us);
  _fingerprint.AddDouble(_height.z_world_m);
  _fingerprint.AddString(_height.source);
}

}  // namespace

int main(int argc, char **argv)
{
  try
  {
    std::string map_path;
    std::string trajectory_path;
    std::string output_path;
    std::string measurements_in;
    std::string measurements_out;
    std::string loop_events_path;
    std::string trace_path;
    double start_s = 7.0;
    double seconds = 24.0;
    double evaluation_start_s = 3.0;
    double tof_hz = 15.0;
    int seed = 2027;
    int vehicles = 1;
    bool paced = false;
    // 三路 ToF 的采集相位：传感器 k 的曝光相对标称帧时刻错开 k*tof_phase_frac*T。
    // 0 表示三路同拍（与生产回放一致），1/3 表示 0、T/3、2T/3。
    double tof_phase_frac = 0.0;
    for (int index = 1; index < argc; ++index)
    {
      const std::string key = argv[index];
      const auto value = [&]() -> std::string
      {
        if (index + 1 >= argc)
          throw std::runtime_error("missing value for " + key);
        return argv[++index];
      };
      if (key == "--map")
        map_path = value();
      else if (key == "--trajectory")
        trajectory_path = value();
      else if (key == "--output")
        output_path = value();
      else if (key == "--measurements")
        measurements_in = value();
      else if (key == "--emit-measurements")
        measurements_out = value();
      else if (key == "--loop-events")
        loop_events_path = value();
      else if (key == "--trace")
        trace_path = value();
      else if (key == "--tof-phase-frac")
        tof_phase_frac = std::stod(value());
      else if (key == "--start")
        start_s = std::stod(value());
      else if (key == "--seconds")
        seconds = PositiveArgument("--seconds", value());
      else if (key == "--eval-start")
        evaluation_start_s = PositiveArgument("--eval-start", value());
      else if (key == "--tof-hz")
        tof_hz = PositiveArgument("--tof-hz", value());
      else if (key == "--seed")
        seed = std::stoi(value());
      else if (key == "--vehicles")
      {
        vehicles = std::stoi(value());
        if (vehicles < 1 || vehicles > kMaxVehicles)
          throw std::runtime_error("--vehicles must be 1..4");
      }
      else if (key == "--paced")
      {
        const std::string flag = value();
        if (flag != "0" && flag != "1")
          throw std::runtime_error("--paced must be 0 or 1");
        paced = flag == "1";
      }
      else
        throw std::runtime_error("unknown argument: " + key);
    }
    if (map_path.empty() || trajectory_path.empty() || output_path.empty())
      throw std::runtime_error(
          "usage: board_localization_replay --map PATH --trajectory PATH --output PATH "
          "[--start 7] [--seconds 24] [--eval-start 3] [--tof-hz 15] [--seed 2027] "
          "[--vehicles 1] [--paced 0] [--measurements PATH] [--emit-measurements PATH] "
          "[--loop-events PATH] [--trace PATH] [--tof-phase-frac 0]");
    if (!std::isfinite(start_s))
      throw std::runtime_error("--start must be finite");
    // 相位上限 0.5：曝光时刻随 (index, sensor) 字典序单调不减，交付顺序即曝光顺序。
    if (!std::isfinite(tof_phase_frac) || tof_phase_frac < 0.0 || tof_phase_frac > 0.5)
      throw std::runtime_error("--tof-phase-frac must be finite and in [0,0.5]");
    if (!measurements_in.empty() && !measurements_out.empty())
      throw std::runtime_error("--measurements and --emit-measurements cannot be combined");

    const auto load_begin = std::chrono::steady_clock::now();
    const auto map = TerrainMap::loadCompact(map_path);
    const double map_load_s = Since(load_begin);
    const long long rss_after_load = CurrentRssKiB();
    const long long peak_after_load = PeakRssKiB();

    const Trajectory trajectory = Trajectory::Load(trajectory_path, vehicles);
    const int steps = static_cast<int>(std::lround(seconds / kLoopStepS));
    trajectory.ValidateWindow(start_s, steps);

    const std::array<TofMount, kSensorCount> mounts{Mount(0), Mount(1), Mount(2)};
    const drone_sim::research::TofNoiseProfile profile = NominalProfile();
    const DeviceConstants device = MakeDeviceConstants(seed);

    // 预生成量测的头部与全部帧；只在 --measurements 时填充。
    // 该窗口在 100 Hz tick 调度下应产生的 ToF 帧数，用于给量测文件定界，避免读入无关内容。
    const long long expected_tof_frames = [&]
    {
      const double period = 1.0 / tof_hz;
      long long count = 0;
      int index = 0;
      for (int tick = 0; tick <= steps; ++tick)
      {
        while (static_cast<double>(index) * period <= tick * kLoopStepS + 1e-9)
        {
          if (start_s + static_cast<double>(index) * period > start_s + seconds + 1e-9)
            break;
          // 三路各自按曝光时刻判断是否落在窗口内，不从 index 直接乘传感器数。
          for (int sensor = 0; sensor < kSensorCount; ++sensor)
            if ((static_cast<double>(index) + sensor * tof_phase_frac) * period <= seconds + 1e-9)
              ++count;
          ++index;
        }
      }
      return count * static_cast<long long>(vehicles);
    }();
    std::vector<MeasurementRecord> measurements;
    if (!measurements_in.empty())
    {
      std::ifstream file(measurements_in);
      if (!file)
        throw std::runtime_error("cannot open measurements: " + measurements_in);
      std::string line;
      if (!std::getline(file, line))
        throw std::runtime_error("measurements file is empty: " + measurements_in);
      const json header = json::parse(line);
      const auto expect = [&](const char *_key, const json &_value)
      {
        if (!header.contains(_key) || header.at(_key) != _value)
          throw std::runtime_error(std::string("measurements header mismatch on ") + _key);
      };
      expect("kind", "board_measurements");
      expect("schema", kMeasurementSchema);
      expect("vehicles", vehicles);
      expect("seed", seed);
      expect("tof_hz", tof_hz);
      expect("map_triangles", static_cast<long long>(map->triangleCount()));
      if (std::abs(header.at("start_s").get<double>() - start_s) > 1e-9 ||
          std::abs(header.at("seconds").get<double>() - seconds) > 1e-9)
        throw std::runtime_error("measurements header window does not match this run");
      while (std::getline(file, line))
      {
        if (line.empty())
          continue;
        if (static_cast<long long>(measurements.size()) >= expected_tof_frames)
          throw std::runtime_error("measurements file carries more frames than this window needs");
        measurements.push_back(FrameFromJson(json::parse(line), mounts));
      }
      // 头部未记录相位时按 0 处理；本轮使用非零相位时头部必须显式记录同一相位。
      const double header_phase = header.contains("tof_phase_frac")
                                      ? header.at("tof_phase_frac").get<double>()
                                      : 0.0;
      if (std::abs(header_phase - tof_phase_frac) > 1e-12)
        throw std::runtime_error("measurements header phase does not match this run");
      if (static_cast<long long>(measurements.size()) != expected_tof_frames)
        throw std::runtime_error("measurements file frame count does not match this window");
    }

    std::ofstream measurements_file;
    if (!measurements_out.empty())
    {
      measurements_file.open(measurements_out);
      if (!measurements_file)
        throw std::runtime_error("cannot open measurement output: " + measurements_out);
      json header{{"kind", "board_measurements"},
                  {"schema", kMeasurementSchema},
                  {"vehicles", vehicles},
                  {"seed", seed},
                  {"tof_hz", tof_hz},
                  {"start_s", start_s},
                  {"seconds", seconds},
                  {"map_triangles", static_cast<long long>(map->triangleCount())},
                  {"profile", "nominal"}};
      // 只在三路错相时写出该字段，使相位为 0 的量测文件与生产逐字节一致。
      if (tof_phase_frac != 0.0)
        header["tof_phase_frac"] = tof_phase_frac;
      measurements_file << header.dump() << '\n';
    }

    // 逐 tick 估计与每次融合的报告只写进 --trace 文件；两种构建使用同一份输出格式。
    std::ofstream trace_file;
    if (!trace_path.empty())
    {
      trace_file.open(trace_path);
      if (!trace_file)
        throw std::runtime_error("cannot open trace output: " + trace_path);
    }

    std::vector<std::unique_ptr<Estimator>> estimators;
    std::array<std::array<drone_sim::research::TofNoiseDevice, kSensorCount>, kMaxVehicles> devices;
    for (int vehicle = 0; vehicle < vehicles; ++vehicle)
    {
      const Eigen::Vector3d truth = trajectory.Position(vehicle, start_s);
      EstimatorConfig config;
      config.vehicle_id = vehicle;
      config.initial_pose.x_m = truth.x() + kInitOffsetX;
      config.initial_pose.y_m = truth.y() + kInitOffsetY;
      config.initial_pose.z_m = truth.z();
      config.initial_pose.yaw_rad = trajectory.Yaw(vehicle, start_s) + kInitYawOffset;
      config.initial_covariance = Eigen::Matrix<double, 7, 7>::Identity() * kInitCovariance;
      config.terrain = map;
      config.use_baro_fallback = false;
      for (int sensor = 0; sensor < kSensorCount; ++sensor)
        config.tof_mounts[sensor] = mounts[sensor];
      estimators.push_back(std::make_unique<Estimator>(config));
      for (int sensor = 0; sensor < kSensorCount; ++sensor)
        devices[vehicle][sensor] = drone_sim::research::MakeTofNoiseDevice(
            profile, static_cast<uint64_t>(seed), vehicle, sensor);
    }

    std::mt19937 noise(static_cast<uint32_t>(seed) * 1000003u + 7919u);
    std::normal_distribution<double> normal(0.0, 1.0);
    std::array<double, kMaxVehicles> sum_squared{};
    std::array<double, kMaxVehicles> maximum{};
    std::array<long long, kMaxVehicles> samples{};
    std::array<long long, kMaxVehicles> valid{};
    std::array<long long, kMaxVehicles> structural{};
    long long tof_frames = 0;
    long long tof_accepted = 0;
    long long tof_cells_valid = 0;
    long long tof_cells = 0;
    long long tof_order_violations = 0;
    double sensor_s = 0.0;
    double estimator_s = 0.0;
    Fingerprint tof_fingerprint;
    Fingerprint input_fingerprint;
    size_t measurement_cursor = 0;
    const bool from_file = !measurements_in.empty();
    const double tof_period = 1.0 / tof_hz;
    int tof_index = 0;
    // 当前待交付帧的传感器序号；三路交付完后回到 0 并推进 tof_index。
    int tof_sensor = 0;

    // 每 tick 的分布统计：估计器、传感器合成、ToF 融合、整 tick 计算与排程迟到分开记录。
    std::vector<double> estimator_tick_s, sensor_tick_s, tof_fuse_s, tick_compute_s, schedule_lag_s;
    estimator_tick_s.reserve(steps + 1);
    sensor_tick_s.reserve(steps + 1);
    tof_fuse_s.reserve(steps + 1);
    tick_compute_s.reserve(steps + 1);
    if (paced)
      schedule_lag_s.reserve(steps + 1);

    // 事件文件默认不创建：只在显式给出 --loop-events 时打开并写入起点/终点两条记录。
    std::ofstream loop_events;
    if (!loop_events_path.empty())
    {
      loop_events.open(loop_events_path);
      if (!loop_events)
        throw std::runtime_error("cannot open loop events: " + loop_events_path);
    }

    const double cpu_before = ProcessCpuSeconds();
    const auto run_begin = std::chrono::steady_clock::now();
    const long long loop_begin_ns = MonotonicNs();
    if (loop_events.is_open())
      WriteLoopEvent(loop_events, "begin", loop_begin_ns);
    for (int tick = 0; tick <= steps; ++tick)
    {
      const auto scheduled =
          run_begin + std::chrono::microseconds(static_cast<long long>(tick) * 10000);
      if (paced)
        std::this_thread::sleep_until(scheduled);
      const auto compute_begin = std::chrono::steady_clock::now();
      const double t_s = start_s + tick * kLoopStepS;
      const uint64_t stamp = static_cast<uint64_t>(std::llround(t_s * 1e6));
      double tick_estimator_s = 0.0;
      double tick_sensor_s = 0.0;
      double tick_tof_fuse_s = 0.0;

      // 合成 IMU 与高度辅助属于传感器侧开销，不计入估计器耗时。
      const auto sensor_begin = std::chrono::steady_clock::now();
      std::array<ImuSample, kMaxVehicles> imu;
      std::array<HeightAssistSample, kMaxVehicles> height;
      for (int vehicle = 0; vehicle < vehicles; ++vehicle)
      {
        const Eigen::Vector3d truth = trajectory.Position(vehicle, t_s);
        // 显式命名每个随机数抽取，固定跨目标的消耗顺序。
        const double yaw_white = kImuYawWhiteRad * normal(noise);
        const double accel_white_x = kImuAccelWhiteMps2 * normal(noise);
        const double accel_white_y = kImuAccelWhiteMps2 * normal(noise);
        const double height_white = kHeightWhiteM * normal(noise);
        imu[vehicle].sim_time_us = stamp;
        imu[vehicle].attitude_valid = true;
        imu[vehicle].acceleration_valid = true;
        imu[vehicle].pressure_valid = false;
        imu[vehicle].roll_flu_rad = 0.0;
        imu[vehicle].pitch_flu_rad = 0.0;
        imu[vehicle].yaw_enu_rad = trajectory.Yaw(vehicle, t_s) + device.yaw_bias[vehicle] + yaw_white;
        imu[vehicle].acceleration_enu_mps2 =
            trajectory.Acceleration(vehicle, t_s) + device.accel_bias[vehicle] +
            Eigen::Vector3d(accel_white_x, accel_white_y, 0.0);
        height[vehicle] = {stamp, truth.z() + height_white, "SIM_HEIGHT_ASSIST"};
        AddImuHeightToFingerprint(input_fingerprint, imu[vehicle], height[vehicle]);
      }
      tick_sensor_s += Since(sensor_begin);

      const auto estimator_begin = std::chrono::steady_clock::now();
      for (int vehicle = 0; vehicle < vehicles; ++vehicle)
      {
        estimators[vehicle]->predict(imu[vehicle]);
        if (tick % 2 == 0)
          estimators[vehicle]->fuseHeightAssist(height[vehicle]);
      }
      tick_estimator_s += Since(estimator_begin);

      // 三路 ToF 各自按自己的曝光时刻到期：相位为 0 时三路同拍、逐条与生产一致；
      // 相位非 0 时同一 index 的传感器分落在相邻 tick 上，按曝光时刻顺序交付。
      while (tof_sensor < kSensorCount)
      {
        const double exposure_offset =
            static_cast<double>(tof_index) + tof_sensor * tof_phase_frac;
        const double nominal_t = start_s + static_cast<double>(tof_index) * tof_period;
        if (start_s + exposure_offset * tof_period > start_s + seconds + 1e-9)
        {
          tof_sensor = kSensorCount;
          break;
        }
        if (exposure_offset * tof_period > tick * kLoopStepS + 1e-9)
          break;
        // 误差模型键用标称帧时刻：相位为 0 时与生产逐位相同，非 0 时同一
        // (传感器, 帧序号) 在同步与错相之间共用同一随机实现。
        const uint64_t frame_key_stamp = static_cast<uint64_t>(std::llround(nominal_t * 1e6));
        for (int vehicle = 0; vehicle < vehicles; ++vehicle)
        {
          const double exposure_t = start_s + exposure_offset * tof_period;
          const Eigen::Vector3d exposure_position = trajectory.Position(vehicle, exposure_t);
          const Eigen::Matrix3d rotation =
              Eigen::AngleAxisd(trajectory.Yaw(vehicle, exposure_t), Eigen::Vector3d::UnitZ())
                  .toRotationMatrix();
          for (int sensor = 0; sensor < kSensorCount; ++sensor)
          {
            if (sensor != tof_sensor)
              continue;
            const uint64_t tof_stamp = static_cast<uint64_t>(std::llround(exposure_t * 1e6));
            MeasurementRecord record;
            record.tof_index = tof_index;
            record.vehicle = vehicle;
            record.sensor = sensor;
            record.frame.sensor_index = sensor;
            record.frame.sim_time_us = tof_stamp;
            if (from_file)
            {
              const auto frame_begin = std::chrono::steady_clock::now();
              if (measurement_cursor >= measurements.size())
                throw std::runtime_error("measurements file ran out before the window ended");
              const MeasurementRecord &stored = measurements[measurement_cursor];
              if (stored.tof_index != tof_index || stored.vehicle != vehicle || stored.sensor != sensor ||
                  stored.frame.sim_time_us != tof_stamp)
                throw std::runtime_error("measurements file frame does not match the replay schedule");
              record.frame = stored.frame;
              ++measurement_cursor;
              tick_sensor_s += Since(frame_begin);
            }
            else
            {
              const TofMount &mount = mounts[sensor];
              const Eigen::Vector3d origin = exposure_position + rotation * mount.translation_body_m;
              const drone_sim::research::TofFrameError frame_error =
                  drone_sim::research::MakeTofFrameError(profile, static_cast<uint64_t>(seed),
                                                         vehicle, sensor,
                                                         static_cast<int64_t>(frame_key_stamp));
              // 射线求交与噪声施加属于传感器侧开销；fuseTof 才计入估计器耗时。
              const auto frame_begin = std::chrono::steady_clock::now();
              for (int cell = 0; cell < kTofCells; ++cell)
              {
                const Eigen::Vector3d ray =
                    rotation * Estimator::tofRayBody(mount, cell / 8, cell % 8);
                TerrainMap::Hit hit;
                if (!map->raycast(origin, ray, mount.max_range_m, hit))
                  continue;
                const drone_sim::research::TofPixelResult pixel =
                    drone_sim::research::ApplyTofPixel(profile, devices[vehicle][sensor],
                                                       frame_error, hit.depth_m, cell,
                                                       mount.min_range_m, mount.max_range_m,
                                                       drone_sim::research::TofRangePolicy::kMarkInvalid);
                if (!pixel.valid)
                  continue;
                record.frame.distance_m[cell] = pixel.distance_m;
                record.frame.valid[cell] = 1;
              }
              tick_sensor_s += Since(frame_begin);
              if (measurements_file.is_open())
                measurements_file << FrameToJson(record).dump() << '\n';
            }
            // 消费顺序：本 tick 的 predict 已先执行，这里只接收曝光时间不晚于本 tick 的帧。
            if (record.frame.sim_time_us > stamp + 1)
              ++tof_order_violations;
            ++tof_frames;
            // 两种模式都在消费点统计单元数与有效性，避免文件模式漏计。
            for (int cell = 0; cell < kTofCells; ++cell)
            {
              ++tof_cells;
              if (record.frame.valid[cell])
                ++tof_cells_valid;
            }
            AddFrameToFingerprint(tof_fingerprint, record);
            AddFrameToFingerprint(input_fingerprint, record);
            const auto fuse_begin = std::chrono::steady_clock::now();
            const FusionReport fusion = estimators[vehicle]->fuseTof(record.frame);
            if (fusion.accepted)
              ++tof_accepted;
            if (trace_file.is_open())
              trace_file << json{{"kind", "tof"},
                                 {"tick", tick},
                                 {"i", tof_index},
                                 {"v", vehicle},
                                 {"s", sensor},
                                 {"t_us", static_cast<long long>(record.frame.sim_time_us)},
                                 {"accepted", fusion.accepted},
                                 {"stale", fusion.stale},
                                 {"gated", fusion.gated},
                                 {"degenerate", fusion.degenerate},
                                 {"inliers", fusion.inliers},
                                 {"innovation_norm", fusion.innovation_norm},
                                 {"fit_rank", fusion.fit_rank},
                                 {"fit_translation_m", fusion.fit_translation_m},
                                 {"fit_yaw_rad", fusion.fit_yaw_rad},
                                 {"bounded_recovery_requested", fusion.bounded_recovery_requested},
                                 {"recovery_gate", fusion.recovery_gate},
                                 {"reason", fusion.reason}}
                                .dump()
                         << '\n';
            const double fuse_s = Since(fuse_begin);
            tick_estimator_s += fuse_s;
            tick_tof_fuse_s += fuse_s;
          }
        }
        // 交付完本 index 的三路后推进到下一帧；相位非 0 时同一 index 会跨多个 tick。
        ++tof_sensor;
        if (tof_sensor == kSensorCount)
        {
          tof_sensor = 0;
          ++tof_index;
        }
      }

      const auto compute_end = std::chrono::steady_clock::now();
      tick_compute_s.push_back(std::chrono::duration<double>(compute_end - compute_begin).count());
      if (paced)
        schedule_lag_s.push_back(std::chrono::duration<double>(compute_end - scheduled).count());
      estimator_tick_s.push_back(tick_estimator_s);
      sensor_tick_s.push_back(tick_sensor_s);
      tof_fuse_s.push_back(tick_tof_fuse_s);
      estimator_s += tick_estimator_s;
      sensor_s += tick_sensor_s;

      if (trace_file.is_open())
      {
        for (int vehicle = 0; vehicle < vehicles; ++vehicle)
        {
          const Estimate estimate = estimators[vehicle]->estimate();
          trace_file << json{{"kind", "tick"},
                             {"tick", tick},
                             {"t_us", static_cast<long long>(stamp)},
                             {"v", vehicle},
                             {"pose", {estimate.pose.x_m, estimate.pose.y_m, estimate.pose.z_m,
                                       estimate.pose.roll_rad, estimate.pose.pitch_rad,
                                       estimate.pose.yaw_rad}},
                             {"vel", {estimate.velocity_enu_mps.x(), estimate.velocity_enu_mps.y(),
                                      estimate.velocity_enu_mps.z()}},
                             {"cov", std::vector<double>(estimate.covariance.data(),
                                                         estimate.covariance.data() + 49)},
                             {"imu_yaw", imu[vehicle].yaw_enu_rad},
                             {"imu_acc", {imu[vehicle].acceleration_enu_mps2.x(),
                                          imu[vehicle].acceleration_enu_mps2.y(),
                                          imu[vehicle].acceleration_enu_mps2.z()}},
                             {"height_z", height[vehicle].z_world_m},
                             {"initialized", estimate.initialized},
                             {"xy_valid", estimate.xy_valid},
                             {"xy_structural_valid", estimate.xy_structural_valid},
                             {"xy_peer_valid", estimate.xy_peer_valid},
                             {"spawn_prior_valid", estimate.spawn_prior_valid},
                             {"z_valid", estimate.z_valid},
                             {"height_assisted", estimate.height_assisted},
                             {"flow_valid", estimate.flow_valid},
                             {"stale_input", estimate.stale_input},
                             {"degenerate_geometry", estimate.degenerate_geometry},
                             {"mode", estimate.localization_mode},
                             {"confidence", estimate.position_confidence},
                             {"xy_uncertainty_m", estimate.xy_uncertainty_m},
                             {"reference_origin", estimate.reference_origin},
                             {"reference_seq", estimate.reference_seq},
                             {"reference_time_us", static_cast<long long>(estimate.reference_time_us)}}
                        .dump()
                     << '\n';
        }
      }

      if (t_s + 1e-9 < evaluation_start_s)
        continue;
      for (int vehicle = 0; vehicle < vehicles; ++vehicle)
      {
        const Estimate estimate = estimators[vehicle]->estimate();
        const Eigen::Vector3d truth = trajectory.Position(vehicle, t_s);
        const double error =
            Eigen::Vector2d(estimate.pose.x_m - truth.x(), estimate.pose.y_m - truth.y()).norm();
        sum_squared[vehicle] += error * error;
        maximum[vehicle] = std::max(maximum[vehicle], error);
        ++samples[vehicle];
        valid[vehicle] += estimate.xy_valid ? 1 : 0;
        structural[vehicle] += estimate.xy_structural_valid ? 1 : 0;
      }
    }
    const long long loop_end_ns = MonotonicNs();
    const double wall_s = static_cast<double>(loop_end_ns - loop_begin_ns) * 1e-9;
    if (loop_events.is_open())
      WriteLoopEvent(loop_events, "end", loop_end_ns);
    const double cpu_after = ProcessCpuSeconds();
    if (measurements_file.is_open())
      measurements_file.close();
    if (from_file && measurement_cursor != measurements.size())
      throw std::runtime_error("measurements file carries frames beyond the replay window");
    if (tof_frames == 0)
      throw std::runtime_error("no ToF frames were produced");
    if (tof_order_violations != 0)
      throw std::runtime_error("ToF frame was consumed before its tick predict");
    long long all_samples = 0;
    for (int vehicle = 0; vehicle < vehicles; ++vehicle)
      all_samples += samples[vehicle];
    if (all_samples == 0)
      throw std::runtime_error("no evaluation samples were produced");

    json vehicle_rows = json::array();
    json trajectory_vehicle_rows = json::array();
    double all_squared = 0.0;
    long long all_valid = 0;
    double all_maximum = 0.0;
    for (int vehicle = 0; vehicle < vehicles; ++vehicle)
    {
      const double rmse =
          samples[vehicle] ? std::sqrt(sum_squared[vehicle] / static_cast<double>(samples[vehicle])) : 0.0;
      vehicle_rows.push_back({{"vehicle", vehicle},
                              {"samples", samples[vehicle]},
                              {"xy_rmse_m", rmse},
                              {"max_xy_error_m", maximum[vehicle]},
                              {"xy_valid_fraction",
                               samples[vehicle] ? static_cast<double>(valid[vehicle]) / samples[vehicle] : 0.0},
                              {"xy_structural_fraction",
                               samples[vehicle] ? static_cast<double>(structural[vehicle]) / samples[vehicle]
                                                : 0.0}});
      trajectory_vehicle_rows.push_back({{"vehicle", vehicle},
                                         {"samples", trajectory.SampleCount(vehicle)},
                                         {"span_min_s", trajectory.VehicleSpanMin(vehicle)},
                                         {"span_max_s", trajectory.VehicleSpanMax(vehicle)}});
      all_squared += sum_squared[vehicle];
      all_valid += valid[vehicle];
      all_maximum = std::max(all_maximum, maximum[vehicle]);
    }

    const Summary estimator_summary = Summarize(estimator_tick_s);
    const Summary sensor_summary = Summarize(sensor_tick_s);
    const Summary fuse_summary = Summarize(tof_fuse_s);
    const Summary compute_summary = Summarize(tick_compute_s);
    const long long over_budget_ticks = CountOver(tick_compute_s, kLoopStepS);
    const long long schedule_deadline_misses = paced ? CountOver(schedule_lag_s, kLoopStepS) : 0;

    json timing;
    timing["budget_ms"] = kLoopStepS * 1e3;
    timing["estimator_ms"] = SummaryJson(estimator_summary, 1e3);
    timing["sensor_synthesis_ms"] = SummaryJson(sensor_summary, 1e3);
    timing["tof_fuse_ms"] = SummaryJson(fuse_summary, 1e3);
    timing["tick_compute_ms"] = SummaryJson(compute_summary, 1e3);
    timing["over_budget_ticks"] = over_budget_ticks;
    timing["over_budget_fraction"] = static_cast<double>(over_budget_ticks) / static_cast<double>(steps + 1);
    const double cpu_total_s = cpu_after - cpu_before;
    timing["cpu_user_plus_sys_s"] = cpu_total_s;
    timing["cpu_fraction_of_wall"] = wall_s > 0.0 ? cpu_total_s / wall_s : 0.0;
    if (paced)
    {
      const Summary lag_summary = Summarize(schedule_lag_s);
      timing["schedule_lag_ms"] = SummaryJson(lag_summary, 1e3);
      timing["schedule_deadline_misses"] = schedule_deadline_misses;
      timing["final_schedule_lag_ms"] = schedule_lag_s.empty() ? 0.0 : schedule_lag_s.back() * 1e3;
    }

    json output;
    output["schema"] = kOutputSchema;
    // 结果标识指向本实验克隆本身，避免把带相位选项的驱动标成未改动的生产路径。
    output["generator"] = "work/tof-tail-20261025/phase/board_localization_replay_phase.cpp";
    output["input_model"] = {{"fusion", "ToF + IMU + 高度辅助，无光流、无 UWB"},
                             {"profile", "nominal"},
                             {"noise_draw_order", kNoiseDrawOrder},
                             {"imu_bias", {{"accel_bias_mps2", kImuAccelBiasMps2},
                                           {"yaw_bias_rad", kImuYawBiasRad}}},
                             {"height_source", "SIM_HEIGHT_ASSIST"}};
    output["map"] = {{"path", map_path},
                     {"triangles", map->triangleCount()},
                     {"storage_bytes", map->storageBytes()},
                     {"load_s", map_load_s}};
    output["trajectory"] = {{"path", trajectory_path},
                            {"span_min_s", trajectory.SpanMin()},
                            {"span_max_s", trajectory.SpanMax()},
                            {"differencing_margin_s", kKinematicsHalfS},
                            {"vehicles", trajectory_vehicle_rows}};
    output["measurement"] = {{"kind", from_file ? "file" : "synthesized"},
                             {"carries", "tof_only"},
                             {"frames", tof_frames},
                             {"tof_fingerprint_fnv1a64", tof_fingerprint.Hex()},
                             {"input_fingerprint_fnv1a64", input_fingerprint.Hex()}};
    if (from_file)
      output["measurement"]["path"] = measurements_in;
    output["window"] = {{"start_s", start_s},
                        {"seconds", seconds},
                        {"evaluation_start_s", evaluation_start_s},
                        {"steps", steps + 1}};
    output["loop"] = {{"step_s", kLoopStepS},
                      {"paced", paced},
                      {"tof_hz", tof_hz},
                      {"vehicles", vehicles},
                      {"seed", seed},
                      {"clockid", kClockId},
                      {"begin_ns", loop_begin_ns},
                      {"end_ns", loop_end_ns},
                      {"elapsed_s", wall_s},
                      {"wall_s", wall_s},
                      {"ticks_per_second", (steps + 1) / wall_s},
                      {"deadline_misses", schedule_deadline_misses},
                      {"compute_over_budget_ticks", over_budget_ticks},
                      {"sensor_generation_s", sensor_s},
                      {"sensor_generation_hz", tof_frames / sensor_s},
                      {"estimator_s", estimator_s},
                      {"estimator_ticks_per_second", (steps + 1) / estimator_s}};
    // 相位非 0 时在结果里标出，保持相位为 0 的结果与生产逐字段一致。
    if (tof_phase_frac != 0.0)
      output["loop"]["tof_phase_frac"] = tof_phase_frac;
    output["timing"] = timing;
    output["memory"] = {{"rss_after_map_load_kib", rss_after_load},
                        {"peak_rss_after_map_load_kib", peak_after_load},
                        {"peak_rss_kib", PeakRssKiB()},
                        {"steady_rss_kib", CurrentRssKiB()}};
    output["tof"] = {{"frames", tof_frames},
                     {"fused_accepted", tof_accepted},
                     {"cells", tof_cells},
                     {"cells_valid", tof_cells_valid},
                     {"consumer_order", kFrameConsumerOrder},
                     {"order_violations", tof_order_violations}};
    output["vehicles"] = vehicle_rows;
    output["xy_rmse_m"] = std::sqrt(all_squared / static_cast<double>(all_samples));
    output["max_xy_error_m"] = all_maximum;
    output["xy_valid_fraction"] = static_cast<double>(all_valid) / static_cast<double>(all_samples);
    output["samples"] = all_samples;

    std::ofstream file(output_path);
    if (!file)
      throw std::runtime_error("cannot open output: " + output_path);
    file << output.dump(2) << std::endl;
    if (!file.good())
      throw std::runtime_error("failed to write output");
    std::cout << output.dump(2) << std::endl;
    return 0;
  }
  catch (const std::exception &error)
  {
    std::cerr << "error: " << error.what() << std::endl;
    return 1;
  }
}
