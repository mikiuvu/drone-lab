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
 *
 * --paced 0（默认）以最快速度回放，输出的是吞吐上限，不是定频实录；
 * --paced 1 按 100 Hz 步长调度，输出完成 tick 与截止期错过次数。
 */

#include "companion/estimator.hpp"
#include "companion/terrain.hpp"
#include "tof_error_model.hpp"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Geometry>

using json = nlohmann::json;
using namespace companion;

namespace
{

constexpr int kMaxVehicles = 4;
constexpr int kTofCells = 64;
constexpr double kLoopStepS = 0.01;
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

struct Sample
{
  double t_s{0};
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  double yaw_rad{0};
};

class Trajectory
{
 public:
  static Trajectory Load(const std::string &_path)
  {
    std::ifstream file(_path);
    if (!file)
      throw std::runtime_error("cannot open trajectory: " + _path);
    Trajectory trajectory;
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
      if (vehicle < 0 || vehicle >= kMaxVehicles)
        continue;
      Sample sample;
      sample.t_s = record.at("sim_time_us").get<double>() * 1e-6;
      sample.position = Eigen::Vector3d(record.at("x_m").get<double>(), record.at("y_m").get<double>(),
                                        record.at("z_m").get<double>());
      sample.yaw_rad = record.at("yaw_rad").get<double>();
      trajectory.samples_[vehicle].push_back(sample);
    }
    for (auto &samples : trajectory.samples_)
    {
      if (samples.size() < 2)
        throw std::runtime_error("trajectory has too few samples for a vehicle");
      std::sort(samples.begin(), samples.end(),
                [](const Sample &_a, const Sample &_b) { return _a.t_s < _b.t_s; });
      for (size_t i = 1; i < samples.size(); ++i)
        samples[i].yaw_rad = samples[i - 1].yaw_rad + wrapAngle(samples[i].yaw_rad - samples[i - 1].yaw_rad);
      trajectory.t_min_ = trajectory.has_span_ ? std::min(trajectory.t_min_, samples.front().t_s)
                                               : samples.front().t_s;
      trajectory.t_max_ = trajectory.has_span_ ? std::max(trajectory.t_max_, samples.back().t_s)
                                               : samples.back().t_s;
      trajectory.has_span_ = true;
    }
    return trajectory;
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

  // 所有车辆记录时间范围的交集，用于校验窗口确实落在可用区间内。
  double SpanMin() const { return t_min_; }
  double SpanMax() const { return t_max_; }

 private:
  std::array<std::vector<Sample>, kMaxVehicles> samples_;
  double t_min_{0.0};
  double t_max_{0.0};
  bool has_span_{false};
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
    Eigen::Vector3d direction(unit(rng), unit(rng), 0.0);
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

}  // namespace

int main(int argc, char **argv)
{
  try
  {
    std::string map_path;
    std::string trajectory_path;
    std::string output_path;
    double start_s = 7.0;
    double seconds = 24.0;
    double evaluation_start_s = 3.0;
    double tof_hz = 15.0;
    int seed = 2027;
    int vehicles = 1;
    bool paced = false;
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
          "[--vehicles 1] [--paced 0]");
    if (!std::isfinite(start_s))
      throw std::runtime_error("--start must be finite");

    const auto load_begin = std::chrono::steady_clock::now();
    const auto map = TerrainMap::loadCompact(map_path);
    const double map_load_s = Since(load_begin);
    const long long rss_after_load = CurrentRssKiB();
    const long long peak_after_load = PeakRssKiB();

    const Trajectory trajectory = Trajectory::Load(trajectory_path);
    if (start_s < trajectory.SpanMin() - 1e-9 || start_s + seconds > trajectory.SpanMax() + 1e-9)
      throw std::runtime_error("window lies outside the recorded trajectory span");

    const int steps = static_cast<int>(std::lround(seconds / kLoopStepS));
    const std::array<TofMount, 3> mounts{Mount(0), Mount(1), Mount(2)};
    const drone_sim::research::TofNoiseProfile profile = NominalProfile();
    const DeviceConstants device = MakeDeviceConstants(seed);

    std::vector<std::unique_ptr<Estimator>> estimators;
    std::array<std::array<drone_sim::research::TofNoiseDevice, 3>, kMaxVehicles> devices;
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
      for (int sensor = 0; sensor < 3; ++sensor)
        config.tof_mounts[sensor] = mounts[sensor];
      estimators.push_back(std::make_unique<Estimator>(config));
      for (int sensor = 0; sensor < 3; ++sensor)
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
    long long misses = 0;
    double sensor_s = 0.0;
    double estimator_s = 0.0;
    const double tof_period = 1.0 / tof_hz;
    int tof_index = 0;

    const auto run_begin = std::chrono::steady_clock::now();
    for (int tick = 0; tick <= steps; ++tick)
    {
      const auto scheduled =
          run_begin + std::chrono::microseconds(static_cast<long long>(tick) * 10000);
      if (paced)
        std::this_thread::sleep_until(scheduled);
      const double t_s = start_s + tick * kLoopStepS;
      const uint64_t stamp = static_cast<uint64_t>(std::llround(t_s * 1e6));

      // 合成 IMU 与高度辅助属于传感器侧开销，不计入估计器耗时。
      const auto sensor_begin = std::chrono::steady_clock::now();
      std::array<ImuSample, kMaxVehicles> imu;
      std::array<HeightAssistSample, kMaxVehicles> height;
      for (int vehicle = 0; vehicle < vehicles; ++vehicle)
      {
        const Eigen::Vector3d truth = trajectory.Position(vehicle, t_s);
        imu[vehicle].sim_time_us = stamp;
        imu[vehicle].attitude_valid = true;
        imu[vehicle].acceleration_valid = true;
        imu[vehicle].pressure_valid = false;
        imu[vehicle].roll_flu_rad = 0.0;
        imu[vehicle].pitch_flu_rad = 0.0;
        imu[vehicle].yaw_enu_rad =
            trajectory.Yaw(vehicle, t_s) + device.yaw_bias[vehicle] + kImuYawWhiteRad * normal(noise);
        imu[vehicle].acceleration_enu_mps2 =
            trajectory.Acceleration(vehicle, t_s) + device.accel_bias[vehicle] +
            Eigen::Vector3d(kImuAccelWhiteMps2 * normal(noise), kImuAccelWhiteMps2 * normal(noise), 0.0);
        height[vehicle] = {stamp, truth.z() + kHeightWhiteM * normal(noise), "SIM_HEIGHT_ASSIST"};
      }
      sensor_s += Since(sensor_begin);

      const auto estimator_begin = std::chrono::steady_clock::now();
      for (int vehicle = 0; vehicle < vehicles; ++vehicle)
      {
        estimators[vehicle]->predict(imu[vehicle]);
        if (tick % 2 == 0)
          estimators[vehicle]->fuseHeightAssist(height[vehicle]);
      }
      estimator_s += Since(estimator_begin);

      while (static_cast<double>(tof_index) * tof_period <= tick * kLoopStepS + 1e-9)
      {
        const double tof_t = start_s + static_cast<double>(tof_index) * tof_period;
        if (tof_t > start_s + seconds + 1e-9)
          break;
        const uint64_t tof_stamp = static_cast<uint64_t>(std::llround(tof_t * 1e6));
        for (int vehicle = 0; vehicle < vehicles; ++vehicle)
        {
          const Eigen::Vector3d exposure_position = trajectory.Position(vehicle, tof_t);
          const Eigen::Matrix3d rotation =
              Eigen::AngleAxisd(trajectory.Yaw(vehicle, tof_t), Eigen::Vector3d::UnitZ())
                  .toRotationMatrix();
          for (int sensor = 0; sensor < 3; ++sensor)
          {
            const TofMount &mount = mounts[sensor];
            const Eigen::Vector3d origin = exposure_position + rotation * mount.translation_body_m;
            const drone_sim::research::TofFrameError frame_error =
                drone_sim::research::MakeTofFrameError(profile, static_cast<uint64_t>(seed),
                                                       vehicle, sensor,
                                                       static_cast<int64_t>(tof_stamp));
            // 射线求交与噪声施加属于传感器侧开销；fuseTof 才计入估计器耗时。
            const auto frame_begin = std::chrono::steady_clock::now();
            TofFrame frame;
            frame.sim_time_us = tof_stamp;
            frame.sensor_index = sensor;
            for (int cell = 0; cell < kTofCells; ++cell)
            {
              ++tof_cells;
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
              frame.distance_m[cell] = pixel.distance_m;
              frame.valid[cell] = 1;
              ++tof_cells_valid;
            }
            sensor_s += Since(frame_begin);
            const auto fuse_begin = std::chrono::steady_clock::now();
            ++tof_frames;
            if (estimators[vehicle]->fuseTof(frame).accepted)
              ++tof_accepted;
            estimator_s += Since(fuse_begin);
          }
        }
        ++tof_index;
      }

      if (paced &&
          std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - scheduled).count() >
              10.0)
        ++misses;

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
    const double wall_s = Since(run_begin);
    if (tof_frames == 0)
      throw std::runtime_error("no ToF frames were produced");
    long long all_samples = 0;
    for (int vehicle = 0; vehicle < vehicles; ++vehicle)
      all_samples += samples[vehicle];
    if (all_samples == 0)
      throw std::runtime_error("no evaluation samples were produced");

    json vehicle_rows = json::array();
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
      all_squared += sum_squared[vehicle];
      all_valid += valid[vehicle];
      all_maximum = std::max(all_maximum, maximum[vehicle]);
    }

    json output;
    output["schema"] = 1;
    output["generator"] = "simulation/research/board_localization_replay.cpp";
    output["input_model"] = {{"fusion", "ToF + IMU + 高度辅助，无光流、无 UWB"},
                             {"profile", "nominal"},
                             {"imu_bias", {{"accel_bias_mps2", kImuAccelBiasMps2},
                                           {"yaw_bias_rad", kImuYawBiasRad}}},
                             {"height_source", "SIM_HEIGHT_ASSIST"}};
    output["map"] = {{"path", map_path},
                     {"triangles", map->triangleCount()},
                     {"storage_bytes", map->storageBytes()},
                     {"load_s", map_load_s}};
    output["trajectory"] = {{"path", trajectory_path},
                            {"span_min_s", trajectory.SpanMin()},
                            {"span_max_s", trajectory.SpanMax()}};
    output["window"] = {{"start_s", start_s},
                        {"seconds", seconds},
                        {"evaluation_start_s", evaluation_start_s},
                        {"steps", steps + 1}};
    output["loop"] = {{"step_s", kLoopStepS},
                      {"paced", paced},
                      {"tof_hz", tof_hz},
                      {"vehicles", vehicles},
                      {"seed", seed},
                      {"wall_s", wall_s},
                      {"ticks_per_second", (steps + 1) / wall_s},
                      {"deadline_misses", misses},
                      {"sensor_generation_s", sensor_s},
                      {"sensor_generation_hz", tof_frames / sensor_s},
                      {"estimator_s", estimator_s},
                      {"estimator_ticks_per_second", (steps + 1) / estimator_s}};
    output["memory"] = {{"rss_after_map_load_kib", rss_after_load},
                        {"peak_rss_after_map_load_kib", peak_after_load},
                        {"peak_rss_kib", PeakRssKiB()},
                        {"steady_rss_kib", CurrentRssKiB()}};
    output["tof"] = {{"frames", tof_frames},
                     {"fused_accepted", tof_accepted},
                     {"cells", tof_cells},
                     {"cells_valid", tof_cells_valid}};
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
