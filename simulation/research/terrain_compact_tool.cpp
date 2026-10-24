/**
 * @file terrain_compact_tool.cpp
 * @brief 地形内存与几何核对工具，全部走 companion::TerrainMap 的既有实现。
 *
 * 用法：
 *   terrain_compact_tool baseline <raw.f32>
 *   terrain_compact_tool export   <raw.f32> <out.rmtmap>
 *   terrain_compact_tool load     <out.rmtmap>
 *   terrain_compact_tool verify   <raw.f32> <out.rmtmap> <trajectory.jsonl>
 */

#include "companion/estimator.hpp"
#include "companion/terrain.hpp"

#include <nlohmann/json.hpp>

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Geometry>

using json = nlohmann::json;

namespace
{

constexpr int kVehicles = 4;
constexpr int kCells = 64;

// VmHWM 为进程生命周期内最大驻留集，单位 KiB。
long long PeakRssKiB()
{
  std::ifstream status("/proc/self/status");
  std::string line;
  while (std::getline(status, line))
    if (line.rfind("VmHWM:", 0) == 0)
      return std::stoll(line.substr(6));
  return -1;
}

double Seconds(const std::chrono::steady_clock::time_point &_begin)
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - _begin).count();
}

companion::TofMount Mount(int _sensor)
{
  companion::TofMount mount;
  mount.yaw_rad = _sensor * 2.0 * companion::kPi / 3.0;
  mount.roll_rad = 0.0;
  mount.pitch_down_rad = 0.3490658503988659;
  mount.translation_body_m =
      Eigen::AngleAxisd(mount.yaw_rad, Eigen::Vector3d::UnitZ()).toRotationMatrix() *
      Eigen::Vector3d(0.055, 0.0, 0.0);
  mount.horizontal_fov_rad = companion::kPi / 4.0;
  mount.vertical_fov_rad = companion::kPi / 4.0;
  mount.min_range_m = 0.02;
  mount.max_range_m = 4.0;
  return mount;
}

struct Pose
{
  int vehicle{0};
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  double yaw_rad{0};
};

std::vector<Pose> LoadPoses(const std::string &_path)
{
  std::ifstream file(_path);
  if (!file)
    throw std::runtime_error("cannot open trajectory: " + _path);
  std::vector<Pose> poses;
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
    if (vehicle < 0 || vehicle >= kVehicles)
      continue;
    Pose pose;
    pose.vehicle = vehicle;
    pose.position = Eigen::Vector3d(record.at("x_m").get<double>(), record.at("y_m").get<double>(),
                                    record.at("z_m").get<double>());
    pose.yaw_rad = record.at("yaw_rad").get<double>();
    poses.push_back(pose);
  }
  if (poses.empty())
    throw std::runtime_error("trajectory has no usable samples");
  return poses;
}

int Baseline(const std::string &_raw)
{
  const auto begin = std::chrono::steady_clock::now();
  const auto map = companion::TerrainMap::load(_raw);
  const double seconds = Seconds(begin);
  json out;
  out["command"] = "baseline";
  out["terrain"] = _raw;
  out["triangles"] = map->triangleCount();
  out["storage_bytes"] = map->storageBytes();
  out["storage_mib"] = map->storageBytes() / 1048576.0;
  out["load_s"] = seconds;
  out["peak_rss_kib"] = PeakRssKiB();
  out["peak_rss_mib"] = PeakRssKiB() / 1024.0;
  std::cout << out.dump(2) << std::endl;
  return 0;
}

int Export(const std::string &_raw, const std::string &_out)
{
  const auto begin = std::chrono::steady_clock::now();
  const auto map = companion::TerrainMap::load(_raw);
  if (!map->saveCompact(_out))
    throw std::runtime_error("cannot write compact terrain: " + _out);
  const double seconds = Seconds(begin);
  std::ifstream file(_out, std::ios::binary | std::ios::ate);
  json out;
  out["command"] = "export";
  out["terrain"] = _raw;
  out["output"] = _out;
  out["triangles"] = map->triangleCount();
  out["storage_bytes"] = map->storageBytes();
  out["file_bytes"] = file ? static_cast<long long>(file.tellg()) : -1;
  out["file_mib"] = out["file_bytes"].get<long long>() / 1048576.0;
  out["export_s"] = seconds;
  out["peak_rss_kib"] = PeakRssKiB();
  out["peak_rss_mib"] = PeakRssKiB() / 1024.0;
  std::cout << out.dump(2) << std::endl;
  return 0;
}

int Load(const std::string &_file)
{
  const auto begin = std::chrono::steady_clock::now();
  // 走既有 loader 的 magic 自动识别，验证 .rmtmap 可以直接作为 --terrain 传入。
  const auto map = companion::TerrainMap::load(_file);
  const double seconds = Seconds(begin);
  json out;
  out["command"] = "load";
  out["file"] = _file;
  out["loader"] = "TerrainMap::load (magic autodetect)";
  out["triangles"] = map->triangleCount();
  out["storage_bytes"] = map->storageBytes();
  out["storage_mib"] = map->storageBytes() / 1048576.0;
  out["load_s"] = seconds;
  out["peak_rss_kib"] = PeakRssKiB();
  out["peak_rss_mib"] = PeakRssKiB() / 1024.0;
  std::cout << out.dump(2) << std::endl;
  return 0;
}

int Verify(const std::string &_raw, const std::string &_file, const std::string &_poses)
{
  const auto reference = companion::TerrainMap::load(_raw);
  const auto compact = companion::TerrainMap::loadCompact(_file);
  // 同一路径经既有 loader 的 magic 自动识别，必须落到与 loadCompact 一致的索引。
  const auto autodetect = companion::TerrainMap::load(_file);
  const auto poses = LoadPoses(_poses);
  std::array<companion::TofMount, 3> mounts{Mount(0), Mount(1), Mount(2)};
  long long rays = 0;
  long long both_hit = 0;
  long long both_miss = 0;
  long long hit_disagree = 0;
  long long depth_mismatch = 0;
  double max_difference = 0.0;
  double sum_squared = 0.0;
  long long autodetect_hit_disagree = 0;
  long long autodetect_depth_mismatch = 0;
  double autodetect_max_difference = 0.0;
  for (const auto &pose : poses)
  {
    const Eigen::Matrix3d rotation =
        Eigen::AngleAxisd(pose.yaw_rad, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    for (int sensor = 0; sensor < 3; ++sensor)
    {
      const auto &mount = mounts[sensor];
      const Eigen::Vector3d origin = pose.position + rotation * mount.translation_body_m;
      for (int cell = 0; cell < kCells; ++cell)
      {
        const Eigen::Vector3d ray =
            rotation * companion::Estimator::tofRayBody(mount, cell / 8, cell % 8);
        companion::TerrainMap::Hit a;
        companion::TerrainMap::Hit b;
        companion::TerrainMap::Hit c;
        const bool ha = reference->raycast(origin, ray, mount.max_range_m, a);
        const bool hb = compact->raycast(origin, ray, mount.max_range_m, b);
        const bool hc = autodetect->raycast(origin, ray, mount.max_range_m, c);
        ++rays;
        if (ha && hc)
        {
          const double difference = std::abs(a.depth_m - c.depth_m);
          autodetect_max_difference = std::max(autodetect_max_difference, difference);
          if (difference > 1e-9)
            ++autodetect_depth_mismatch;
        }
        else if (ha != hc)
          ++autodetect_hit_disagree;
        if (ha && hb)
        {
          ++both_hit;
          const double difference = std::abs(a.depth_m - b.depth_m);
          max_difference = std::max(max_difference, difference);
          sum_squared += difference * difference;
          if (difference > 1e-9)
            ++depth_mismatch;
        }
        else if (!ha && !hb)
          ++both_miss;
        else
          ++hit_disagree;
      }
    }
  }
  json out;
  out["command"] = "verify";
  out["terrain"] = _raw;
  out["file"] = _file;
  out["poses"] = poses.size();
  out["rays"] = rays;
  out["both_hit"] = both_hit;
  out["both_miss"] = both_miss;
  out["hit_disagree"] = hit_disagree;
  out["depth_mismatch"] = depth_mismatch;
  out["max_abs_depth_diff_m"] = max_difference;
  out["rms_depth_diff_m"] = both_hit ? std::sqrt(sum_squared / static_cast<double>(both_hit)) : 0.0;
  out["reference_triangles"] = reference->triangleCount();
  out["compact_triangles"] = compact->triangleCount();
  out["reference_storage_bytes"] = reference->storageBytes();
  out["compact_storage_bytes"] = compact->storageBytes();
  out["autodetect_triangles"] = autodetect->triangleCount();
  out["autodetect_storage_bytes"] = autodetect->storageBytes();
  out["autodetect_hit_disagree"] = autodetect_hit_disagree;
  out["autodetect_depth_mismatch"] = autodetect_depth_mismatch;
  out["autodetect_max_abs_depth_diff_m"] = autodetect_max_difference;
  std::cout << out.dump(2) << std::endl;
  return hit_disagree == 0 && depth_mismatch == 0 && autodetect_hit_disagree == 0 &&
                 autodetect_depth_mismatch == 0
             ? 0
             : 2;
}

}  // namespace

int main(int argc, char **argv)
{
  try
  {
    if (argc < 3)
      throw std::runtime_error("usage: terrain_compact_tool baseline|export|load|verify ...");
    const std::string command = argv[1];
    if (command == "baseline" && argc == 3)
      return Baseline(argv[2]);
    if (command == "export" && argc == 4)
      return Export(argv[2], argv[3]);
    if (command == "load" && argc == 3)
      return Load(argv[2]);
    if (command == "verify" && argc == 5)
      return Verify(argv[2], argv[3], argv[4]);
    throw std::runtime_error("invalid arguments for " + command);
  }
  catch (const std::exception &error)
  {
    std::cerr << "error: " << error.what() << std::endl;
    return 1;
  }
}
