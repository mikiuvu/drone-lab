/**
 * @file probe_count_main.cpp
 * @brief 用计数副本载入指定地图，对同一语料跑一遍以统计包围盒/三角形工作量。
 *
 * 计数副本仅用于工作量计数，其耗时不计入性能结论；性能以生产 terrain.cpp 为准。
 * 汇总由计数副本的 Emitter 在进程退出时按 BVH_COUNTS_OUT 写出。
 */
#include "companion/terrain.hpp"

#include <nlohmann/json.hpp>

#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>

int main(int argc, char** argv) {
  if (argc < 3) {
    std::fprintf(stderr, "usage: probe_count <map.rmtmap> <corpus.jsonl> [expected_rays]\n");
    return 2;
  }
  const long expectedRays = (argc >= 4) ? std::strtol(argv[3], nullptr, 10) : 50299;
  std::shared_ptr<const companion::TerrainMap> map;
  try {
    map = companion::TerrainMap::load(argv[1]);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "map load failed: %s\n", e.what());
    return 1;
  }
  std::ifstream in(argv[2]);
  if (!in) { std::fprintf(stderr, "cannot read corpus: %s\n", argv[2]); return 1; }
  long rays = 0;
  std::string line;
  while (std::getline(in, line)) {
    if (line.empty()) continue;
    nlohmann::json j;
    try {
      j = nlohmann::json::parse(line);
    } catch (const std::exception&) {
      std::fprintf(stderr, "corpus parse error\n");
      return 1;
    }
    if (!j.contains("o") || !j.contains("r") || !j.contains("m")) { std::fprintf(stderr, "corpus shape error\n"); return 1; }
    const Eigen::Vector3d origin(j["o"][0].get<double>(), j["o"][1].get<double>(), j["o"][2].get<double>());
    const Eigen::Vector3d ray(j["r"][0].get<double>(), j["r"][1].get<double>(), j["r"][2].get<double>());
    companion::TerrainMap::Hit hit;
    map->raycast(origin, ray, j["m"].get<double>(), hit);
    ++rays;
  }
  std::printf("probe rays=%ld\n", rays);
  if (rays != expectedRays) {
    std::fprintf(stderr, "probe rays %ld != expected %ld\n", rays, expectedRays);
    return 1;
  }
  return 0;
}
