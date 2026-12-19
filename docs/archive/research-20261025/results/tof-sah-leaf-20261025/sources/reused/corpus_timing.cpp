/**
 * @file corpus_timing.cpp
 * @brief 同一线程交替计时 baseline 与 candidate 地图的整段语料查询。
 *
 * 链接仓库生产 terrain.cpp；地图加载与语料解析都在计时之外，计时区间内只做 raycast
 * 与命中校验和累加（防止编译器消除查询），不写 JSON、不引入额外内核。
 * 语料条数与命中数按参数硬校验，两模型校验和必须一致，否则以非零退出。
 */
#include "companion/terrain.hpp"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <vector>

int main(int argc, char** argv) {
  if (argc < 8) {
    std::fprintf(stderr,
                 "usage: corpus_timing <baseline.rmtmap> <candidate.rmtmap> <corpus.jsonl> <pairs> <out.json> "
                 "<expected_rays> <expected_found>\n");
    return 2;
  }
  const std::string basePath = argv[1], candPath = argv[2], corpusPath = argv[3], outPath = argv[5];
  const int pairs = std::atoi(argv[4]);
  const long expectedRays = std::strtol(argv[6], nullptr, 10);
  const long expectedFound = std::strtol(argv[7], nullptr, 10);
  if (pairs <= 0) { std::fprintf(stderr, "pairs must be > 0\n"); return 2; }

  std::shared_ptr<const companion::TerrainMap> base, cand;
  try {
    base = companion::TerrainMap::load(basePath);
    cand = companion::TerrainMap::load(candPath);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "map load failed: %s\n", e.what());
    return 1;
  }

  // 语料在计时之外解析完毕。
  std::vector<double> origins, rays, maxDepths;
  {
    std::ifstream in(corpusPath);
    if (!in) { std::fprintf(stderr, "cannot read corpus: %s\n", corpusPath.c_str()); return 1; }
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
      for (int i = 0; i < 3; ++i) { origins.push_back(j["o"][i].get<double>()); rays.push_back(j["r"][i].get<double>()); }
      maxDepths.push_back(j["m"].get<double>());
    }
  }
  const long n = (long)maxDepths.size();
  if (n != expectedRays) {
    std::fprintf(stderr, "corpus rays %ld != expected %ld\n", n, expectedRays);
    return 1;
  }

  struct Run { double ms; long found; double checksum; };
  auto runOnce = [&](const companion::TerrainMap& map) -> Run {
    const auto t0 = std::chrono::steady_clock::now();
    long found = 0;
    double checksum = 0.0;
    for (long i = 0; i < n; ++i) {
      const Eigen::Vector3d origin(origins[3 * i], origins[3 * i + 1], origins[3 * i + 2]);
      const Eigen::Vector3d ray(rays[3 * i], rays[3 * i + 1], rays[3 * i + 2]);
      companion::TerrainMap::Hit hit;
      if (map.raycast(origin, ray, maxDepths[i], hit)) {
        ++found;
        checksum += hit.depth_m + hit.normal.x() + hit.normal.y() + hit.normal.z();
      }
    }
    const auto t1 = std::chrono::steady_clock::now();
    return {std::chrono::duration<double, std::milli>(t1 - t0).count(), found, checksum};
  };

  std::vector<Run> baseRuns, candRuns;
  for (int p = 0; p < pairs; ++p) {
    if (p % 2 == 0) {
      baseRuns.push_back(runOnce(*base));
      candRuns.push_back(runOnce(*cand));
    } else {
      candRuns.push_back(runOnce(*cand));
      baseRuns.push_back(runOnce(*base));
    }
  }

  // 偶数个样本取中间两数平均，奇数取中位。
  auto median = [](std::vector<double> v) {
    std::sort(v.begin(), v.end());
    const size_t m = v.size();
    if (m == 0) return 0.0;
    if (m % 2 == 1) return v[m / 2];
    return 0.5 * (v[m / 2 - 1] + v[m / 2]);
  };
  std::vector<double> bms, cms;
  nlohmann::json out;
  out["baseline_map"] = basePath;
  out["candidate_map"] = candPath;
  out["corpus"] = corpusPath;
  out["pairs"] = pairs;
  out["rays"] = n;
  out["expected_rays"] = expectedRays;
  out["expected_found"] = expectedFound;
  out["baseline_runs_ms"] = nlohmann::json::array();
  out["candidate_runs_ms"] = nlohmann::json::array();
  for (const auto& r : baseRuns) { out["baseline_runs_ms"].push_back(r.ms); bms.push_back(r.ms); }
  for (const auto& r : candRuns) { out["candidate_runs_ms"].push_back(r.ms); cms.push_back(r.ms); }

  auto allSame = [](const std::vector<Run>& runs) {
    for (const auto& r : runs)
      if (r.found != runs[0].found || r.checksum != runs[0].checksum || !std::isfinite(r.checksum)) return false;
    return true;
  };
  const bool internalStable = allSame(baseRuns) && allSame(candRuns);
  const bool crossConsistent = baseRuns[0].found == expectedFound && candRuns[0].found == expectedFound &&
                               baseRuns[0].checksum == candRuns[0].checksum;
  const bool checksumStable = internalStable && crossConsistent;
  out["baseline_found"] = baseRuns[0].found;
  out["candidate_found"] = candRuns[0].found;
  out["baseline_checksum"] = baseRuns[0].checksum;
  out["candidate_checksum"] = candRuns[0].checksum;
  out["internal_stable"] = internalStable;
  out["cross_consistent"] = crossConsistent;
  out["checksum_stable"] = checksumStable;
  const double bmed = median(bms), cmed = median(cms);
  out["baseline_median_ms"] = bmed;
  out["candidate_median_ms"] = cmed;
  out["speedup"] = cmed > 0 ? bmed / cmed : 0.0;

  std::ofstream of(outPath, std::ios::binary | std::ios::trunc);
  if (!of) { std::fprintf(stderr, "cannot write output: %s\n", outPath.c_str()); return 1; }
  of << out.dump(2) << "\n";
  of.close();

  std::printf("rays=%ld pairs=%d baseline_median=%.3fms candidate_median=%.3fms speedup=%.4f stable=%d\n",
              n, pairs, bmed, cmed, cmed > 0 ? bmed / cmed : 0.0, (int)checksumStable);
  return checksumStable ? 0 : 1;
}
