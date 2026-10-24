/**
 * @file corpus_compare.cpp
 * @brief 同一线程加载 baseline 与 candidate 紧凑地图，逐射线比较 raycast 结果的位一致性。
 *
 * 链接仓库生产 terrain.cpp（不改动），两条地图各自走同一份 raycast。
 * 未命中时不读取 hit（未初始化），命中时按 double 位模式比较 depth/point/normal，
 * 并核对有限性与单位法向；差异记录前 10 条原始射线，任何位差异都不会被距离阈值掩盖。
 * 语料按严格口径校验：非空行必须可解析且含有限 o/r/m，否则计入失败，不跳过。
 */
#include "companion/terrain.hpp"

#include <nlohmann/json.hpp>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

namespace {

bool sameBits(const double* a, const double* b, size_t count) {
  return std::memcmp(a, b, count * sizeof(double)) == 0;
}
bool allFinite(const double* a, size_t count) {
  for (size_t i = 0; i < count; ++i) if (!std::isfinite(a[i])) return false;
  return true;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 7) {
    std::fprintf(stderr,
                 "usage: corpus_compare <baseline.rmtmap> <candidate.rmtmap> <corpus.jsonl> <out.json> "
                 "<expected_found> <expected_rays>\n");
    return 2;
  }
  const std::string basePath = argv[1], candPath = argv[2], corpusPath = argv[3], outPath = argv[4];
  const long expectedFound = std::strtol(argv[5], nullptr, 10);
  const long expectedCount = std::strtol(argv[6], nullptr, 10);

  std::shared_ptr<const companion::TerrainMap> base, cand;
  try {
    base = companion::TerrainMap::load(basePath);
    cand = companion::TerrainMap::load(candPath);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "map load failed: %s\n", e.what());
    return 1;
  }

  std::ifstream in(corpusPath);
  if (!in) { std::fprintf(stderr, "cannot read corpus: %s\n", corpusPath.c_str()); return 1; }

  long rays = 0, lineNo = 0, parseErrors = 0, shapeErrors = 0, nonFiniteInput = 0;
  long baseFound = 0, candFound = 0, foundMismatch = 0;
  long depthMismatch = 0, pointMismatch = 0, normalMismatch = 0, nonfinite = 0, normBad = 0;
  nlohmann::json diffs = nlohmann::json::array();
  nlohmann::json corpusErrors = nlohmann::json::array();
  auto pushCorpusError = [&](const char* reason, const std::string& text) {
    if (corpusErrors.size() < 10)
      corpusErrors.push_back({{"line", lineNo}, {"reason", reason}, {"text", text.size() > 200 ? text.substr(0, 200) : text}});
  };

  std::string line;
  while (std::getline(in, line)) {
    ++lineNo;
    if (line.empty()) continue;
    nlohmann::json j;
    try {
      j = nlohmann::json::parse(line);
    } catch (const std::exception&) {
      ++parseErrors;
      pushCorpusError("parse", line);
      continue;
    }
    if (!j.is_object() || !j.contains("o") || !j.contains("r") || !j.contains("m")) {
      ++shapeErrors;
      pushCorpusError("missing_field", line);
      continue;
    }
    if (!j["o"].is_array() || j["o"].size() != 3 || !j["r"].is_array() || j["r"].size() != 3 || !j["m"].is_number()) {
      ++shapeErrors;
      pushCorpusError("shape", line);
      continue;
    }
    double ov[3], rv[3], maxDepth;
    try {
      for (int i = 0; i < 3; ++i) { ov[i] = j["o"][i].get<double>(); rv[i] = j["r"][i].get<double>(); }
      maxDepth = j["m"].get<double>();
    } catch (const std::exception&) {
      ++shapeErrors;
      pushCorpusError("value_type", line);
      continue;
    }
    if (!allFinite(ov, 3) || !allFinite(rv, 3) || !std::isfinite(maxDepth)) {
      ++nonFiniteInput;
      pushCorpusError("nonfinite", line);
      continue;
    }

    const Eigen::Vector3d origin(ov[0], ov[1], ov[2]);
    const Eigen::Vector3d ray(rv[0], rv[1], rv[2]);
    ++rays;
    companion::TerrainMap::Hit hb, hc;
    const bool fb = base->raycast(origin, ray, maxDepth, hb);
    const bool fc = cand->raycast(origin, ray, maxDepth, hc);
    if (fb) ++baseFound;
    if (fc) ++candFound;
    if (fb != fc) {
      ++foundMismatch;
      if (diffs.size() < 10)
        diffs.push_back({{"kind", "found"}, {"line", lineNo}, {"o", {origin.x(), origin.y(), origin.z()}},
                         {"r", {ray.x(), ray.y(), ray.z()}}, {"m", maxDepth},
                         {"baseline_found", fb}, {"candidate_found", fc}});
      continue;  // 未命中侧不读取 hit
    }
    if (!fb) continue;  // 两侧都未命中
    const bool depthDiff = !sameBits(&hb.depth_m, &hc.depth_m, 1);
    const bool pointDiff = !sameBits(hb.point.data(), hc.point.data(), 3);
    const bool normalDiff = !sameBits(hb.normal.data(), hc.normal.data(), 3);
    const bool finite = allFinite(&hb.depth_m, 1) && allFinite(hb.point.data(), 3) && allFinite(hb.normal.data(), 3) &&
                        allFinite(&hc.depth_m, 1) && allFinite(hc.point.data(), 3) && allFinite(hc.normal.data(), 3);
    const double nb = hb.normal.norm(), nc = hc.normal.norm();
    const bool normOk = std::abs(nb - 1.0) < 1e-9 && std::abs(nc - 1.0) < 1e-9;
    if (depthDiff) ++depthMismatch;
    if (pointDiff) ++pointMismatch;
    if (normalDiff) ++normalMismatch;
    if (!finite) ++nonfinite;
    if (!normOk) ++normBad;
    if ((depthDiff || pointDiff || normalDiff || !finite || !normOk) && diffs.size() < 10) {
      nlohmann::json d;
      d["kind"] = "hit";
      d["line"] = lineNo;
      d["o"] = {origin.x(), origin.y(), origin.z()};
      d["r"] = {ray.x(), ray.y(), ray.z()};
      d["m"] = maxDepth;
      d["depth_diff"] = depthDiff;
      d["point_diff"] = pointDiff;
      d["normal_diff"] = normalDiff;
      d["baseline"] = {{"depth", hb.depth_m}, {"point", {hb.point.x(), hb.point.y(), hb.point.z()}},
                       {"normal", {hb.normal.x(), hb.normal.y(), hb.normal.z()}}};
      d["candidate"] = {{"depth", hc.depth_m}, {"point", {hc.point.x(), hc.point.y(), hc.point.z()}},
                        {"normal", {hc.normal.x(), hc.normal.y(), hc.normal.z()}}};
      diffs.push_back(d);
    }
  }

  const bool corpusClean = parseErrors == 0 && shapeErrors == 0 && nonFiniteInput == 0;
  const bool countOk = rays == expectedCount;
  const bool baseFoundOk = expectedFound >= 0 && baseFound == expectedFound;
  const bool allIdentical = foundMismatch == 0 && depthMismatch == 0 && pointMismatch == 0 && normalMismatch == 0 &&
                            nonfinite == 0 && normBad == 0;
  const bool pass = allIdentical && countOk && corpusClean && baseFoundOk;

  nlohmann::json out;
  out["baseline_map"] = basePath;
  out["candidate_map"] = candPath;
  out["corpus"] = corpusPath;
  out["rays"] = rays;
  out["expected_rays"] = expectedCount;
  out["rays_ok"] = countOk;
  out["baseline_found"] = baseFound;
  out["candidate_found"] = candFound;
  out["expected_baseline_found"] = expectedFound;
  out["baseline_found_ok"] = baseFoundOk;
  out["found_mismatch"] = foundMismatch;
  out["depth_bit_mismatch"] = depthMismatch;
  out["point_bit_mismatch"] = pointMismatch;
  out["normal_bit_mismatch"] = normalMismatch;
  out["nonfinite"] = nonfinite;
  out["normal_norm_bad"] = normBad;
  out["corpus_parse_errors"] = parseErrors;
  out["corpus_shape_errors"] = shapeErrors;
  out["corpus_nonfinite_input"] = nonFiniteInput;
  out["corpus_errors"] = corpusErrors;
  out["all_bits_identical"] = allIdentical;
  out["pass"] = pass;
  out["first_diffs"] = diffs;

  std::ofstream of(outPath, std::ios::binary | std::ios::trunc);
  if (!of) { std::fprintf(stderr, "cannot write output: %s\n", outPath.c_str()); return 1; }
  of << out.dump(2) << "\n";
  of.close();

  std::printf("rays=%ld (expected %ld) baseline_found=%ld (expected %ld) candidate_found=%ld\n",
              rays, expectedCount, baseFound, expectedFound, candFound);
  std::printf("found_mismatch=%ld depth=%ld point=%ld normal=%ld nonfinite=%ld norm_bad=%ld\n",
              foundMismatch, depthMismatch, pointMismatch, normalMismatch, nonfinite, normBad);
  std::printf("corpus parse=%ld shape=%ld nonfinite=%ld all_bits_identical=%d pass=%d\n",
              parseErrors, shapeErrors, nonFiniteInput, (int)allIdentical, (int)pass);
  return pass ? 0 : 1;
}
