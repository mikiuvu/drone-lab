/**
 * @file terrain_sah_tool_leaf.cpp
 * @brief 离线把 RMTMAP1 v1 紧凑地形的 BVH 换成 3 轴 16 bin SAH，写出同格式新地图与构建摘要。
 *
 * 用法：
 *   terrain_sah_tool_leaf <input.rmtmap> <output.rmtmap> [summary.json]
 *
 * 由正式工具 simulation/research/terrain_sah_tool.cpp 复制，只把构建叶子上限参数化：编译期
 * SAH_LEAF_CAP 决定叶子上限（默认 8），其余 SAH 参数、切分顺序与自检不变。文件头 leaf_limit
 * 仍写正式容量 8，树内实际叶子上限记录在摘要的 build_leaf_cap 与 actual_max_leaf_size。
 * 只搬运数据：每条 (36 B 三角形, 8 B 平行判定阈值) 记录逐字节保留，重排只做记录对置换，
 * 不重算阈值、不改顶点顺序、不改浮点值。节点按前序编号（子节点索引恒大于父节点）。
 * 输入先复用 TerrainMap::loadCompact 做格式与数值/索引范围校验；输出与输入路径必须不同，
 * 已存在的输出或摘要不会被覆盖。写出前自检叶子上限、叶范围、子节点范围、前序编号、父盒包含、
 * 叶子完整覆盖、树连通、置换双射、记录字节保留与深度上限，任一不满足即非零退出且不写输出。
 * 文件哈希由外部工具（Get-FileHash / sha256sum）计算。
 */

#include "companion/terrain.hpp"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using json = nlohmann::json;

constexpr size_t kMaxTriangles = 1000000;
// 构建叶子上限由编译期 SAH_LEAF_CAP 指定；默认 8 与正式工具一致。
#ifndef SAH_LEAF_CAP
#define SAH_LEAF_CAP 8
#endif
constexpr uint32_t kLeafTriangleLimit = SAH_LEAF_CAP;
// 文件头 leaf_limit 写正式容量 8；loader 的叶子容量上限也是 8，构建上限只改变树结构。
constexpr uint32_t kNominalLeafLimit = 8;
// 递归深度达到该值后不再尝试 SAH，改用中位数切分；这只是 SAH 转 median 的阈值，
// 不构成硬深度上限，叶子仍保证 <=8。
constexpr uint32_t kBuildDepthCap = 48;
constexpr int kAxisBins = 16;
// 深度 48 只是 SAH 转 median 的阈值，不是硬上限；射线遍历栈为 64 槽，因此重建结果仍须
// 保证内部节点与叶子深度不超过 62，超出即视为不可用。
constexpr uint32_t kMaxTreeDepth = 62;

// 紧凑格式：头部 40 B + 三角形 36 B/面 + 节点 32 B/个 + 阈值 8 B/面。
struct Header {
  char magic[8];
  uint32_t version, triangles, nodes, leaf_limit, flags, reserved[3];
};
struct Node {
  float low[3];
  float high[3];
  uint32_t first;
  int32_t second;
};
struct Tri {
  float v[9];
};
static_assert(sizeof(Header) == 40, "compact header must be 40 bytes");
static_assert(sizeof(Node) == 32, "compact node must be 32 bytes");
static_assert(sizeof(Tri) == 36, "compact triangle must be 36 bytes");
static_assert(sizeof(float) == 4 && sizeof(double) == 8 && std::numeric_limits<float>::is_iec559 &&
                  std::numeric_limits<double>::is_iec559,
              "compact terrain requires IEEE-754 float32/float64");
#if defined(__BYTE_ORDER__) && defined(__ORDER_LITTLE_ENDIAN__) && (__BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__)
#error "compact terrain file layout requires a little-endian host"
#endif

constexpr char kCompactMagic[8] = {'R', 'M', 'T', 'M', 'A', 'P', '1', '\0'};
constexpr uint32_t kCompactVersion = 1;
constexpr uint32_t kCompactFlagThresholdsFloat64 = 1u;

inline double centroid(const Tri& _triangle, int _axis) {
  return ((double)_triangle.v[0 * 3 + _axis] + (double)_triangle.v[1 * 3 + _axis] +
          (double)_triangle.v[2 * 3 + _axis]) /
         3.0;
}

inline double surfaceArea(const float* _low, const float* _high) {
  const double dx = (double)_high[0] - _low[0], dy = (double)_high[1] - _low[1],
               dz = (double)_high[2] - _low[2];
  return 2.0 * (dx * dy + dy * dz + dz * dx);
}

struct Builder {
  const std::vector<Tri>* tris = nullptr;
  std::vector<uint32_t> order;
  std::vector<Node> nodes;
  uint32_t maxInternalDepth = 0, maxLeafDepth = 0, depthCapHits = 0, sahSplits = 0, medianSplits = 0;

  uint32_t build(uint32_t _begin, uint32_t _end, uint32_t _depth) {
    float lo[3] = {std::numeric_limits<float>::infinity(), std::numeric_limits<float>::infinity(),
                   std::numeric_limits<float>::infinity()};
    float hi[3] = {-std::numeric_limits<float>::infinity(), -std::numeric_limits<float>::infinity(),
                   -std::numeric_limits<float>::infinity()};
    for (uint32_t i = _begin; i < _end; ++i) {
      const Tri& triangle = (*tris)[order[i]];
      for (int k = 0; k < 3; ++k)
        for (int a = 0; a < 3; ++a) {
          lo[a] = std::min(lo[a], triangle.v[k * 3 + a]);
          hi[a] = std::max(hi[a], triangle.v[k * 3 + a]);
        }
    }
    Node node;
    std::memcpy(node.low, lo, sizeof(lo));
    std::memcpy(node.high, hi, sizeof(hi));
    node.first = _begin;
    node.second = (int32_t)(_end - _begin);
    const uint32_t id = (uint32_t)nodes.size();
    nodes.push_back(node);
    if (_end - _begin > kLeafTriangleLimit) {
      uint32_t leftCount = 0;
      bool split = false;
      if (_depth < kBuildDepthCap) {
        split = sahSplit(_begin, _end, leftCount);
        if (split) ++sahSplits;
      } else {
        ++depthCapHits;
      }
      if (!split) {
        medianSplit(_begin, _end, lo, hi, leftCount);
        ++medianSplits;
      }
      if (leftCount == 0 || leftCount >= _end - _begin)
        throw std::runtime_error("builder produced empty subtree");
      if (_depth > maxInternalDepth) maxInternalDepth = _depth;  // 内部节点自身深度，根为 0
      const uint32_t left = build(_begin, _begin + leftCount, _depth + 1);
      const uint32_t right = build(_begin + leftCount, _end, _depth + 1);
      nodes[id].first = left;
      nodes[id].second = -(int32_t)right;
    } else if (_depth > maxLeafDepth) {
      maxLeafDepth = _depth;
    }
    return id;
  }

  // 3 轴 16 bin SAH：按三角形顶点包围盒面积 × 数量最小化选择切分。返回是否存在非空双子树切分。
  bool sahSplit(uint32_t _begin, uint32_t _end, uint32_t& _leftCount) {
    double bestCost = std::numeric_limits<double>::infinity();
    int bestAxis = -1, bestBin = -1;
    for (int axis = 0; axis < 3; ++axis) {
      double cmin = std::numeric_limits<double>::infinity(), cmax = -cmin;
      for (uint32_t i = _begin; i < _end; ++i) {
        const double c = centroid((*tris)[order[i]], axis);
        cmin = std::min(cmin, c);
        cmax = std::max(cmax, c);
      }
      if (!(cmax > cmin)) continue;  // 质心退化：该轴不可分
      const double scale = (double)kAxisBins / (cmax - cmin);
      struct Bin {
        float lo[3], hi[3];
        uint32_t count;
      };
      Bin bins[kAxisBins];
      for (int b = 0; b < kAxisBins; ++b) {
        for (int a = 0; a < 3; ++a) {
          bins[b].lo[a] = std::numeric_limits<float>::infinity();
          bins[b].hi[a] = -std::numeric_limits<float>::infinity();
        }
        bins[b].count = 0;
      }
      for (uint32_t i = _begin; i < _end; ++i) {
        const Tri& triangle = (*tris)[order[i]];
        int b = (int)((centroid(triangle, axis) - cmin) * scale);
        if (b < 0) b = 0;
        if (b > kAxisBins - 1) b = kAxisBins - 1;
        Bin& bin = bins[b];
        for (int k = 0; k < 3; ++k)
          for (int a = 0; a < 3; ++a) {
            bin.lo[a] = std::min(bin.lo[a], triangle.v[k * 3 + a]);
            bin.hi[a] = std::max(bin.hi[a], triangle.v[k * 3 + a]);
          }
        ++bin.count;
      }
      uint32_t leftN[kAxisBins + 1] = {0}, rightN[kAxisBins + 1] = {0};
      float leftLo[kAxisBins + 1][3], leftHi[kAxisBins + 1][3], rightLo[kAxisBins + 1][3],
          rightHi[kAxisBins + 1][3];
      for (int a = 0; a < 3; ++a) {
        leftLo[0][a] = std::numeric_limits<float>::infinity();
        leftHi[0][a] = -leftLo[0][a];
        rightLo[kAxisBins][a] = std::numeric_limits<float>::infinity();
        rightHi[kAxisBins][a] = -rightLo[kAxisBins][a];
      }
      for (int k = 1; k <= kAxisBins; ++k) {
        const Bin& bin = bins[k - 1];
        leftN[k] = leftN[k - 1] + bin.count;
        for (int a = 0; a < 3; ++a) {
          leftLo[k][a] = std::min(leftLo[k - 1][a], bin.lo[a]);
          leftHi[k][a] = std::max(leftHi[k - 1][a], bin.hi[a]);
        }
      }
      for (int k = kAxisBins - 1; k >= 0; --k) {
        const Bin& bin = bins[k];
        rightN[k] = rightN[k + 1] + bin.count;
        for (int a = 0; a < 3; ++a) {
          rightLo[k][a] = std::min(rightLo[k + 1][a], bin.lo[a]);
          rightHi[k][a] = std::max(rightHi[k + 1][a], bin.hi[a]);
        }
      }
      for (int k = 1; k < kAxisBins; ++k) {
        if (leftN[k] == 0 || rightN[k] == 0) continue;
        const double cost = surfaceArea(leftLo[k], leftHi[k]) * leftN[k] +
                            surfaceArea(rightLo[k], rightHi[k]) * rightN[k];
        if (cost < bestCost) {
          bestCost = cost;
          bestAxis = axis;
          bestBin = k;
        }
      }
    }
    if (bestAxis < 0) return false;
    // 稳定划分：保持原 id 相对次序，在固定原始输入下结果确定。
    double cmin = std::numeric_limits<double>::infinity(), cmax = -cmin;
    for (uint32_t i = _begin; i < _end; ++i) {
      const double c = centroid((*tris)[order[i]], bestAxis);
      cmin = std::min(cmin, c);
      cmax = std::max(cmax, c);
    }
    const double scale = (double)kAxisBins / (cmax - cmin);
    auto isLeft = [&](uint32_t _id) {
      int b = (int)((centroid((*tris)[_id], bestAxis) - cmin) * scale);
      if (b < 0) b = 0;
      if (b > kAxisBins - 1) b = kAxisBins - 1;
      return b < bestBin;
    };
    const auto mid = std::stable_partition(order.begin() + _begin, order.begin() + _end, isLeft);
    _leftCount = (uint32_t)(mid - (order.begin() + _begin));
    return _leftCount > 0 && _leftCount < _end - _begin;
  }

  // 质心退化或 SAH 不可分时的稳定中位数回退：按最长包围盒轴排序，等值以原 id 决序。
  void medianSplit(uint32_t _begin, uint32_t _end, const float* _lo, const float* _hi, uint32_t& _leftCount) {
    int axis = 0;
    const double dx = (double)_hi[0] - _lo[0], dy = (double)_hi[1] - _lo[1], dz = (double)_hi[2] - _lo[2];
    if (dy >= dx && dy >= dz)
      axis = 1;
    else if (dz >= dx && dz >= dy)
      axis = 2;
    std::stable_sort(order.begin() + _begin, order.begin() + _end, [&](uint32_t _a, uint32_t _b) {
      const double ca = centroid((*tris)[_a], axis), cb = centroid((*tris)[_b], axis);
      if (ca < cb) return true;
      if (cb < ca) return false;
      return _a < _b;  // 原 id 决序，保证确定性
    });
    _leftCount = (_end - _begin) / 2;
  }
};

void printUsage(std::ostream& _stream) {
  _stream << "usage: terrain_sah_tool_leaf <input.rmtmap> <output.rmtmap> [summary.json]\n"
             "\n"
             "用 3 轴 16 bin SAH 重建 RMTMAP1 v1 紧凑地形的 BVH，写出同格式新地图。\n"
             "三角形与每面阈值记录逐字节搬运，只改变它们在文件中的顺序。\n"
             "构建叶子上限由编译期 SAH_LEAF_CAP 指定，文件头 leaf_limit 仍写正式容量 8。\n"
             "输入先按紧凑格式校验；写出前自检树结构与记录保留，失败时非零退出且不写输出。\n"
             "\n"
             "  --help, -h   显示本说明\n";
}

std::filesystem::path canonicalPath(const std::string& _path) {
  std::error_code error;
  const auto canonical = std::filesystem::weakly_canonical(_path, error);
  return error ? std::filesystem::path(_path) : canonical;
}

void checkPaths(const std::string& _inputPath, const std::string& _outputPath, const std::string& _summaryPath) {
  const auto canonicalInput = canonicalPath(_inputPath);
  if (canonicalPath(_outputPath) == canonicalInput)
    throw std::runtime_error("output path equals input path: " + _outputPath);
  std::error_code error;
  if (std::filesystem::exists(_outputPath, error))
    throw std::runtime_error("output already exists: " + _outputPath);
  if (_summaryPath.empty()) return;
  const auto canonicalSummary = canonicalPath(_summaryPath);
  if (canonicalSummary == canonicalInput || canonicalSummary == canonicalPath(_outputPath))
    throw std::runtime_error("summary path collides with input or output: " + _summaryPath);
  if (std::filesystem::exists(_summaryPath, error))
    throw std::runtime_error("summary already exists: " + _summaryPath);
}

void readInput(const std::string& _path, Header& _header, std::vector<Tri>& _triangles,
               std::vector<double>& _thresholds) {
  std::ifstream file(_path, std::ios::binary);
  if (!file) throw std::runtime_error("cannot read input map: " + _path);
  if (!file.read(reinterpret_cast<char*>(&_header), sizeof(Header)))
    throw std::runtime_error("input header unreadable: " + _path);
  const size_t triangles = _header.triangles, nodes = _header.nodes;
  _triangles.resize(triangles);
  if (!file.read(reinterpret_cast<char*>(_triangles.data()),
                 static_cast<std::streamsize>(triangles * sizeof(Tri))))
    throw std::runtime_error("input triangles unreadable: " + _path);
  file.seekg(static_cast<std::streamoff>(sizeof(Header) + triangles * sizeof(Tri) + nodes * sizeof(Node)));
  _thresholds.resize(triangles);
  if (!file.read(reinterpret_cast<char*>(_thresholds.data()),
                 static_cast<std::streamsize>(triangles * sizeof(double))))
    throw std::runtime_error("input thresholds unreadable: " + _path);
}

void writeOutput(const std::string& _path, const Header& _header, const std::vector<Tri>& _triangles,
                 const std::vector<Node>& _nodes, const std::vector<double>& _thresholds) {
  std::ofstream file(_path, std::ios::binary | std::ios::trunc);
  if (!file) throw std::runtime_error("cannot write output map: " + _path);
  file.write(reinterpret_cast<const char*>(&_header), sizeof(_header));
  file.write(reinterpret_cast<const char*>(_triangles.data()),
             static_cast<std::streamsize>(_triangles.size() * sizeof(Tri)));
  file.write(reinterpret_cast<const char*>(_nodes.data()),
             static_cast<std::streamsize>(_nodes.size() * sizeof(Node)));
  file.write(reinterpret_cast<const char*>(_thresholds.data()),
             static_cast<std::streamsize>(_thresholds.size() * sizeof(double)));
  file.close();
  if (!file.good()) throw std::runtime_error("output write failed: " + _path);
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const std::vector<std::string> args(argv + 1, argv + argc);
    if (!args.empty() && (args[0] == "--help" || args[0] == "-h")) {
      printUsage(std::cout);
      return 0;
    }
    if (args.size() < 2 || args.size() > 3) {
      printUsage(std::cerr);
      return 2;
    }
    const std::string inputPath = args[0], outputPath = args[1];
    const std::string summaryPath = args.size() == 3 ? args[2] : std::string();
    checkPaths(inputPath, outputPath, summaryPath);

    // 复用既有 loader 做输入校验：格式（magic、版本、flags、计数、长度）与数值/索引范围
    // （顶点有限且有界、阈值非负、节点包围盒有效、子节点索引、叶范围）。该 loader 不检查
    // 包围盒覆盖或树连通，也不重建索引。
    {
      const auto validated = companion::TerrainMap::loadCompact(inputPath);
      (void)validated;
    }

    Header header{};
    std::vector<Tri> triangles;
    std::vector<double> thresholds;
    readInput(inputPath, header, triangles, thresholds);
    const size_t triangleCount = triangles.size();
    if (triangleCount > kMaxTriangles) throw std::runtime_error("input triangle count out of range");

    Builder builder;
    builder.tris = &triangles;
    builder.order.resize(triangleCount);
    std::iota(builder.order.begin(), builder.order.end(), 0u);
    builder.nodes.reserve(2 * triangleCount - 1);
    const uint32_t root = builder.build(0, static_cast<uint32_t>(triangleCount), 0);
    if (root != 0) throw std::runtime_error("builder root node id is not 0");

    // 输出三角形与阈值按最终前序 order 取出，记录逐字节保留。
    std::vector<Tri> outTriangles(triangleCount);
    std::vector<double> outThresholds(triangleCount);
    for (size_t i = 0; i < triangleCount; ++i) {
      outTriangles[i] = triangles[builder.order[i]];
      outThresholds[i] = thresholds[builder.order[i]];
    }

    // 置换与逐记录字节核对：顺序可以变，每条记录必须来自唯一一个原 id 且字节不变。
    std::vector<char> seen(triangleCount, 0);
    size_t recordMismatches = 0;
    bool bijection = true;
    for (size_t i = 0; i < triangleCount; ++i) {
      const uint32_t source = builder.order[i];
      if (source >= triangleCount || seen[source]) {
        bijection = false;
        break;
      }
      seen[source] = 1;
      if (std::memcmp(&outTriangles[i], &triangles[source], sizeof(Tri)) != 0) ++recordMismatches;
      if (std::memcmp(&outThresholds[i], &thresholds[source], sizeof(double)) != 0) ++recordMismatches;
    }
    if (bijection)
      for (size_t i = 0; i < triangleCount; ++i)
        if (!seen[i]) {
          bijection = false;
          break;
        }

    // 写出前自检新树：叶子上限、叶范围、子节点范围、前序编号、父盒包含、叶子完整覆盖与
    // 树连通，以及深度资源上限。任一不满足都以非零退出，不留下声称成功的地图。
    size_t leaves = 0, internal = 0, maxLeafSize = 0;
    std::vector<char> covered(triangleCount, 0);
    for (size_t index = 0; index < builder.nodes.size(); ++index) {
      const Node& node = builder.nodes[index];
      if (node.second > 0) {
        ++leaves;
        const size_t size = static_cast<size_t>(node.second);
        maxLeafSize = std::max(maxLeafSize, size);
        if (size > kLeafTriangleLimit) throw std::runtime_error("built leaf exceeds triangle limit");
        if (static_cast<size_t>(node.first) + size > triangleCount)
          throw std::runtime_error("built leaf range out of bounds");
        for (size_t i = static_cast<size_t>(node.first); i < static_cast<size_t>(node.first) + size; ++i) {
          if (covered[i]) throw std::runtime_error("built leaves overlap");
          covered[i] = 1;
        }
        continue;
      }
      ++internal;
      if (node.second == 0 || node.second == std::numeric_limits<int32_t>::min())
        throw std::runtime_error("built node has no children");
      const uint32_t left = node.first;
      const uint32_t right = static_cast<uint32_t>(-static_cast<int64_t>(node.second));
      if (left <= index || right <= index || left >= builder.nodes.size() || right >= builder.nodes.size())
        throw std::runtime_error("built child index invalid");
      // 子盒是同一批 float32 顶点子集的极值，必然逐位落在父盒内，比较不需要容差。
      for (const uint32_t child : {left, right}) {
        const Node& box = builder.nodes[child];
        for (int axis = 0; axis < 3; ++axis)
          if (box.low[axis] < node.low[axis] || box.high[axis] > node.high[axis])
            throw std::runtime_error("built child box exceeds parent box");
      }
    }
    for (size_t i = 0; i < triangleCount; ++i)
      if (!covered[i]) throw std::runtime_error("built leaves do not cover every triangle");
    {
      // 前序编号只保证子节点索引大于父节点；这里显式从根遍历，确认无重复、无遗漏、可达。
      std::vector<char> reached(builder.nodes.size(), 0);
      std::vector<uint32_t> stack{root};
      size_t visited = 0;
      while (!stack.empty()) {
        const uint32_t index = stack.back();
        stack.pop_back();
        if (reached[index]) throw std::runtime_error("built tree visits a node twice");
        reached[index] = 1;
        ++visited;
        const Node& node = builder.nodes[index];
        if (node.second > 0) continue;
        stack.push_back(node.first);
        stack.push_back(static_cast<uint32_t>(-static_cast<int64_t>(node.second)));
      }
      if (visited != builder.nodes.size()) throw std::runtime_error("built tree is not connected");
    }
    if (!bijection) throw std::runtime_error("built triangle permutation is not a bijection");
    if (recordMismatches != 0) throw std::runtime_error("built records are not byte preserved");
    if (builder.maxLeafDepth > kMaxTreeDepth || builder.maxInternalDepth > kMaxTreeDepth)
      throw std::runtime_error("built tree exceeds depth limit");

    Header outHeader{};
    std::memcpy(outHeader.magic, kCompactMagic, sizeof(kCompactMagic));
    outHeader.version = kCompactVersion;
    outHeader.triangles = static_cast<uint32_t>(triangleCount);
    outHeader.nodes = static_cast<uint32_t>(builder.nodes.size());
    outHeader.leaf_limit = kNominalLeafLimit;
    outHeader.flags = kCompactFlagThresholdsFloat64;
    writeOutput(outputPath, outHeader, outTriangles, builder.nodes, outThresholds);

    const size_t outputBytes = sizeof(Header) + triangleCount * sizeof(Tri) +
                               builder.nodes.size() * sizeof(Node) + triangleCount * sizeof(double);

    if (!summaryPath.empty()) {
      json summary;
      summary["input_map"] = json{{"path", inputPath}, {"triangles", header.triangles}, {"nodes", header.nodes},
                                  {"leaf_limit", header.leaf_limit}, {"flags", header.flags},
                                  {"version", header.version}};
      summary["output_map"] = json{{"path", outputPath}, {"bytes", outputBytes}, {"triangles", triangleCount},
                                   {"nodes", builder.nodes.size()}, {"leaves", leaves},
                                   {"leaf_limit", outHeader.leaf_limit}, {"build_leaf_cap", kLeafTriangleLimit},
                                   {"nominal_leaf_limit", kNominalLeafLimit}, {"actual_max_leaf_size", maxLeafSize},
                                   {"flags", outHeader.flags}, {"version", outHeader.version}};
      summary["tree"] = json{{"internal_nodes", internal}, {"leaves", leaves},
                             {"max_internal_depth", builder.maxInternalDepth},
                             {"max_leaf_depth", builder.maxLeafDepth}, {"max_leaf_size", maxLeafSize},
                             {"depth_cap", kBuildDepthCap}, {"depth_cap_hits", builder.depthCapHits},
                             {"sah_splits", builder.sahSplits}, {"median_splits", builder.medianSplits}};
      summary["structure"] = json{{"connected", true}, {"coverage_complete", true}, {"parent_bounds_ok", true}};
      summary["permutation"] = json{{"count", triangleCount}, {"bijection", bijection},
                                    {"record_mismatches", recordMismatches}};
      std::ofstream file(summaryPath, std::ios::trunc);
      if (!file) throw std::runtime_error("cannot write summary: " + summaryPath);
      file << summary.dump(2) << '\n';
      file.close();
      if (!file.good()) throw std::runtime_error("summary write failed: " + summaryPath);
    }

    std::cout << "input  triangles=" << header.triangles << " nodes=" << header.nodes << "\n";
    std::cout << "output triangles=" << triangleCount << " nodes=" << builder.nodes.size()
              << " leaves=" << leaves << " build_leaf_cap=" << kLeafTriangleLimit
              << " header_leaf_limit=" << outHeader.leaf_limit
              << " max_internal_depth=" << builder.maxInternalDepth
              << " max_leaf_depth=" << builder.maxLeafDepth << " max_leaf_size=" << maxLeafSize << "\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "error: " << error.what() << "\n";
    return 1;
  }
}
