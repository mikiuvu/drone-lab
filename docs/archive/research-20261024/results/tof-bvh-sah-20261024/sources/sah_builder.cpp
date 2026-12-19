/**
 * @file sah_builder.cpp
 * @brief 读取 RMTMAP1 v1 紧凑地形，按 3 轴 16 bin SAH 重建 BVH，写出同格式新地图与构建摘要。
 *
 * 只搬运数据：三角形 36 B 顶点位模式与每面 8 B 平行判定阈值逐字节保留，
 * 重排只按记录对 (三角形, 阈值) 置换，不重算阈值、不改顶点顺序、不改浮点值。
 * 叶子上限沿用 8，节点输出为前序编号（子节点索引恒大于父节点），双子树非空。
 */
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

constexpr size_t kMaxTriangles = 1000000;
constexpr uint32_t kLeafTriangleLimit = 8;
// 递归深度达到该值后不再尝试 SAH，改用中位数切分；这只是 SAH 转 median 的阈值，
// 不构成硬深度上限（叶子仍保证 <=8）。最终深度是否安全由 allOk 的 <=62 检查判定。
constexpr uint32_t kBuildDepthCap = 48;
constexpr int kAxisBins = 16;

// 紧凑格式：头部 40 B + 三角形 36 B/面 + 节点 32 B/个 + 阈值 8 B/面。
struct Header {
  char magic[8];
  uint32_t version, triangles, nodes, leaf_limit, flags, reserved[3];
};
struct Node { float low[3]; float high[3]; uint32_t first; int32_t second; };
struct Tri { float v[9]; };
static_assert(sizeof(Header) == 40, "compact header must be 40 bytes");
static_assert(sizeof(Node) == 32, "compact node must be 32 bytes");
static_assert(sizeof(Tri) == 36, "compact triangle must be 36 bytes");

constexpr char kCompactMagic[8] = {'R', 'M', 'T', 'M', 'A', 'P', '1', '\0'};
constexpr uint32_t kCompactVersion = 1;
constexpr uint32_t kCompactFlagThresholdsFloat64 = 1u;

// 自包含 SHA-256：对输入地图与输出地图按原始字节计算，供摘要与外部 sha256sum 交叉核对。
struct Sha256 {
  uint32_t h[8];
  uint64_t len = 0;
  uint8_t buf[64];
  size_t bufLen = 0;
  Sha256() {
    static const uint32_t init[8] = {0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
                                     0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u};
    for (int i = 0; i < 8; ++i) h[i] = init[i];
  }
  static uint32_t rotr(uint32_t x, int n) { return (x >> n) | (x << (32 - n)); }
  void block(const uint8_t* p) {
    static const uint32_t K[64] = {
        0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
        0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
        0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
        0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
        0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
        0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
        0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
        0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u};
    uint32_t w[64];
    for (int i = 0; i < 16; ++i)
      w[i] = (uint32_t)p[i * 4] << 24 | (uint32_t)p[i * 4 + 1] << 16 | (uint32_t)p[i * 4 + 2] << 8 | (uint32_t)p[i * 4 + 3];
    for (int i = 16; i < 64; ++i) {
      uint32_t s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
      uint32_t s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
      w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }
    uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f = h[5], g = h[6], hh = h[7];
    for (int i = 0; i < 64; ++i) {
      uint32_t S1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
      uint32_t ch = (e & f) ^ ((~e) & g);
      uint32_t t1 = hh + S1 + ch + K[i] + w[i];
      uint32_t S0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
      uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
      uint32_t t2 = S0 + maj;
      hh = g; g = f; f = e; e = d + t1; d = c; c = b; b = a; a = t1 + t2;
    }
    h[0] += a; h[1] += b; h[2] += c; h[3] += d; h[4] += e; h[5] += f; h[6] += g; h[7] += hh;
  }
  void update(const uint8_t* p, size_t n) {
    len += n;
    while (n) {
      size_t take = std::min(n, (size_t)64 - bufLen);
      std::memcpy(buf + bufLen, p, take);
      bufLen += take; p += take; n -= take;
      if (bufLen == 64) { block(buf); bufLen = 0; }
    }
  }
  std::string hex() {
    uint64_t bits = len * 8;
    uint8_t pad = 0x80; update(&pad, 1);
    uint8_t zero = 0;
    while (bufLen != 56) update(&zero, 1);
    uint8_t lb[8];
    for (int i = 0; i < 8; ++i) lb[i] = (uint8_t)(bits >> (56 - 8 * i));
    update(lb, 8);
    char out[65];
    for (int i = 0; i < 8; ++i) std::snprintf(out + i * 8, 9, "%08x", h[i]);
    return std::string(out, 64);
  }
};

std::string sha256OfFile(const std::string& path, bool* ok) {
  std::ifstream in(path, std::ios::binary);
  if (!in) { if (ok) *ok = false; return std::string(); }
  Sha256 sha;
  std::vector<char> buf(1 << 16);
  while (in) {
    in.read(buf.data(), (std::streamsize)buf.size());
    std::streamsize got = in.gcount();
    if (got > 0) sha.update(reinterpret_cast<const uint8_t*>(buf.data()), (size_t)got);
  }
  if (ok) *ok = true;
  return sha.hex();
}

bool readAll(const std::string& path, std::vector<char>& out) {
  std::ifstream in(path, std::ios::binary | std::ios::ate);
  if (!in) return false;
  const auto bytes = in.tellg();
  if (bytes < 0) return false;
  out.resize((size_t)bytes);
  in.seekg(0);
  if (bytes > 0 && !in.read(out.data(), bytes)) return false;
  return true;
}

inline double centroid(const Tri& t, int axis) {
  return ((double)t.v[0 * 3 + axis] + (double)t.v[1 * 3 + axis] + (double)t.v[2 * 3 + axis]) / 3.0;
}
inline double surfaceArea(const float* lo, const float* hi) {
  double dx = (double)hi[0] - lo[0], dy = (double)hi[1] - lo[1], dz = (double)hi[2] - lo[2];
  return 2.0 * (dx * dy + dy * dz + dz * dx);
}

struct Builder {
  const std::vector<Tri>* tris = nullptr;
  std::vector<uint32_t> order;
  std::vector<Node> nodes;
  uint32_t maxInternalDepth = 0, maxLeafDepth = 0;
  uint32_t depthCapHits = 0;

  uint32_t build(uint32_t begin, uint32_t end, uint32_t depth) {
    float lo[3] = {std::numeric_limits<float>::infinity(), std::numeric_limits<float>::infinity(),
                   std::numeric_limits<float>::infinity()};
    float hi[3] = {-std::numeric_limits<float>::infinity(), -std::numeric_limits<float>::infinity(),
                   -std::numeric_limits<float>::infinity()};
    for (uint32_t i = begin; i < end; ++i) {
      const Tri& t = (*tris)[order[i]];
      for (int k = 0; k < 3; ++k)
        for (int a = 0; a < 3; ++a) {
          lo[a] = std::min(lo[a], t.v[k * 3 + a]);
          hi[a] = std::max(hi[a], t.v[k * 3 + a]);
        }
    }
    Node node;
    std::memcpy(node.low, lo, sizeof(lo));
    std::memcpy(node.high, hi, sizeof(hi));
    node.first = begin;
    node.second = (int32_t)(end - begin);
    const uint32_t id = (uint32_t)nodes.size();
    nodes.push_back(node);
    if (end - begin > kLeafTriangleLimit) {
      uint32_t leftCount = 0;
      bool split = false;
      if (depth < kBuildDepthCap) split = sahSplit(begin, end, leftCount);
      else ++depthCapHits;
      if (!split) medianSplit(begin, end, lo, hi, leftCount);
      if (leftCount == 0 || leftCount >= end - begin)
        throw std::runtime_error("builder produced empty subtree");
      if (depth > maxInternalDepth) maxInternalDepth = depth;  // 内部节点自身深度，根为 0
      const uint32_t left = build(begin, begin + leftCount, depth + 1);
      const uint32_t right = build(begin + leftCount, end, depth + 1);
      nodes[id].first = left;
      nodes[id].second = -(int32_t)right;
    } else {
      if (depth > maxLeafDepth) maxLeafDepth = depth;
    }
    return id;
  }

  // 3 轴 16 bin SAH：按三角形顶点包围盒面积 × 数量最小化选择切分。返回是否存在非空双子树切分。
  bool sahSplit(uint32_t begin, uint32_t end, uint32_t& leftCount) {
    double bestCost = std::numeric_limits<double>::infinity();
    int bestAxis = -1, bestBin = -1;
    for (int axis = 0; axis < 3; ++axis) {
      double cmin = std::numeric_limits<double>::infinity(), cmax = -cmin;
      for (uint32_t i = begin; i < end; ++i) {
        const double c = centroid((*tris)[order[i]], axis);
        cmin = std::min(cmin, c); cmax = std::max(cmax, c);
      }
      if (!(cmax > cmin)) continue;  // 质心退化：该轴不可分
      const double scale = (double)kAxisBins / (cmax - cmin);
      struct Bin { float lo[3], hi[3]; uint32_t count; };
      Bin bins[kAxisBins];
      for (int b = 0; b < kAxisBins; ++b) {
        for (int a = 0; a < 3; ++a) { bins[b].lo[a] = std::numeric_limits<float>::infinity();
                                      bins[b].hi[a] = -std::numeric_limits<float>::infinity(); }
        bins[b].count = 0;
      }
      for (uint32_t i = begin; i < end; ++i) {
        const Tri& t = (*tris)[order[i]];
        int b = (int)((centroid(t, axis) - cmin) * scale);
        if (b < 0) b = 0; if (b > kAxisBins - 1) b = kAxisBins - 1;
        Bin& bin = bins[b];
        for (int k = 0; k < 3; ++k)
          for (int a = 0; a < 3; ++a) {
            bin.lo[a] = std::min(bin.lo[a], t.v[k * 3 + a]);
            bin.hi[a] = std::max(bin.hi[a], t.v[k * 3 + a]);
          }
        ++bin.count;
      }
      uint32_t leftN[kAxisBins + 1] = {0}, rightN[kAxisBins + 1] = {0};
      float leftLo[kAxisBins + 1][3], leftHi[kAxisBins + 1][3], rightLo[kAxisBins + 1][3], rightHi[kAxisBins + 1][3];
      for (int a = 0; a < 3; ++a) {
        leftLo[0][a] = std::numeric_limits<float>::infinity(); leftHi[0][a] = -leftLo[0][a];
        rightLo[kAxisBins][a] = std::numeric_limits<float>::infinity(); rightHi[kAxisBins][a] = -rightLo[kAxisBins][a];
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
        if (cost < bestCost) { bestCost = cost; bestAxis = axis; bestBin = k; }
      }
    }
    if (bestAxis < 0) return false;
    // 稳定划分：保持原 id 相对次序，在固定原始输入下结果确定。
    double cmin = std::numeric_limits<double>::infinity(), cmax = -cmin;
    for (uint32_t i = begin; i < end; ++i) {
      const double c = centroid((*tris)[order[i]], bestAxis);
      cmin = std::min(cmin, c); cmax = std::max(cmax, c);
    }
    const double scale = (double)kAxisBins / (cmax - cmin);
    auto isLeft = [&](uint32_t id) {
      int b = (int)((centroid((*tris)[id], bestAxis) - cmin) * scale);
      if (b < 0) b = 0; if (b > kAxisBins - 1) b = kAxisBins - 1;
      return b < bestBin;
    };
    auto mid = std::stable_partition(order.begin() + begin, order.begin() + end, isLeft);
    leftCount = (uint32_t)(mid - (order.begin() + begin));
    return leftCount > 0 && leftCount < end - begin;
  }

  // 质心退化或 SAH 不可分时的稳定中位数回退：按最长包围盒轴排序，等值以原 id 决序。
  void medianSplit(uint32_t begin, uint32_t end, const float* lo, const float* hi, uint32_t& leftCount) {
    int axis = 0;
    const double dx = (double)hi[0] - lo[0], dy = (double)hi[1] - lo[1], dz = (double)hi[2] - lo[2];
    if (dy >= dx && dy >= dz) axis = 1; else if (dz >= dx && dz >= dy) axis = 2;
    std::stable_sort(order.begin() + begin, order.begin() + end, [&](uint32_t a, uint32_t b) {
      const double ca = centroid((*tris)[a], axis), cb = centroid((*tris)[b], axis);
      if (ca < cb) return true;
      if (cb < ca) return false;
      return a < b;  // 原 id 决序，保证确定性
    });
    leftCount = (end - begin) / 2;
  }
};

}  // namespace

int main(int argc, char** argv) {
  if (argc < 4) {
    std::fprintf(stderr, "usage: sah_builder <input.rmtmap> <output.rmtmap> <summary.json>\n");
    return 2;
  }
  const std::string inPath = argv[1], outPath = argv[2], sumPath = argv[3];
  std::vector<char> raw;
  if (!readAll(inPath, raw)) { std::fprintf(stderr, "cannot read input map: %s\n", inPath.c_str()); return 1; }
  if (raw.size() < sizeof(Header)) { std::fprintf(stderr, "input shorter than header\n"); return 1; }
  Header header;
  std::memcpy(&header, raw.data(), sizeof(Header));
  if (std::memcmp(header.magic, kCompactMagic, sizeof(kCompactMagic)) != 0 || header.version != kCompactVersion) {
    std::fprintf(stderr, "input magic or version mismatch\n"); return 1;
  }
  if (header.flags != kCompactFlagThresholdsFloat64) { std::fprintf(stderr, "input flags unsupported\n"); return 1; }
  if (header.triangles == 0 || header.triangles > kMaxTriangles || header.nodes == 0 ||
      header.leaf_limit == 0 || header.leaf_limit > kLeafTriangleLimit) {
    std::fprintf(stderr, "input counts out of range\n"); return 1;
  }
  if ((uint64_t)header.nodes > 2ull * header.triangles - 1) { std::fprintf(stderr, "input node count exceeds bound\n"); return 1; }
  const size_t expected = sizeof(Header) + (size_t)header.triangles * sizeof(Tri) +
                          (size_t)header.nodes * sizeof(Node) + (size_t)header.triangles * sizeof(double);
  if (raw.size() != expected) { std::fprintf(stderr, "input size mismatch: got %zu expected %zu\n", raw.size(), expected); return 1; }
  const size_t n = header.triangles, m = header.nodes;
  const char* triBase = raw.data() + sizeof(Header);
  const char* nodeBase = triBase + n * sizeof(Tri);
  const char* thrBase = nodeBase + m * sizeof(Node);
  std::vector<Tri> tris(n);
  std::memcpy(tris.data(), triBase, n * sizeof(Tri));
  std::vector<double> thr(n);
  std::memcpy(thr.data(), thrBase, n * sizeof(double));
  std::vector<Node> inNodes(m);
  std::memcpy(inNodes.data(), nodeBase, m * sizeof(Node));

  // 完整几何与结构校验，损坏输入不得进入重建。
  for (size_t i = 0; i < n; ++i) {
    for (int k = 0; k < 9; ++k) {
      const float x = tris[i].v[k];
      if (!std::isfinite(x) || std::fabs((double)x) > 100000.0) { std::fprintf(stderr, "input vertex invalid\n"); return 1; }
    }
  }
  for (size_t i = 0; i < n; ++i) if (!std::isfinite(thr[i]) || thr[i] < 0.0) { std::fprintf(stderr, "input threshold invalid\n"); return 1; }
  for (size_t i = 0; i < m; ++i) {
    const Node& nd = inNodes[i];
    for (int a = 0; a < 3; ++a) {
      if (!std::isfinite(nd.low[a]) || !std::isfinite(nd.high[a]) || nd.low[a] > nd.high[a]) { std::fprintf(stderr, "input node box invalid\n"); return 1; }
    }
    if (nd.second > 0) {
      if (nd.second > (int32_t)kLeafTriangleLimit || (size_t)nd.first + (size_t)nd.second > n) { std::fprintf(stderr, "input leaf range invalid\n"); return 1; }
      continue;
    }
    if (nd.second == 0 || nd.second == std::numeric_limits<int32_t>::min()) { std::fprintf(stderr, "input child index invalid\n"); return 1; }
    const uint32_t left = nd.first, right = (uint32_t)(-(int64_t)nd.second);
    if (left <= i || right <= i || left >= m || right >= m) { std::fprintf(stderr, "input child index invalid\n"); return 1; }
  }

  bool inOk = false;
  const std::string inSha = sha256OfFile(inPath, &inOk);
  if (!inOk) { std::fprintf(stderr, "cannot hash input\n"); return 1; }

  Builder builder;
  builder.tris = &tris;
  builder.order.resize(n);
  std::iota(builder.order.begin(), builder.order.end(), 0u);
  builder.nodes.reserve(2 * n - 1);
  const uint32_t root = builder.build(0, (uint32_t)n, 0);
  if (root != 0) { std::fprintf(stderr, "root id not 0\n"); return 1; }

  // 输出三角形与阈值按最终前序 order 写出，位模式逐字节保留。
  std::vector<Tri> outTris(n);
  std::vector<double> outThr(n);
  for (size_t i = 0; i < n; ++i) { outTris[i] = tris[builder.order[i]]; outThr[i] = thr[builder.order[i]]; }
  Header outHeader{};
  std::memcpy(outHeader.magic, kCompactMagic, sizeof(kCompactMagic));
  outHeader.version = kCompactVersion;
  outHeader.triangles = (uint32_t)n;
  outHeader.nodes = (uint32_t)builder.nodes.size();
  outHeader.leaf_limit = kLeafTriangleLimit;
  outHeader.flags = kCompactFlagThresholdsFloat64;

  std::ofstream out(outPath, std::ios::binary | std::ios::trunc);
  if (!out) { std::fprintf(stderr, "cannot write output map: %s\n", outPath.c_str()); return 1; }
  out.write(reinterpret_cast<const char*>(&outHeader), sizeof(outHeader));
  out.write(reinterpret_cast<const char*>(outTris.data()), (std::streamsize)(n * sizeof(Tri)));
  out.write(reinterpret_cast<const char*>(builder.nodes.data()), (std::streamsize)(builder.nodes.size() * sizeof(Node)));
  out.write(reinterpret_cast<const char*>(outThr.data()), (std::streamsize)(n * sizeof(double)));
  out.close();
  if (!out.good()) { std::fprintf(stderr, "output write failed\n"); return 1; }
  const size_t outBytes = sizeof(Header) + n * sizeof(Tri) + builder.nodes.size() * sizeof(Node) + n * sizeof(double);
  bool outOk = false;
  const std::string outSha = sha256OfFile(outPath, &outOk);
  if (!outOk) { std::fprintf(stderr, "cannot hash output\n"); return 1; }

  // 置换双射校验。
  std::vector<uint32_t> sortedOrder(builder.order);
  std::sort(sortedOrder.begin(), sortedOrder.end());
  bool bijection = (sortedOrder.size() == n);
  for (size_t i = 0; i < n && bijection; ++i) if (sortedOrder[i] != (uint32_t)i) bijection = false;

  // 逐 original id 字节校验：输出第 i 条 44 B 记录必须等于输入第 order[i] 条。
  size_t byteMapMismatch = 0;
  for (size_t i = 0; i < n; ++i) {
    const uint32_t src = builder.order[i];
    if (std::memcmp(&outTris[i], &tris[src], sizeof(Tri)) != 0) ++byteMapMismatch;
    if (std::memcmp(&outThr[i], &thr[src], sizeof(double)) != 0) ++byteMapMismatch;
  }
  // 44 B 记录多重集相等（与逐 id 校验互为独立核对）。
  std::vector<std::string> a, b;
  a.reserve(n); b.reserve(n);
  for (size_t i = 0; i < n; ++i) {
    std::string ra((const char*)&tris[i], sizeof(Tri)); ra.append((const char*)&thr[i], sizeof(double));
    std::string rb((const char*)&outTris[i], sizeof(Tri)); rb.append((const char*)&outThr[i], sizeof(double));
    a.push_back(std::move(ra)); b.push_back(std::move(rb));
  }
  std::sort(a.begin(), a.end());
  std::sort(b.begin(), b.end());
  const bool multisetEqual = (a == b);

  // 结构与叶子大小自检。
  size_t leaves = 0, internal = 0, maxLeafSize = 0, leafOverLimit = 0, preorderBad = 0, emptyChild = 0;
  size_t leafRangeBad = 0, childRangeBad = 0;
  for (size_t i = 0; i < builder.nodes.size(); ++i) {
    const Node& nd = builder.nodes[i];
    if (nd.second > 0) {
      ++leaves;
      const size_t sz = (size_t)nd.second;
      maxLeafSize = std::max(maxLeafSize, sz);
      if (sz > kLeafTriangleLimit) ++leafOverLimit;
      if ((size_t)nd.first + sz > n) ++leafRangeBad;
      continue;
    }
    ++internal;
    const uint32_t left = nd.first, right = (uint32_t)(-(int64_t)nd.second);
    if (left <= i || right <= i) ++preorderBad;
    if (left == right) ++emptyChild;
    if (left >= builder.nodes.size() || right >= builder.nodes.size()) ++childRangeBad;
  }

  std::FILE* sf = std::fopen(sumPath.c_str(), "w");
  if (!sf) { std::fprintf(stderr, "cannot write summary: %s\n", sumPath.c_str()); return 1; }
  std::fprintf(sf, "{\n");
  std::fprintf(sf, "  \"input_map\": {\"path\": \"%s\", \"sha256\": \"%s\", \"bytes\": %zu, \"triangles\": %u, \"nodes\": %u, \"leaves\": %zu, \"leaf_limit\": %u, \"flags\": %u, \"version\": %u},\n",
               inPath.c_str(), inSha.c_str(), raw.size(), header.triangles, header.nodes, (size_t)(header.nodes + 1) / 2, header.leaf_limit, header.flags, header.version);
  std::fprintf(sf, "  \"output_map\": {\"path\": \"%s\", \"sha256\": \"%s\", \"bytes\": %zu, \"triangles\": %zu, \"nodes\": %zu, \"leaves\": %zu, \"leaf_limit\": %u, \"flags\": %u, \"version\": %u},\n",
               outPath.c_str(), outSha.c_str(), outBytes, n, builder.nodes.size(), leaves, outHeader.leaf_limit, outHeader.flags, outHeader.version);
  std::fprintf(sf, "  \"tree\": {\"internal_nodes\": %zu, \"leaves\": %zu, \"max_internal_depth\": %u, \"max_leaf_depth\": %u, \"depth_cap\": %u, \"depth_cap_hits\": %u, \"max_leaf_size\": %zu},\n",
               internal, leaves, builder.maxInternalDepth, builder.maxLeafDepth, kBuildDepthCap, builder.depthCapHits, maxLeafSize);
  std::fprintf(sf, "  \"checks\": {\"permutation_bijection\": %s, \"per_id_byte_mismatch\": %zu, \"multiset_44b_equal\": %s, \"leaf_over_limit\": %zu, \"leaf_range_bad\": %zu, \"preorder_children_gt_parent_bad\": %zu, \"child_range_bad\": %zu, \"empty_child\": %zu},\n",
               bijection ? "true" : "false", byteMapMismatch, multisetEqual ? "true" : "false", leafOverLimit, leafRangeBad, preorderBad, childRangeBad, emptyChild);
  const bool allOk = bijection && byteMapMismatch == 0 && multisetEqual && leafOverLimit == 0 && leafRangeBad == 0 &&
                     preorderBad == 0 && childRangeBad == 0 && emptyChild == 0 &&
                     builder.maxLeafDepth <= 62 && builder.maxInternalDepth <= 62;
  std::fprintf(sf, "  \"all_ok\": %s\n", allOk ? "true" : "false");
  std::fprintf(sf, "}\n");
  std::fclose(sf);

  std::printf("input  tris=%u nodes=%u sha=%s\n", header.triangles, header.nodes, inSha.c_str());
  std::printf("output tris=%zu nodes=%zu leaves=%zu max_internal_depth=%u max_leaf_depth=%u max_leaf_size=%zu\n",
              n, builder.nodes.size(), leaves, builder.maxInternalDepth, builder.maxLeafDepth, maxLeafSize);
  std::printf("checks bijection=%d byte_mismatch=%zu multiset=%d leaf_over_limit=%zu preorder_bad=%zu all_ok=%d\n",
              (int)bijection, byteMapMismatch, (int)multisetEqual, leafOverLimit, preorderBad, (int)allOk);
  std::printf("output sha=%s bytes=%zu\n", outSha.c_str(), outBytes);
  return allOk ? 0 : 1;
}
