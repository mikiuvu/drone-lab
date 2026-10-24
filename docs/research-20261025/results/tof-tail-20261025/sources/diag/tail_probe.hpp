/**
 * @file tail_probe.hpp
 * @brief ToF 长尾归因诊断的单次 raycast 计数槽，仅供 work 诊断构建使用。
 */
#pragma once
#include <cstdint>

namespace companion {
// 单次 TerrainMap::raycast 的计数槽：调用方在调用前清零，调用后读取。
struct RaycastCounters {
  std::uint64_t nodes = 0;      // 出栈处理的节点数
  std::uint64_t tri_tests = 0;  // 叶子三角形求交次数
};
extern RaycastCounters g_raycast_counters;
}
