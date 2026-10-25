/**
 * @file raycast_query.cc
 * @brief Answer a batch of (origin, ray, max_depth) queries with the production
 *        companion::TerrainMap::raycast, so association checks use the same geometry and
 *        thresholds as the running estimator.
 * @note Input: whitespace-separated lines "id ox oy oz rx ry rz max_depth" from the file given
 *       as the second argument, or from stdin when no file is given.
 *       Output: "id depth point_x point_y point_z normal_x normal_y normal_z" or "id nan",
 *       printed with %.17g so the values round-trip through double.
 *       The ray is passed through unnormalized, so depth is the axial-depth parameter.
 *       A malformed line, an extra field, a repeated id, or an output count that differs from
 *       the input count is fatal: the reason goes to stderr and the process exits non-zero, so
 *       a partial or mis-aligned batch cannot be read as a complete answer.
 */

#include <cstdio>
#include <fstream>
#include <iostream>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "companion/terrain.hpp"

namespace {
struct Query {
  long id;
  double ox, oy, oz, rx, ry, rz, max_depth;
};
}  // namespace

int main(int argc, char **argv) {
  if (argc < 2 || argc > 3) {
    std::fprintf(stderr, "usage: raycast_query <terrain_file> [query_file]\n");
    return 2;
  }
  std::shared_ptr<const companion::TerrainMap> terrain;
  try {
    terrain = companion::TerrainMap::load(argv[1]);
  } catch (const std::exception &error) {
    std::fprintf(stderr, "terrain load failed: %s\n", error.what());
    return 3;
  }
  if (!terrain) {
    std::fprintf(stderr, "terrain load returned null\n");
    return 3;
  }
  std::ifstream input_file;
  std::istream *input = &std::cin;
  if (argc > 2) {
    input_file.open(argv[2]);
    if (!input_file) {
      std::fprintf(stderr, "cannot open query file: %s\n", argv[2]);
      return 4;
    }
    input = &input_file;
  }
  std::vector<Query> queries;
  std::set<long> ids;
  std::string line;
  long line_number = 0;
  while (std::getline(*input, line)) {
    ++line_number;
    if (line.find_first_not_of(" \t\r") == std::string::npos)
      continue;
    std::istringstream fields(line);
    Query query{};
    if (!(fields >> query.id >> query.ox >> query.oy >> query.oz >> query.rx >> query.ry >>
          query.rz >> query.max_depth)) {
      std::fprintf(stderr, "malformed query line %ld: %s\n", line_number, line.c_str());
      return 5;
    }
    std::string extra;
    if (fields >> extra) {
      std::fprintf(stderr, "extra field on query line %ld: %s\n", line_number, line.c_str());
      return 5;
    }
    if (!ids.insert(query.id).second) {
      std::fprintf(stderr, "duplicate query id %ld on line %ld\n", query.id, line_number);
      return 5;
    }
    queries.push_back(query);
  }
  if (input->bad()) {
    std::fprintf(stderr, "read error on query input\n");
    return 6;
  }
  long written = 0;
  for (const Query &query : queries) {
    companion::TerrainMap::Hit hit;
    const bool found = terrain->raycast(Eigen::Vector3d(query.ox, query.oy, query.oz),
                                        Eigen::Vector3d(query.rx, query.ry, query.rz),
                                        query.max_depth, hit);
    if (!found) {
      std::printf("%ld nan\n", query.id);
    } else {
      std::printf("%ld %.17g %.17g %.17g %.17g %.17g %.17g %.17g\n", query.id, hit.depth_m,
                  hit.point.x(), hit.point.y(), hit.point.z(), hit.normal.x(), hit.normal.y(),
                  hit.normal.z());
    }
    ++written;
  }
  if (std::fflush(stdout) != 0 || written != static_cast<long>(queries.size())) {
    std::fprintf(stderr, "output failed: wrote %ld of %zu results\n", written, queries.size());
    return 7;
  }
  std::fprintf(stderr, "queries=%zu results=%ld unique_ids=%zu\n", queries.size(), written,
               ids.size());
  return 0;
}
