/**
 * @file tof_observability_probe.cpp
 * @brief Offline probe: does the on-vehicle horizontal ToF see usable structure at given poses.
 * @note Reuses companion::TerrainMap (BVH raycast) and the production cell->ray mapping
 *       (estimator.cpp tofRayBody: (1,-u,-v) with u=(col-3.5)/4*tan(hfov/2)). Rays are not
 *       normalised, so depth_m is the axial depth. Full roll/pitch/yaw is applied; the mounts
 *       are the ones actually written into the run's companion_config.json.
 *       A local direct intersection check is included to expose kNodeVisitLimit false negatives.
 */
#include "companion/terrain.hpp"
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

using Eigen::Vector3d;
using Eigen::Vector3f;

namespace {

Eigen::Matrix3d rotZYX(double r, double p, double y) {
  return (Eigen::AngleAxisd(y, Vector3d::UnitZ()) * Eigen::AngleAxisd(p, Vector3d::UnitY()) *
          Eigen::AngleAxisd(r, Vector3d::UnitX())).toRotationMatrix();
}

struct Mount { Vector3d t; double yaw, pitch, roll, hfov, vfov; };

// sensor_contract.json / companion_config.json of the run under study (tof_mounts).
const Mount kMounts[3] = {
    {{0.055, 0.0, 0.0}, 0.0, 0.0, 0.0, 0.7853981633974483, 0.7853981633974483},
    {{-0.027499999999999986, 0.047631397208144126, 0.0}, 2.0943951023931953, 0.0, 0.0,
     0.7853981633974483, 0.7853981633974483},
    {{-0.027499999999999986, -0.047631397208144126, 0.0}, -2.0943951023931953, 0.0, 0.0,
     0.7853981633974483, 0.7853981633974483},
};

Vector3d tofRayBody(const Mount& m, int row, int col) {
  const double u = (col - 3.5) / 4.0 * std::tan(m.hfov / 2);
  const double v = (row - 3.5) / 4.0 * std::tan(m.vfov / 2);
  return rotZYX(m.roll, m.pitch, m.yaw) * Vector3d(1, -u, -v);
}

struct Result {
  int hits{0};
  double min_eigen{0};
  double max_eigen{0};
  int rank{0};
  double max_cross{0};
  double depth_min{0}, depth_max{0};
  int hit_per_sensor[3]{0, 0, 0};
};

Result evaluate(const companion::TerrainMap& map, const Vector3d& pos, double roll, double pitch,
                double yaw, double max_depth) {
  Result r;
  const Eigen::Matrix3d R = rotZYX(roll, pitch, yaw);
  Eigen::Matrix3d info = Eigen::Matrix3d::Zero();
  std::vector<Vector3d> normals;
  bool first = true;
  for (int s = 0; s < 3; ++s) {
    const Mount& m = kMounts[s];
    const Vector3d origin = pos + R * m.t;
    for (int row = 0; row < 8; ++row) {
      for (int col = 0; col < 8; ++col) {
        const Vector3d body_ray = tofRayBody(m, row, col);
        const Vector3d ray = R * body_ray;
        companion::TerrainMap::Hit h;
        if (!map.raycast(origin, ray, max_depth, h)) continue;
        if (!(h.depth_m > 0.02)) continue;
        ++r.hits;
        ++r.hit_per_sensor[s];
        if (first) { r.depth_min = r.depth_max = h.depth_m; first = false; }
        r.depth_min = std::min(r.depth_min, h.depth_m);
        r.depth_max = std::max(r.depth_max, h.depth_m);
        const Vector3d lever = R * m.t + h.depth_m * ray;
        const Vector3d j(h.normal.x(), h.normal.y(),
                         h.normal.dot(Vector3d(-lever.y(), lever.x(), 0)));
        info += j * j.transpose();
        normals.push_back(h.normal);
      }
    }
  }
  if (r.hits) {
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(info);
    const Vector3d values = solver.eigenvalues();
    r.min_eigen = values(0);
    r.max_eigen = values(2);
    const double scale = std::max(1.0, values(2));
    for (int i = 0; i < 3; ++i) if (values(i) > 1e-6 * scale) ++r.rank;
  }
  for (size_t a = 0; a < normals.size(); ++a)
    for (size_t b = a + 1; b < normals.size(); ++b)
      r.max_cross = std::max(r.max_cross, normals[a].cross(normals[b]).norm());
  return r;
}

// Local direct check: nearest hit over triangles whose AABB is within max_depth+0.5 of origin.
int localHitCount(const std::vector<std::array<Vector3f, 3>>& tris, const companion::TerrainMap& map,
                  const Vector3d& pos, double roll, double pitch, double yaw, double max_depth) {
  const Eigen::Matrix3d R = rotZYX(roll, pitch, yaw);
  int hits = 0;
  for (int s = 0; s < 3; ++s) {
    const Mount& m = kMounts[s];
    const Vector3d origin = pos + R * m.t;
    std::vector<size_t> candidates;
    for (size_t i = 0; i < tris.size(); ++i) {
      Eigen::Vector3d lo = tris[i][0].cast<double>(), hi = lo;
      for (int k = 1; k < 3; ++k) {
        const Eigen::Vector3d v = tris[i][k].cast<double>();
        lo = lo.cwiseMin(v); hi = hi.cwiseMax(v);
      }
      const Eigen::Vector3d d = (lo - origin).cwiseMax(0.0).cwiseMax(origin - hi);
      if (d.norm() <= max_depth + 0.5) candidates.push_back(i);
    }
    for (int row = 0; row < 8; ++row) {
      for (int col = 0; col < 8; ++col) {
        const Vector3d ray = R * tofRayBody(m, row, col);
        double best = max_depth;
        bool found = false;
        for (size_t i : candidates) {
          const Vector3d v0 = tris[i][0].cast<double>();
          const Vector3d e1 = tris[i][1].cast<double>() - v0;
          const Vector3d e2 = tris[i][2].cast<double>() - v0;
          const Vector3d pvec = ray.cross(e2);
          const double det = e1.dot(pvec);
          if (std::abs(det) < 1e-12) continue;
          const double inv = 1.0 / det;
          const Vector3d tvec = origin - v0;
          const double u = tvec.dot(pvec) * inv;
          if (u < 0 || u > 1) continue;
          const Vector3d qvec = tvec.cross(e1);
          const double v = ray.dot(qvec) * inv;
          if (v < 0 || u + v > 1) continue;
          const double t = e2.dot(qvec) * inv;
          if (t > 1e-3 && t < best) { best = t; found = true; }
        }
        if (found) ++hits;
      }
    }
  }
  return hits;
}

std::vector<std::array<Vector3f, 3>> loadRaw(const std::string& path) {
  std::vector<std::array<Vector3f, 3>> tris;
  std::ifstream in(path, std::ios::binary);
  if (!in) return tris;
  std::array<float, 9> buf{};
  while (in.read(reinterpret_cast<char*>(buf.data()), sizeof(buf)))
    tris.push_back({Vector3f(buf[0], buf[1], buf[2]), Vector3f(buf[3], buf[4], buf[5]),
                    Vector3f(buf[6], buf[7], buf[8])});
  return tris;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 3) {
    std::cerr << "usage: probe <terrain|rmtmap> <points.csv> [raw.f32] [--sweep]\n";
    return 2;
  }
  const bool sweep = argc > 4 && std::string(argv[4]) == "--sweep";
  auto map = companion::TerrainMap::load(argv[1]);
  std::vector<std::array<Vector3f, 3>> raw;
  if (argc > 3) raw = loadRaw(argv[3]);

  std::ifstream points(argv[2]);
  if (!points) { std::cerr << "points file missing\n"; return 2; }
  std::string line;
  while (std::getline(points, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line.rfind("\xEF\xBB\xBF", 0) == 0) line.erase(0, 3);
    if (line.empty() || line[0] == '#') continue;
    std::vector<std::string> fields;
    std::stringstream ss(line);
    std::string field;
    while (std::getline(ss, field, ',')) fields.push_back(field);
    if (fields.size() != 7) {
      std::cerr << "bad point line: " << line << "\n";
      return 2;
    }
    const std::string label = fields[0];
    const double x = std::stod(fields[1]), y = std::stod(fields[2]), z = std::stod(fields[3]);
    const double roll = std::stod(fields[4]), pitch = std::stod(fields[5]);
    const double yaw = std::stod(fields[6]);
    const Vector3d pos(x, y, z);
    const Result r4 = evaluate(*map, pos, roll, pitch, yaw, 4.0);
    const Result r8 = evaluate(*map, pos, roll, pitch, yaw, 8.0);
    // Production terrain gates (estimator.cpp): >=8 returns, >=2 normals with |cross|>0.20,
    // and xy eigenvalue(0) > max(0.1, largest*1e-3). This is a geometric proxy, not the actual
    // terrain fit, which also matches measured ToF against prior geometry.
    const double threshold = std::max(0.1, r4.max_eigen * 1e-3);
    const bool prod_like = r4.hits >= 8 && r4.max_cross > 0.20 && r4.min_eigen > threshold;
    std::printf("{\"label\":\"%s\",\"x\":%.4f,\"y\":%.4f,\"z\":%.4f,\"roll\":%.4f,"
                "\"pitch\":%.4f,\"yaw\":%.4f,\"hits_4m\":%d,\"hits_8m_counterfactual\":%d,"
                "\"rank_geometric_4m\":%d,\"prod_like_fullrank_4m\":%s,"
                "\"min_eigen_4m\":%.6g,\"max_eigen_4m\":%.6g,\"prod_threshold_4m\":%.6g,"
                "\"max_cross_4m\":%.4f,"
                "\"depth_range_4m\":[%.3f,%.3f],\"per_sensor_4m\":[%d,%d,%d]}\n",
                label.c_str(), x, y, z, roll, pitch, yaw, r4.hits, r8.hits, r4.rank,
                prod_like ? "true" : "false", r4.min_eigen, r4.max_eigen, threshold,
                r4.max_cross, r4.depth_min, r4.depth_max, r4.hit_per_sensor[0],
                r4.hit_per_sensor[1], r4.hit_per_sensor[2]);
    if (!raw.empty()) {
      const int direct = localHitCount(raw, *map, pos, roll, pitch, yaw, 4.0);
      std::printf("{\"label\":\"%s\",\"check\":\"local_direct\",\"hits_4m\":%d,"
                  "\"raycast_hits_4m\":%d,\"visit_limit_suspect\":%s}\n",
                  label.c_str(), direct, r4.hits, direct != r4.hits ? "true" : "false");
    }
    if (sweep) {
      for (int k = 0; k < 12; ++k) {
        const double yaw_k = yaw + k * (M_PI / 6.0);
        const Result rk = evaluate(*map, pos, roll, pitch, yaw_k, 4.0);
        // Same production-style geometric criterion as the per-point rows (>=8 returns,
        // >=2 diverse normals with |cross|>0.20, min_eigen > max(0.1, largest*1e-3)), so every
        // sweep angle is judged with one consistent rule rather than min_eigen alone.
        const double sweep_threshold = std::max(0.1, rk.max_eigen * 1e-3);
        const bool sweep_prod_like =
            rk.hits >= 8 && rk.max_cross > 0.20 && rk.min_eigen > sweep_threshold;
        std::printf("{\"label\":\"%s\",\"sweep_yaw_deg\":%.0f,\"hits_4m\":%d,\"rank_4m\":%d,"
                    "\"min_eigen_4m\":%.6g,\"max_eigen_4m\":%.6g,\"prod_threshold_4m\":%.6g,"
                    "\"max_cross_4m\":%.4f,\"prod_like_fullrank_4m\":%s}\n",
                    label.c_str(), std::fmod(yaw_k * 180.0 / M_PI + 360.0, 360.0), rk.hits,
                    rk.rank, rk.min_eigen, rk.max_eigen, sweep_threshold, rk.max_cross,
                    sweep_prod_like ? "true" : "false");
      }
    }
  }
  return 0;
}
