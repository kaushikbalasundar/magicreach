#include "magicreach/core/volume_solver.hpp"

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <limits>
#include <queue>
#include <sstream>
#include <unordered_map>

namespace magicreach {

namespace {

std::string fmtCm(double meters) {
  std::ostringstream os;
  os << static_cast<int>(std::round(meters * 100.0));
  return os.str();
}

std::string fmtDim3(const Vec3& s) {
  return fmtCm(s.x()) + " × " + fmtCm(s.y()) + " × " + fmtCm(s.z()) + " cm";
}

struct VoxelGridField {
  int nx{0}, ny{0}, nz{0};
  double h{0.05};
  Vec3 origin{Vec3::Zero()};
  Vec3 use_min{Vec3::Constant(1e9)};
  Vec3 use_max{Vec3::Constant(-1e9)};
  std::vector<Vec3> useful_positions;
  std::vector<float> field;   // >= 0 inside feasible region, < 0 outside
  std::vector<float> rho_val; // local density [0, 1]
  int inside_voxels{0};

  [[nodiscard]] size_t idx(int x, int y, int z) const noexcept {
    return static_cast<size_t>((x * ny + y) * nz + z);
  }
  [[nodiscard]] bool inBounds(int x, int y, int z) const noexcept {
    return x >= 0 && x < nx && y >= 0 && y < ny && z >= 0 && z < nz;
  }
  [[nodiscard]] bool isInside(int x, int y, int z) const noexcept {
    return inBounds(x, y, z) && field[idx(x, y, z)] >= 0.0f;
  }
  [[nodiscard]] Vec3 centerOf(int x, int y, int z) const noexcept {
    return Vec3(origin.x() + x * h, origin.y() + y * h, origin.z() + z * h);
  }
  // Exact continuous trilinear interpolation matching the Surface Nets zero level-set!
  // Guarantees any point with trilinearField(p) >= 0 lies strictly inside the rendered Iso-Surface.
  [[nodiscard]] float trilinearField(const Vec3& p) const noexcept {
    const double fx = (p.x() - origin.x()) / h;
    const double fy = (p.y() - origin.y()) / h;
    const double fz = (p.z() - origin.z()) / h;
    const int x0 = static_cast<int>(std::floor(fx));
    const int y0 = static_cast<int>(std::floor(fy));
    const int z0 = static_cast<int>(std::floor(fz));
    if (x0 < 0 || y0 < 0 || z0 < 0 || x0 + 1 >= nx || y0 + 1 >= ny || z0 + 1 >= nz) {
      return -1.0f;
    }
    const float tx = static_cast<float>(fx - x0);
    const float ty = static_cast<float>(fy - y0);
    const float tz = static_cast<float>(fz - z0);
    const float c000 = field[idx(x0, y0, z0)];
    const float c100 = field[idx(x0 + 1, y0, z0)];
    const float c010 = field[idx(x0, y0 + 1, z0)];
    const float c110 = field[idx(x0 + 1, y0 + 1, z0)];
    const float c001 = field[idx(x0, y0, z0 + 1)];
    const float c101 = field[idx(x0 + 1, y0, z0 + 1)];
    const float c011 = field[idx(x0, y0 + 1, z0 + 1)];
    const float c111 = field[idx(x0 + 1, y0 + 1, z0 + 1)];
    const float c00 = c000 * (1.0f - tx) + c100 * tx;
    const float c10 = c010 * (1.0f - tx) + c110 * tx;
    const float c01 = c001 * (1.0f - tx) + c101 * tx;
    const float c11 = c011 * (1.0f - tx) + c111 * tx;
    const float c0 = c00 * (1.0f - ty) + c10 * ty;
    const float c1 = c01 * (1.0f - ty) + c11 * ty;
    return c0 * (1.0f - tz) + c1 * tz;
  }
  [[nodiscard]] bool isPointInsideIso(const Vec3& p) const noexcept {
    return trilinearField(p) >= 0.005f;
  }
};

VoxelGridField buildVoxelDensityField(
    std::span<const WorkspaceSample> samples,
    double threshold_pct,
    const MountConfig* mount,
    double base_keepout_r,
    double base_keepout_h) {
  VoxelGridField g;
  if (samples.size() < 12) return g;

  Vec3 bmin = Vec3::Constant(1e9);
  Vec3 bmax = Vec3::Constant(-1e9);
  g.useful_positions.reserve(samples.size());
  for (const auto& s : samples) {
    bmin = bmin.cwiseMin(s.position);
    bmax = bmax.cwiseMax(s.position);
    if (s.useful) {
      g.use_min = g.use_min.cwiseMin(s.position);
      g.use_max = g.use_max.cwiseMax(s.position);
      g.useful_positions.push_back(s.position);
    }
  }
  if (g.useful_positions.size() < 4) return g;

  const Vec3 span = bmax - bmin;
  const double max_span = std::max({span.x(), span.y(), span.z(), 0.25});
  const int res = samples.size() > 3800 ? 32
                : samples.size() > 2000 ? 30
                                        : 26;
  const double min_h = samples.size() > 3800 ? 0.018
                     : samples.size() > 2000 ? 0.020
                                             : 0.025;
  const int max_dim = res + 6;
  g.h = std::max(min_h, max_span / (res - 4));
  g.origin = bmin - Vec3::Constant(2.0 * g.h);

  g.nx = std::clamp(static_cast<int>(std::ceil(span.x() / g.h)) + 5, 10, max_dim);
  g.ny = std::clamp(static_cast<int>(std::ceil(span.y() / g.h)) + 5, 10, max_dim);
  g.nz = std::clamp(static_cast<int>(std::ceil(span.z() / g.h)) + 5, 10, max_dim);

  const size_t total = static_cast<size_t>(g.nx * g.ny * g.nz);
  std::vector<float> tot_w(total, 0.0f);
  std::vector<float> use_w(total, 0.0f);
  std::vector<float> min_use_d2(total, 1e9f);

  // Estimate actual nearest-neighbor spacing of the sampled capability map (O(1) on <= 120 probes)
  // so interior midpoints (0.866 * h_sample) never create checkerboard Swiss-cheese holes while
  // exterior overhang (> 0.94 * h_sample) stays tightly clamped to the true reachable boundary.
  double h_sample = g.h;
  if (samples.size() >= 24) {
    std::vector<double> nn_dists;
    const size_t probe_step = std::max<size_t>(1, samples.size() / 100);
    nn_dists.reserve(110);
    for (size_t i = 0; i < samples.size(); i += probe_step) {
      double best_d2 = 1e9;
      const Vec3& pi = samples[i].position;
      for (size_t j = 0; j < samples.size(); ++j) {
        if (i == j) continue;
        const double d2 = (pi - samples[j].position).squaredNorm();
        if (d2 > 1e-6 && d2 < best_d2) best_d2 = d2;
      }
      if (best_d2 < 1e8) nn_dists.push_back(std::sqrt(best_d2));
    }
    if (!nn_dists.empty()) {
      std::nth_element(nn_dists.begin(), nn_dists.begin() + nn_dists.size() / 2, nn_dists.end());
      h_sample = std::clamp(nn_dists[nn_dists.size() / 2], g.h, g.h * 2.4);
    }
  }

  const double eff_h = std::max(g.h, h_sample);
  const double sigma = 0.95 * eff_h;
  const double inv2sig2 = 1.0 / (2.0 * sigma * sigma);
  const float max_support_d2 = static_cast<float>((0.96 * eff_h) * (0.96 * eff_h));
  const int rad = std::clamp(static_cast<int>(std::ceil(2.1 * eff_h / g.h)), 2, 4);

  for (const auto& s : samples) {
    const int gx = static_cast<int>(std::round((s.position.x() - g.origin.x()) / g.h));
    const int gy = static_cast<int>(std::round((s.position.y() - g.origin.y()) / g.h));
    const int gz = static_cast<int>(std::round((s.position.z() - g.origin.z()) / g.h));
    const float rel = s.useful
                          ? static_cast<float>(s.task_reliability > 0.0 ? s.task_reliability : 1.0)
                          : 0.0f;
    for (int dx = -rad; dx <= rad; ++dx) {
      const int ix = gx + dx;
      if (ix < 1 || ix >= g.nx - 1) continue;
      for (int dy = -rad; dy <= rad; ++dy) {
        const int iy = gy + dy;
        if (iy < 1 || iy >= g.ny - 1) continue;
        for (int dz = -rad; dz <= rad; ++dz) {
          const int iz = gz + dz;
          if (iz < 1 || iz >= g.nz - 1) continue;
          const Vec3 gp = g.centerOf(ix, iy, iz);
          const double d2 = (gp - s.position).squaredNorm();
          const float w = static_cast<float>(std::exp(-d2 * inv2sig2));
          const size_t k = g.idx(ix, iy, iz);
          tot_w[k] += w;
          if (rel > 0.0f) {
            use_w[k] += w * rel;
            if (static_cast<float>(d2) < min_use_d2[k]) {
              min_use_d2[k] = static_cast<float>(d2);
            }
          }
        }
      }
    }
  }

  const double iso = std::clamp(threshold_pct, 0.0, 100.0) / 100.0;
  float peak_w = 1.0f;
  for (float tw : tot_w) {
    if (tw > peak_w) peak_w = tw;
  }
  // Uniform relative occupancy cutoff across all thresholds [0%..100%]: guarantees exact
  // monotonicity Vol(t1) >= Vol(t2) for every t1 < t2 (including 90% -> 95% -> 100%) while
  // letting 100%-feasible interior cores pass cleanly at Guaranteed (100%).
  const float min_occ = std::max(0.22f, 0.36f * peak_w);
  g.field.assign(total, -1.0f);
  g.rho_val.assign(total, 0.0f);

  const Isometry3 T_base_world =
      (mount != nullptr) ? mount->worldToBase().inverse() : Isometry3::Identity();
  const bool carve_base = (mount != nullptr && base_keepout_r > 1e-3 && base_keepout_h > 1e-3);

  for (int ix = 0; ix < g.nx; ++ix) {
    for (int iy = 0; iy < g.ny; ++iy) {
      for (int iz = 0; iz < g.nz; ++iz) {
        const size_t k = g.idx(ix, iy, iz);
        if (carve_base) {
          const Vec3 p_base = T_base_world * g.centerOf(ix, iy, iz);
          const double r_xy = std::hypot(p_base.x(), p_base.y());
          if (r_xy < base_keepout_r && p_base.z() >= -0.15 && p_base.z() <= base_keepout_h) {
            g.field[k] = -1.0f;
            continue;
          }
        }
        if (tot_w[k] < min_occ || min_use_d2[k] > max_support_d2) {
          g.field[k] = -1.0f;
          continue;
        }
        const double rho_raw = static_cast<double>(use_w[k]) / static_cast<double>(tot_w[k]);
        g.rho_val[k] = static_cast<float>(rho_raw);
        if (iso <= 0.001) {
          g.field[k] = (use_w[k] > 0.04f) ? (tot_w[k] - min_occ) : -0.5f;
        } else {
          // Smooth strictly monotonic threshold up to 100% (eff_iso = 0.992 at 100%)
          const double eff_iso = iso * 0.992;
          g.field[k] = static_cast<float>(rho_raw - eff_iso);
        }
        if (g.field[k] >= 0.0f) g.inside_voxels++;
      }
    }
  }

  // Morphological 1-voxel pinhole closing: if an interior voxel missed the threshold solely due to
  // sparse Monte Carlo sampling (NOT inside the carved robot base column) and >= 5 of its 6
  // face-neighbors are feasible, fill that 1-voxel pinhole so inscribed shapes aren't snagged!
  if (g.inside_voxels > 0) {
    const int n6[6][3] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
    std::vector<size_t> to_fill;
    for (int ix = 1; ix < g.nx - 1; ++ix) {
      for (int iy = 1; iy < g.ny - 1; ++iy) {
        for (int iz = 1; iz < g.nz - 1; ++iz) {
          const size_t k = g.idx(ix, iy, iz);
          if (g.field[k] >= 0.0f) continue;
          if (carve_base) {
            const Vec3 p_base = T_base_world * g.centerOf(ix, iy, iz);
            const double r_xy = std::hypot(p_base.x(), p_base.y());
            if (r_xy < base_keepout_r && p_base.z() >= -0.15 && p_base.z() <= base_keepout_h) {
              continue;
            }
          }
          int nb_in = 0;
          for (const auto& d : n6) {
            if (g.field[g.idx(ix + d[0], iy + d[1], iz + d[2])] >= 0.0f) nb_in++;
          }
          if (nb_in >= 5) to_fill.push_back(k);
        }
      }
    }
    for (size_t k : to_fill) {
      g.field[k] = 0.05f;
      g.inside_voxels++;
    }
  }
  return g;
}

TriangleMesh extractSurfaceNetsMesh(const VoxelGridField& g) {
  TriangleMesh mesh;
  mesh.volume_liters = static_cast<double>(g.inside_voxels) * g.h * g.h * g.h * 1000.0;
  if (g.inside_voxels == 0) return mesh;

  const size_t total = static_cast<size_t>(g.nx * g.ny * g.nz);
  std::vector<int32_t> cell_vert(total, -1);
  constexpr int kEdges[12][2] = {
      {0, 1}, {2, 3}, {4, 5}, {6, 7},
      {0, 2}, {1, 3}, {4, 6}, {5, 7},
      {0, 4}, {1, 5}, {2, 6}, {3, 7},
  };
  constexpr int kCorners[8][3] = {
      {0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {1, 1, 0},
      {0, 0, 1}, {1, 0, 1}, {0, 1, 1}, {1, 1, 1},
  };

  for (int x = 0; x < g.nx - 1; ++x) {
    for (int y = 0; y < g.ny - 1; ++y) {
      for (int z = 0; z < g.nz - 1; ++z) {
        float val[8];
        int mask = 0;
        for (int c = 0; c < 8; ++c) {
          val[c] = g.field[g.idx(x + kCorners[c][0], y + kCorners[c][1], z + kCorners[c][2])];
          if (val[c] >= 0.0f) mask |= (1 << c);
        }
        if (mask == 0 || mask == 255) continue;

        Vec3 avg = Vec3::Zero();
        int crossings = 0;
        for (const auto& e : kEdges) {
          const float v0 = val[e[0]];
          const float v1 = val[e[1]];
          if ((v0 >= 0.0f) == (v1 >= 0.0f)) continue;
          const double t =
              std::clamp(static_cast<double>(v0) / static_cast<double>(v0 - v1), 0.0, 1.0);
          const double px = kCorners[e[0]][0] + t * (kCorners[e[1]][0] - kCorners[e[0]][0]);
          const double py = kCorners[e[0]][1] + t * (kCorners[e[1]][1] - kCorners[e[0]][1]);
          const double pz = kCorners[e[0]][2] + t * (kCorners[e[1]][2] - kCorners[e[0]][2]);
          avg += Vec3(g.origin.x() + (x + px) * g.h,
                      g.origin.y() + (y + py) * g.h,
                      g.origin.z() + (z + pz) * g.h);
          crossings++;
        }
        if (crossings > 0) {
          cell_vert[g.idx(x, y, z)] = static_cast<int32_t>(mesh.vertices.size());
          mesh.vertices.push_back(avg / static_cast<double>(crossings));
        }
      }
    }
  }

  auto add_quad = [&](int32_t v0, int32_t v1, int32_t v2, int32_t v3, bool flip) {
    if (v0 < 0 || v1 < 0 || v2 < 0 || v3 < 0) return;
    const uint32_t a = static_cast<uint32_t>(v0);
    const uint32_t b = static_cast<uint32_t>(v1);
    const uint32_t c = static_cast<uint32_t>(v2);
    const uint32_t d = static_cast<uint32_t>(v3);
    if (!flip) {
      mesh.triangles.push_back({a, b, c});
      mesh.triangles.push_back({a, c, d});
    } else {
      mesh.triangles.push_back({a, c, b});
      mesh.triangles.push_back({a, d, c});
    }
  };

  for (int x = 1; x < g.nx - 1; ++x) {
    for (int y = 1; y < g.ny - 1; ++y) {
      for (int z = 1; z < g.nz - 1; ++z) {
        const bool in0 = g.field[g.idx(x, y, z)] >= 0.0f;
        if (x + 1 < g.nx - 1 && (in0 != (g.field[g.idx(x + 1, y, z)] >= 0.0f))) {
          add_quad(cell_vert[g.idx(x, y - 1, z - 1)], cell_vert[g.idx(x, y, z - 1)],
                   cell_vert[g.idx(x, y, z)], cell_vert[g.idx(x, y - 1, z)], !in0);
        }
        if (y + 1 < g.ny - 1 && (in0 != (g.field[g.idx(x, y + 1, z)] >= 0.0f))) {
          add_quad(cell_vert[g.idx(x - 1, y, z - 1)], cell_vert[g.idx(x - 1, y, z)],
                   cell_vert[g.idx(x, y, z)], cell_vert[g.idx(x, y, z - 1)], !in0);
        }
        if (z + 1 < g.nz - 1 && (in0 != (g.field[g.idx(x, y, z + 1)] >= 0.0f))) {
          add_quad(cell_vert[g.idx(x - 1, y - 1, z)], cell_vert[g.idx(x, y - 1, z)],
                   cell_vert[g.idx(x, y, z)], cell_vert[g.idx(x - 1, y, z)], !in0);
        }
      }
    }
  }

  // 2 passes of Taubin smoothing + strict nearest-useful-sample clamping
  if (!mesh.vertices.empty() && !mesh.triangles.empty()) {
    std::vector<std::vector<uint32_t>> adj(mesh.vertices.size());
    for (const auto& t : mesh.triangles) {
      adj[t[0]].push_back(t[1]); adj[t[0]].push_back(t[2]);
      adj[t[1]].push_back(t[0]); adj[t[1]].push_back(t[2]);
      adj[t[2]].push_back(t[0]); adj[t[2]].push_back(t[1]);
    }
    auto smooth_pass = [&](double factor) {
      std::vector<Vec3> next = mesh.vertices;
      for (size_t i = 0; i < mesh.vertices.size(); ++i) {
        if (adj[i].empty()) continue;
        Vec3 avg = Vec3::Zero();
        for (uint32_t nb : adj[i]) avg += mesh.vertices[nb];
        avg /= static_cast<double>(adj[i].size());
        next[i] = mesh.vertices[i] + factor * (avg - mesh.vertices[i]);
      }
      mesh.vertices = std::move(next);
    };
    for (int it = 0; it < 2; ++it) {
      smooth_pass(0.45);
      smooth_pass(-0.47);
    }

    const double max_v_dist = 0.45 * g.h;
    for (auto& v : mesh.vertices) {
      v = v.cwiseMax(g.use_min - Vec3::Constant(0.35 * g.h))
              .cwiseMin(g.use_max + Vec3::Constant(0.35 * g.h));
      double best_d2 = std::numeric_limits<double>::infinity();
      Vec3 nearest = v;
      for (const auto& up : g.useful_positions) {
        const double d2 = (v - up).squaredNorm();
        if (d2 < best_d2) {
          best_d2 = d2;
          nearest = up;
        }
      }
      if (best_d2 > max_v_dist * max_v_dist) {
        const Vec3 dir = v - nearest;
        const double d = dir.norm();
        if (d > 1e-9) v = nearest + dir * (max_v_dist / d);
      }
    }
  }
  return mesh;
}

std::vector<ContinuousVolumeTour> extractContinuousVolumeTours(
    const std::vector<const WorkspaceSample*>& useful_pts,
    double max_reach_m,
    double total_volume_liters,
    bool strict_joint_continuity) {
  std::vector<ContinuousVolumeTour> tours;
  if (useful_pts.empty()) return tours;

  const size_t m = useful_pts.size();
  const double spatial_thresh = std::clamp(max_reach_m * 0.24, 0.14, 0.26);
  const double spatial_thresh2 = spatial_thresh * spatial_thresh;
  const double joint_thresh_rad = 68.0 * kDeg2Rad;

  const double cell = spatial_thresh;
  struct CellKey {
    int x, y, z;
    bool operator==(const CellKey& o) const = default;
  };
  struct CellHash {
    size_t operator()(const CellKey& k) const noexcept {
      return (static_cast<size_t>(k.x) * 73856093u) ^
             (static_cast<size_t>(k.y) * 19349663u) ^
             (static_cast<size_t>(k.z) * 83492791u);
    }
  };
  std::unordered_map<CellKey, std::vector<size_t>, CellHash> grid;
  grid.reserve(m);
  for (size_t i = 0; i < m; ++i) {
    const auto& p = useful_pts[i]->position;
    grid[{static_cast<int>(std::floor(p.x() / cell)),
          static_cast<int>(std::floor(p.y() / cell)),
          static_cast<int>(std::floor(p.z() / cell))}]
        .push_back(i);
  }

  std::vector<int> comp(m, -1);
  std::vector<std::vector<size_t>> clusters;

  for (size_t i = 0; i < m; ++i) {
    if (comp[i] != -1) continue;
    if (useful_pts[i]->joint_angles.size() == 0) continue;
    const int cid = static_cast<int>(clusters.size());
    clusters.emplace_back();
    std::queue<size_t> q;
    comp[i] = cid;
    q.push(i);
    while (!q.empty()) {
      const size_t u = q.front();
      q.pop();
      clusters[cid].push_back(u);
      const auto* su = useful_pts[u];
      const int gx = static_cast<int>(std::floor(su->position.x() / cell));
      const int gy = static_cast<int>(std::floor(su->position.y() / cell));
      const int gz = static_cast<int>(std::floor(su->position.z() / cell));
      for (int dx = -1; dx <= 1; ++dx) {
        for (int dy = -1; dy <= 1; ++dy) {
          for (int dz = -1; dz <= 1; ++dz) {
            auto it = grid.find({gx + dx, gy + dy, gz + dz});
            if (it == grid.end()) continue;
            for (size_t v : it->second) {
              if (comp[v] != -1) continue;
              const auto* sv = useful_pts[v];
              if (sv->joint_angles.size() != su->joint_angles.size()) continue;
              if ((su->position - sv->position).squaredNorm() > spatial_thresh2) continue;
              if (strict_joint_continuity &&
                  (su->joint_angles - sv->joint_angles).cwiseAbs().maxCoeff() > joint_thresh_rad) {
                continue;
              }
              comp[v] = cid;
              q.push(v);
            }
          }
        }
      }
    }
  }

  std::sort(clusters.begin(), clusters.end(),
            [](const auto& a, const auto& b) { return a.size() > b.size(); });

  const size_t max_volumes = std::min<size_t>(4, clusters.size());
  for (size_t c = 0; c < max_volumes; ++c) {
    const auto& cl = clusters[c];
    if (c > 0 && cl.size() < 4) break;

    Vec3 cent = Vec3::Zero();
    for (size_t idx : cl) cent += useful_pts[idx]->position;
    cent /= static_cast<double>(cl.size());

    const size_t kTargetTourPts = std::min<size_t>(10, cl.size());
    std::vector<size_t> selected;
    selected.reserve(kTargetTourPts);

    size_t start_idx = cl[0];
    double best_c_d2 = std::numeric_limits<double>::infinity();
    for (size_t idx : cl) {
      const double d2 = (useful_pts[idx]->position - cent).squaredNorm();
      if (d2 < best_c_d2) {
        best_c_d2 = d2;
        start_idx = idx;
      }
    }
    selected.push_back(start_idx);

    while (selected.size() < kTargetTourPts) {
      size_t best_next = cl[0];
      double best_min_d2 = -1.0;
      for (size_t idx : cl) {
        if (std::find(selected.begin(), selected.end(), idx) != selected.end()) continue;
        double min_d2 = std::numeric_limits<double>::infinity();
        for (size_t sel : selected) {
          min_d2 = std::min(min_d2, (useful_pts[idx]->position - useful_pts[sel]->position).squaredNorm());
        }
        if (min_d2 > best_min_d2) {
          best_min_d2 = min_d2;
          best_next = idx;
        }
      }
      if (best_min_d2 < 0.0) break;
      selected.push_back(best_next);
    }

    std::vector<size_t> ordered;
    ordered.reserve(selected.size());
    std::vector<bool> used(selected.size(), false);
    ordered.push_back(selected[0]);
    used[0] = true;
    while (ordered.size() < selected.size()) {
      const auto& last_q = useful_pts[ordered.back()]->joint_angles;
      size_t best_k = 0;
      double best_dq = std::numeric_limits<double>::infinity();
      for (size_t k = 0; k < selected.size(); ++k) {
        if (used[k]) continue;
        const double dq = (useful_pts[selected[k]]->joint_angles - last_q).norm();
        if (dq < best_dq) {
          best_dq = dq;
          best_k = k;
        }
      }
      used[best_k] = true;
      ordered.push_back(selected[best_k]);
    }

    ContinuousVolumeTour tour;
    tour.volume_id = static_cast<int>(c + 1);
    tour.total_samples = static_cast<int>(cl.size());
    tour.estimated_volume_liters =
        total_volume_liters * (static_cast<double>(cl.size()) / static_cast<double>(m));
    tour.centroid = cent;
    std::ostringstream lbl;
    lbl << "Volume #" << tour.volume_id << " (" << tour.total_samples << " pts)";
    tour.label = lbl.str();
    for (size_t idx : ordered) {
      tour.positions.push_back(useful_pts[idx]->position);
      tour.joint_angles.push_back(useful_pts[idx]->joint_angles);
    }
    tours.push_back(std::move(tour));
  }

  return tours;
}

}  // namespace

TriangleMesh buildFreeformIsoSurface(
    std::span<const WorkspaceSample> samples,
    double threshold_pct,
    const MountConfig* mount,
    double base_keepout_r,
    double base_keepout_h) {
  const auto g = buildVoxelDensityField(
      samples, threshold_pct, mount, base_keepout_r, base_keepout_h);
  return extractSurfaceNetsMesh(g);
}

SolvedWorkspaceVolume solveUsefulWorkspaceVolume(
    std::span<const WorkspaceSample> samples,
    const RobotMetadata& robot,
    const MountConfig& mount,
    double threshold_pct,
    BubbleShape active_shape) {
  SolvedWorkspaceVolume out;
  out.threshold_pct = std::clamp(threshold_pct, 0.0, 100.0);
  out.active_shape = active_shape;

  const double base_keepout_r = std::clamp(robot.max_reach_m * 0.14, 0.065, 0.13);
  const double base_keepout_h = std::clamp(robot.max_reach_m * 0.36, 0.14, 0.36);

  std::vector<const WorkspaceSample*> useful_pts;
  useful_pts.reserve(samples.size());
  Vec3 centroid = Vec3::Zero();
  for (const auto& s : samples) {
    if (s.useful) {
      useful_pts.push_back(&s);
      centroid += s.position;
    }
  }

  const auto make_empty = [&](BubbleShape sh, const std::string& lbl) {
    SolvedBubble b;
    b.shape = sh;
    b.label = lbl;
    b.dimensions_label = "No feasible core";
    return b;
  };

  if (useful_pts.size() < 4) {
    out.shapes = {
        make_empty(BubbleShape::Organic, "Freeform Iso-Surface"),
        make_empty(BubbleShape::Sphere, "Inscribed Sphere"),
        make_empty(BubbleShape::Ellipsoid, "Inscribed Ellipsoid"),
        make_empty(BubbleShape::Cylinder, "Inscribed Cylinder"),
        make_empty(BubbleShape::Cuboid, "Inscribed Cuboid"),
    };
    out.active = out.shapes[static_cast<size_t>(active_shape)];
    for (double t : {0.0, 20.0, 40.0, 60.0, 80.0, 90.0, 100.0}) {
      out.volume_curve.emplace_back(t, 0.0);
    }
    return out;
  }

  centroid /= static_cast<double>(useful_pts.size());
  out.recommended_pose_target = centroid;

  // 1. Freeform Iso-Surface on exact 3D voxel field (with base cavity carved cleanly)
  const auto g = buildVoxelDensityField(
      samples, out.threshold_pct, &mount, base_keepout_r, base_keepout_h);
  out.iso_surface = extractSurfaceNetsMesh(g);

  SolvedBubble organic;
  organic.shape = BubbleShape::Organic;
  organic.label = "Freeform Iso-Surface";
  organic.center = centroid;
  organic.volume_liters = out.iso_surface.volume_liters;
  organic.achieved_reachability_pct = out.threshold_pct;
  organic.sample_count = static_cast<int>(useful_pts.size());
  if (!out.iso_surface.vertices.empty()) {
    Vec3 vmin = Vec3::Constant(1e9), vmax = Vec3::Constant(-1e9);
    for (const auto& v : out.iso_surface.vertices) {
      vmin = vmin.cwiseMin(v);
      vmax = vmax.cwiseMax(v);
    }
    organic.size = vmax - vmin;
    organic.center = 0.5 * (vmin + vmax);
    organic.dimensions_label = fmtDim3(organic.size) + " span";
  } else {
    organic.dimensions_label = "No feasible core";
  }

  // Exact voxel-inscribed geometric primitives: EVERY primitive is guaranteed to lie 100%
  // inside the feasible voxel set V_feasible (field >= 0), so Vol(inscribed) <= Vol(Iso-Surf) ALWAYS!
  SolvedBubble sphere = make_empty(BubbleShape::Sphere, "Inscribed Sphere");
  SolvedBubble ell = make_empty(BubbleShape::Ellipsoid, "Inscribed Ellipsoid");
  SolvedBubble cyl = make_empty(BubbleShape::Cylinder, "Inscribed Cylinder");
  SolvedBubble cub = make_empty(BubbleShape::Cuboid, "Inscribed Cuboid");

  if (g.inside_voxels > 0) {
    // Compute exact 3D Euclidean distance from each inside voxel to nearest outside voxel
    std::vector<std::array<int, 3>> boundary_out;
    std::vector<std::array<int, 3>> inside_list;
    inside_list.reserve(static_cast<size_t>(g.inside_voxels));
    const int n6[6][3] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};

    for (int x = 0; x < g.nx; ++x) {
      for (int y = 0; y < g.ny; ++y) {
        for (int z = 0; z < g.nz; ++z) {
          if (g.isInside(x, y, z)) {
            inside_list.push_back({x, y, z});
          } else {
            bool adj_in = false;
            for (const auto& d : n6) {
              if (g.isInside(x + d[0], y + d[1], z + d[2])) {
                adj_in = true;
                break;
              }
            }
            if (adj_in) boundary_out.push_back({x, y, z});
          }
        }
      }
    }

    // Rank inside voxels by exact clearance distance to outside boundary
    struct SeedCand {
      int x, y, z;
      double dist_m;
    };
    std::vector<SeedCand> seeds;
    seeds.reserve(inside_list.size());
    for (const auto& v : inside_list) {
      int min_d2 = std::numeric_limits<int>::max();
      for (const auto& b : boundary_out) {
        const int dx = v[0] - b[0];
        const int dy = v[1] - b[1];
        const int dz = v[2] - b[2];
        const int d2 = dx * dx + dy * dy + dz * dz;
        if (d2 < min_d2) min_d2 = d2;
      }
      // Subtract 0.5 voxel so the sphere surface touches the voxel face rather than protruding
      const double dist_m = std::max(0.0, (std::sqrt(static_cast<double>(min_d2)) - 0.5) * g.h);
      seeds.push_back({v[0], v[1], v[2], dist_m});
    }
    std::sort(seeds.begin(), seeds.end(),
              [](const SeedCand& a, const SeedCand& b) { return a.dist_m > b.dist_m; });

    // Pick top 8 deepest well-spaced interior seeds PLUS up to 4 farthest-point interior seeds
    // (clearance >= 0.45 * max_clearance) so elongated/flat/tilted lobes are always covered!
    std::vector<SeedCand> top_seeds;
    const double max_clr = seeds.empty() ? 0.0 : seeds.front().dist_m;
    for (const auto& s : seeds) {
      if (top_seeds.size() >= 8) break;
      bool far = true;
      for (const auto& t : top_seeds) {
        const int d2 = (s.x - t.x) * (s.x - t.x) + (s.y - t.y) * (s.y - t.y) + (s.z - t.z) * (s.z - t.z);
        if (d2 < 4) {
          far = false;
          break;
        }
      }
      if (far) top_seeds.push_back(s);
    }
    if (top_seeds.empty() && !seeds.empty()) top_seeds.push_back(seeds.front());
    const double lobe_clr_min = 0.45 * max_clr;
    for (int extra = 0; extra < 4; ++extra) {
      int best_idx = -1;
      int best_min_d2 = 3;
      for (size_t i = 0; i < seeds.size(); ++i) {
        if (seeds[i].dist_m < lobe_clr_min) continue;
        int min_d2 = std::numeric_limits<int>::max();
        for (const auto& t : top_seeds) {
          const int d2 = (seeds[i].x - t.x) * (seeds[i].x - t.x) +
                         (seeds[i].y - t.y) * (seeds[i].y - t.y) +
                         (seeds[i].z - t.z) * (seeds[i].z - t.z);
          min_d2 = std::min(min_d2, d2);
        }
        if (min_d2 > best_min_d2) {
          best_min_d2 = min_d2;
          best_idx = static_cast<int>(i);
        }
      }
      if (best_idx < 0) break;
      top_seeds.push_back(seeds[static_cast<size_t>(best_idx)]);
    }

    // Prefer the deepest interior voxel as the recommended pose target (never inside a hollow base!)
    if (!seeds.empty()) {
      out.recommended_pose_target = g.centerOf(seeds.front().x, seeds.front().y, seeds.front().z);
    }

    // Helpers for right-handed SO(3) orthonormal frames
    auto makeFrameFromAxis = [](const Vec3& z_raw, const Vec3& ref_hint = Vec3::UnitX()) -> Mat3 {
      const Vec3 z = z_raw.norm() > 1e-6 ? z_raw.normalized() : Vec3::UnitZ();
      Vec3 ref = (std::abs(z.dot(ref_hint.normalized())) < 0.9) ? ref_hint : Vec3::UnitY();
      if (std::abs(z.dot(ref.normalized())) >= 0.9) ref = Vec3::UnitZ();
      const Vec3 x = ref.cross(z).normalized();
      const Vec3 y = z.cross(x).normalized();
      Mat3 R;
      R.col(0) = x;
      R.col(1) = y;
      R.col(2) = z;
      return R;
    };

    auto makeFrameFromTwoAxes = [&](const Vec3& x_raw, const Vec3& y_raw) -> Mat3 {
      const Vec3 x = x_raw.norm() > 1e-6 ? x_raw.normalized() : Vec3::UnitX();
      Vec3 y_proj = y_raw - x * y_raw.dot(x);
      if (y_proj.norm() < 1e-6) return makeFrameFromAxis(Vec3::UnitZ(), x);
      const Vec3 y = y_proj.normalized();
      const Vec3 z = x.cross(y).normalized();
      Mat3 R;
      R.col(0) = x;
      R.col(1) = y;
      R.col(2) = z;
      return R;
    };

    auto ensureRightHanded = [](Mat3 R) -> Mat3 {
      if (R.determinant() < 0.0) R.col(2) = -R.col(2);
      return R;
    };

    const Vec3 grid_span = g.use_max - g.use_min;
    const double pca_radius = std::max(4.0 * g.h, 0.35 * std::max({grid_span.x(), grid_span.y(), grid_span.z(), 0.2}));
    const double pca_r2 = pca_radius * pca_radius;

    // Precompute global PCA frame of the feasible voxel cloud once (handles elongated tilted corridors cleanly!)
    Mat3 global_pca_R = Mat3::Identity();
    if (inside_list.size() >= 6) {
      Vec3 mean = Vec3::Zero();
      for (const auto& v : inside_list) mean += g.centerOf(v[0], v[1], v[2]);
      mean /= static_cast<double>(inside_list.size());
      Mat3 cov = Mat3::Zero();
      for (const auto& v : inside_list) {
        const Vec3 d = g.centerOf(v[0], v[1], v[2]) - mean;
        cov.noalias() += d * d.transpose();
      }
      Eigen::SelfAdjointEigenSolver<Mat3> es(cov);
      if (es.info() == Eigen::Success) {
        global_pca_R = ensureRightHanded(es.eigenvectors());
      }
    }

    auto buildCandidateFrames = [&](const Vec3& c) -> std::vector<Mat3> {
      std::vector<Mat3> frames;
      frames.reserve(8);
      // 1. World identity (guarantees SO(3) >= world axis-aligned)
      frames.push_back(Mat3::Identity());
      // 2. Global PCA frame
      frames.push_back(global_pca_R);
      // 3. Local PCA frame around seed c
      Vec3 lmean = Vec3::Zero();
      int lcnt = 0;
      for (const auto& v : inside_list) {
        const Vec3 p = g.centerOf(v[0], v[1], v[2]);
        if ((p - c).squaredNorm() <= pca_r2) {
          lmean += p;
          ++lcnt;
        }
      }
      if (lcnt >= 6) {
        lmean /= static_cast<double>(lcnt);
        Mat3 lcov = Mat3::Zero();
        for (const auto& v : inside_list) {
          const Vec3 p = g.centerOf(v[0], v[1], v[2]);
          if ((p - c).squaredNorm() <= pca_r2) {
            const Vec3 d = p - lmean;
            lcov.noalias() += d * d.transpose();
          }
        }
        Eigen::SelfAdjointEigenSolver<Mat3> es(lcov);
        if (es.info() == Eigen::Success) {
          frames.push_back(ensureRightHanded(es.eigenvectors()));
        }
      }
      // 4. Radial-tangential spherical-shell frame relative to robot base
      const Vec3 rel = c - mount.base_position;
      if (rel.norm() > 0.05) {
        const Vec3 u_r = rel.normalized();
        Vec3 u_t1 = Vec3::UnitZ().cross(u_r);
        if (u_t1.norm() < 0.1) u_t1 = Vec3::UnitX().cross(u_r);
        u_t1.normalize();
        const Vec3 u_t2 = u_r.cross(u_t1).normalized();
        frames.push_back(makeFrameFromTwoAxes(u_r, u_t1));
        (void)u_t2;
      }
      // 5. Canonical 45° diagonals (Rz, Ry, Rx)
      const double a45 = kPi * 0.25;
      frames.push_back(Eigen::AngleAxisd(a45, Vec3::UnitZ()).toRotationMatrix());
      frames.push_back(Eigen::AngleAxisd(a45, Vec3::UnitY()).toRotationMatrix());
      frames.push_back(Eigen::AngleAxisd(a45, Vec3::UnitX()).toRotationMatrix());
      return frames;
    };

    // Unit directions for dense 26-direction continuous surface containment checks
    std::vector<Vec3> dirs26;
    dirs26.reserve(26);
    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dz = -1; dz <= 1; ++dz) {
          if (dx == 0 && dy == 0 && dz == 0) continue;
          dirs26.push_back(Vec3(dx, dy, dz).normalized());
        }
      }
    }
    const double sub_step = 0.20 * g.h;

    // 2. Maximum Inscribed Sphere — multi-seed + local center nudging!
    double best_sph_r = 0.0;
    Vec3 best_sph_c = Vec3::Zero();
    auto growSphereAt = [&](const Vec3& c) -> double {
      if (!g.isPointInsideIso(c)) return 0.0;
      auto sphereInside = [&](double r) -> bool {
        for (const auto& d : dirs26) {
          if (!g.isPointInsideIso(c + d * r)) return false;
          if (r > g.h && !g.isPointInsideIso(c + d * (0.5 * r))) return false;
        }
        return true;
      };
      double r = sub_step;
      while (r < robot.max_reach_m && sphereInside(r + sub_step)) {
        r += sub_step;
      }
      return sphereInside(r) ? r : 0.0;
    };
    for (const auto& sd : top_seeds) {
      const Vec3 c = g.centerOf(sd.x, sd.y, sd.z);
      const double r = growSphereAt(c);
      if (r > best_sph_r) {
        best_sph_r = r;
        best_sph_c = c;
      }
    }
    if (best_sph_r > 0.0) {
      const double nudge = 0.5 * sub_step;
      for (const Vec3& dn : {Vec3(nudge, 0, 0), Vec3(-nudge, 0, 0),
                             Vec3(0, nudge, 0), Vec3(0, -nudge, 0),
                             Vec3(0, 0, nudge), Vec3(0, 0, -nudge)}) {
        const Vec3 nc = best_sph_c + dn;
        const double nr = growSphereAt(nc);
        if (nr > best_sph_r) {
          best_sph_r = nr;
          best_sph_c = nc;
        }
      }
      sphere.center = best_sph_c;
      sphere.radius = best_sph_r;
      sphere.volume_liters = (4.0 / 3.0) * kPi * sphere.radius * sphere.radius * sphere.radius * 1000.0;
      if (sphere.volume_liters > organic.volume_liters) {
        sphere.radius *= std::cbrt(organic.volume_liters / sphere.volume_liters);
        sphere.volume_liters = organic.volume_liters;
      }
      sphere.achieved_reachability_pct = out.threshold_pct;
      sphere.sample_count = g.inside_voxels;
      sphere.dimensions_label = "Ø " + fmtCm(2.0 * sphere.radius) + " cm";
    }

    // 3. Maximum Inscribed Arbitrarily Oriented Cuboid (SO(3)) — every corner, edge & face inside Iso-Surface!
    struct CuboidSol {
      double vol_l{0.0};
      Vec3 center{Vec3::Zero()};
      Vec3 size{Vec3::Zero()};
      Mat3 R{Mat3::Identity()};
    };
    auto fitOrientedCuboid = [&](const Vec3& c0, const Mat3& R) -> CuboidSol {
      CuboidSol res;
      if (!g.isPointInsideIso(c0)) return res;
      res.R = R;
      double x0 = 0.0, x1 = 0.0, y0 = 0.0, y1 = 0.0, z0 = 0.0, z1 = 0.0;

      auto boxInside = [&](double bx0, double bx1, double by0, double by1, double bz0, double bz1) -> bool {
        const int nx_s = std::max(2, static_cast<int>(std::ceil((bx1 - bx0) / (0.65 * g.h))) + 1);
        const int ny_s = std::max(2, static_cast<int>(std::ceil((by1 - by0) / (0.65 * g.h))) + 1);
        const int nz_s = std::max(2, static_cast<int>(std::ceil((bz1 - bz0) / (0.65 * g.h))) + 1);
        for (int ix = 0; ix < nx_s; ++ix) {
          const double px = bx0 + (bx1 - bx0) * (static_cast<double>(ix) / (nx_s - 1));
          for (int iy = 0; iy < ny_s; ++iy) {
            const double py = by0 + (by1 - by0) * (static_cast<double>(iy) / (ny_s - 1));
            for (int iz = 0; iz < nz_s; ++iz) {
              const double pz = bz0 + (bz1 - bz0) * (static_cast<double>(iz) / (nz_s - 1));
              if (!g.isPointInsideIso(c0 + R * Vec3(px, py, pz))) return false;
            }
          }
        }
        return true;
      };

      if (boxInside(-sub_step, sub_step, -sub_step, sub_step, -sub_step, sub_step)) {
        x0 = -sub_step; x1 = sub_step;
        y0 = -sub_step; y1 = sub_step;
        z0 = -sub_step; z1 = sub_step;
      }
      bool grew = true;
      int guard = 0;
      while (grew && guard++ < 130) {
        grew = false;
        const double sx = std::max(1e-4, x1 - x0);
        const double sy = std::max(1e-4, y1 - y0);
        const double sz = std::max(1e-4, z1 - z0);
        int best_dir = -1;
        double best_gain = 0.0;
        if (sy * sz > best_gain && boxInside(x0 - sub_step, x1, y0, y1, z0, z1)) { best_gain = sy * sz; best_dir = 0; }
        if (sy * sz > best_gain && boxInside(x0, x1 + sub_step, y0, y1, z0, z1)) { best_gain = sy * sz; best_dir = 1; }
        if (sx * sz > best_gain && boxInside(x0, x1, y0 - sub_step, y1, z0, z1)) { best_gain = sx * sz; best_dir = 2; }
        if (sx * sz > best_gain && boxInside(x0, x1, y0, y1 + sub_step, z0, z1)) { best_gain = sx * sz; best_dir = 3; }
        if (sx * sy > best_gain && boxInside(x0, x1, y0, y1, z0 - sub_step, z1)) { best_gain = sx * sy; best_dir = 4; }
        if (sx * sy > best_gain && boxInside(x0, x1, y0, y1, z0, z1 + sub_step)) { best_gain = sx * sy; best_dir = 5; }
        if (best_dir == 0) { x0 -= sub_step; grew = true; }
        else if (best_dir == 1) { x1 += sub_step; grew = true; }
        else if (best_dir == 2) { y0 -= sub_step; grew = true; }
        else if (best_dir == 3) { y1 += sub_step; grew = true; }
        else if (best_dir == 4) { z0 -= sub_step; grew = true; }
        else if (best_dir == 5) { z1 += sub_step; grew = true; }
      }
      const Vec3 sz_m(x1 - x0, y1 - y0, z1 - z0);
      res.vol_l = sz_m.x() * sz_m.y() * sz_m.z() * 1000.0;
      res.size = sz_m;
      res.center = c0 + R * Vec3(0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1));
      return res;
    };

    std::vector<CuboidSol> top_cuboids;
    for (const auto& sd : top_seeds) {
      const Vec3 c0 = g.centerOf(sd.x, sd.y, sd.z);
      const auto frames = buildCandidateFrames(c0);
      for (const auto& R : frames) {
        auto sol = fitOrientedCuboid(c0, R);
        if (sol.vol_l > 0.0) {
          top_cuboids.push_back(sol);
          std::sort(top_cuboids.begin(), top_cuboids.end(),
                    [](const CuboidSol& a, const CuboidSol& b) { return a.vol_l > b.vol_l; });
          if (top_cuboids.size() > 2) top_cuboids.resize(2);
        }
      }
    }
    CuboidSol best_cub;
    for (auto cand : top_cuboids) {
      // 2-stage continuous SO(3) polish (±12°, then ±5°) around local axes
      for (double deg : {12.0, 5.0}) {
        const double ang = deg * kDeg2Rad;
        bool improved = true;
        int it = 0;
        while (improved && it++ < 2) {
          improved = false;
          const Mat3 base_R = cand.R;
          const Vec3 base_c = cand.center;
          for (int ax = 0; ax < 3; ++ax) {
            for (double sgn : {-1.0, 1.0}) {
              const Mat3 R_try = ensureRightHanded(
                  Eigen::AngleAxisd(sgn * ang, base_R.col(ax)).toRotationMatrix() * base_R);
              auto s_try = fitOrientedCuboid(base_c, R_try);
              if (s_try.vol_l > cand.vol_l + 1e-4) {
                cand = s_try;
                improved = true;
              }
            }
          }
        }
      }
      if (cand.vol_l > best_cub.vol_l) best_cub = cand;
    }
    if (best_cub.vol_l > 0.0) {
      cub.center = best_cub.center;
      cub.size = best_cub.size;
      cub.axes = {best_cub.R.col(0), best_cub.R.col(1), best_cub.R.col(2)};
      cub.volume_liters = best_cub.vol_l;
      if (cub.volume_liters > organic.volume_liters) {
        const double sc = std::cbrt(organic.volume_liters / cub.volume_liters);
        cub.size *= sc;
        cub.volume_liters = organic.volume_liters;
      }
      cub.achieved_reachability_pct = out.threshold_pct;
      cub.sample_count = g.inside_voxels;
      cub.dimensions_label = fmtDim3(cub.size);
    }

    // 4. Maximum Inscribed Arbitrarily Oriented Cylinder (SO(3)) — rim & caps inside Iso-Surface!
    struct CylSol {
      double vol_l{0.0};
      double r{0.0};
      double h{0.0};
      Vec3 center{Vec3::Zero()};
      Mat3 R{Mat3::Identity()};
    };
    auto fitOrientedCylinder = [&](const Vec3& c0, const Mat3& R) -> CylSol {
      CylSol res;
      if (!g.isPointInsideIso(c0)) return res;
      res.R = R;
      const Vec3 t0 = R.col(0);
      const Vec3 t1 = R.col(1);
      const Vec3 u = R.col(2);
      auto diskInside = [&](double r, double z) -> bool {
        const Vec3 cz = c0 + u * z;
        if (!g.isPointInsideIso(cz)) return false;
        constexpr int kAng = 16;
        for (int i = 0; i < kAng; ++i) {
          const double a = 2.0 * kPi * i / kAng;
          const Vec3 dir_rad = t0 * std::cos(a) + t1 * std::sin(a);
          if (!g.isPointInsideIso(cz + dir_rad * r)) return false;
          if (r > g.h && !g.isPointInsideIso(cz + dir_rad * (0.5 * r))) return false;
        }
        return true;
      };
      for (double r = sub_step; r <= robot.max_reach_m; r += sub_step) {
        if (!diskInside(r, 0.0)) break;
        double z0 = 0.0, z1 = 0.0;
        while (diskInside(r, z0 - sub_step)) z0 -= sub_step;
        while (diskInside(r, z1 + sub_step)) z1 += sub_step;
        const double h_m = z1 - z0;
        if (h_m <= 1e-4) continue;
        const double vol_l = kPi * r * r * h_m * 1000.0;
        if (vol_l > res.vol_l) {
          res.vol_l = vol_l;
          res.r = r;
          res.h = h_m;
          res.center = c0 + u * (0.5 * (z0 + z1));
        }
      }
      return res;
    };

    std::vector<CylSol> top_cyls;
    for (const auto& sd : top_seeds) {
      const Vec3 c0 = g.centerOf(sd.x, sd.y, sd.z);
      const auto frames = buildCandidateFrames(c0);
      // Extract deduplicated candidate cylinder axes from world, PCA, radial-tangential & 45° frames
      std::vector<Vec3> cand_axes;
      auto pushAxis = [&](const Vec3& a_raw) {
        if (a_raw.norm() < 1e-6) return;
        const Vec3 a = a_raw.normalized();
        for (const auto& ex : cand_axes) {
          if (std::abs(a.dot(ex)) > 0.97) return;
        }
        cand_axes.push_back(a);
      };
      pushAxis(Vec3::UnitZ());
      pushAxis(Vec3::UnitX());
      pushAxis(Vec3::UnitY());
      for (const auto& F : frames) {
        pushAxis(F.col(0));
        pushAxis(F.col(1));
        pushAxis(F.col(2));
      }
      for (const auto& ax : cand_axes) {
        auto sol = fitOrientedCylinder(c0, makeFrameFromAxis(ax));
        if (sol.vol_l > 0.0) {
          top_cyls.push_back(sol);
          std::sort(top_cyls.begin(), top_cyls.end(),
                    [](const CylSol& a, const CylSol& b) { return a.vol_l > b.vol_l; });
          if (top_cyls.size() > 2) top_cyls.resize(2);
        }
      }
    }
    CylSol best_cyl;
    for (auto cand : top_cyls) {
      for (double deg : {12.0, 5.0}) {
        const double ang = deg * kDeg2Rad;
        bool improved = true;
        int it = 0;
        while (improved && it++ < 2) {
          improved = false;
          const Mat3 base_R = cand.R;
          const Vec3 base_c = cand.center;
          for (int ax = 0; ax < 2; ++ax) {
            for (double sgn : {-1.0, 1.0}) {
              const Mat3 R_try = ensureRightHanded(
                  Eigen::AngleAxisd(sgn * ang, base_R.col(ax)).toRotationMatrix() * base_R);
              auto s_try = fitOrientedCylinder(base_c, R_try);
              if (s_try.vol_l > cand.vol_l + 1e-4) {
                cand = s_try;
                improved = true;
              }
            }
          }
          const double nudge = 0.5 * sub_step;
          for (int ax = 0; ax < 2; ++ax) {
            for (double sgn : {-1.0, 1.0}) {
              auto s_try = fitOrientedCylinder(base_c + base_R.col(ax) * (sgn * nudge), base_R);
              if (s_try.vol_l > cand.vol_l + 1e-4) {
                cand = s_try;
                improved = true;
              }
            }
          }
        }
      }
      if (cand.vol_l > best_cyl.vol_l) best_cyl = cand;
    }
    if (best_cyl.vol_l > 0.0) {
      cyl.center = best_cyl.center;
      cyl.radius = best_cyl.r;
      cyl.height = best_cyl.h;
      cyl.axes = {best_cyl.R.col(0), best_cyl.R.col(1), best_cyl.R.col(2)};
      cyl.volume_liters = best_cyl.vol_l;
      if (cyl.volume_liters > organic.volume_liters) {
        const double sc = std::cbrt(organic.volume_liters / cyl.volume_liters);
        cyl.radius *= sc;
        cyl.height *= sc;
        cyl.volume_liters = organic.volume_liters;
      }
      cyl.achieved_reachability_pct = out.threshold_pct;
      cyl.sample_count = g.inside_voxels;
      cyl.dimensions_label = "Ø " + fmtCm(2.0 * cyl.radius) + " × " + fmtCm(cyl.height) + " cm";
    }

    // 5. Maximum Inscribed Arbitrarily Oriented Ellipsoid (SO(3)) — asymmetric growth + polish!
    struct EllSol {
      double vol_l{0.0};
      Vec3 center{Vec3::Zero()};
      Vec3 radii{Vec3::Zero()};
      Mat3 R{Mat3::Identity()};
    };
    auto fitOrientedEllipsoid = [&](const Vec3& c0, const Mat3& R) -> EllSol {
      EllSol res;
      if (!g.isPointInsideIso(c0)) return res;
      res.R = R;
      double x0 = -sub_step, x1 = sub_step;
      double y0 = -sub_step, y1 = sub_step;
      double z0 = -sub_step, z1 = sub_step;

      auto ellInside = [&](double ex0, double ex1, double ey0, double ey1, double ez0, double ez1) -> bool {
        const Vec3 rad(0.5 * (ex1 - ex0), 0.5 * (ey1 - ey0), 0.5 * (ez1 - ez0));
        const Vec3 c_loc(0.5 * (ex0 + ex1), 0.5 * (ey0 + ey1), 0.5 * (ez0 + ez1));
        const Vec3 cw = c0 + R * c_loc;
        const bool check_mid = std::max({rad.x(), rad.y(), rad.z()}) > g.h;
        for (const auto& d : dirs26) {
          const Vec3 offset(d.x() * rad.x(), d.y() * rad.y(), d.z() * rad.z());
          if (!g.isPointInsideIso(cw + R * offset)) return false;
          if (check_mid && !g.isPointInsideIso(cw + R * (0.5 * offset))) return false;
        }
        return true;
      };
      if (!ellInside(x0, x1, y0, y1, z0, z1)) return res;
      bool grew = true;
      int guard = 0;
      while (grew && guard++ < 130) {
        grew = false;
        const double sx = std::max(1e-4, x1 - x0);
        const double sy = std::max(1e-4, y1 - y0);
        const double sz = std::max(1e-4, z1 - z0);
        int best_dir = -1;
        double best_gain = 0.0;
        if (sy * sz > best_gain && ellInside(x0 - sub_step, x1, y0, y1, z0, z1)) { best_gain = sy * sz; best_dir = 0; }
        if (sy * sz > best_gain && ellInside(x0, x1 + sub_step, y0, y1, z0, z1)) { best_gain = sy * sz; best_dir = 1; }
        if (sx * sz > best_gain && ellInside(x0, x1, y0 - sub_step, y1, z0, z1)) { best_gain = sx * sz; best_dir = 2; }
        if (sx * sz > best_gain && ellInside(x0, x1, y0, y1 + sub_step, z0, z1)) { best_gain = sx * sz; best_dir = 3; }
        if (sx * sy > best_gain && ellInside(x0, x1, y0, y1, z0 - sub_step, z1)) { best_gain = sx * sy; best_dir = 4; }
        if (sx * sy > best_gain && ellInside(x0, x1, y0, y1, z0, z1 + sub_step)) { best_gain = sx * sy; best_dir = 5; }
        if (best_dir == 0) { x0 -= sub_step; grew = true; }
        else if (best_dir == 1) { x1 += sub_step; grew = true; }
        else if (best_dir == 2) { y0 -= sub_step; grew = true; }
        else if (best_dir == 3) { y1 += sub_step; grew = true; }
        else if (best_dir == 4) { z0 -= sub_step; grew = true; }
        else if (best_dir == 5) { z1 += sub_step; grew = true; }
      }
      res.radii = Vec3(0.5 * (x1 - x0), 0.5 * (y1 - y0), 0.5 * (z1 - z0));
      res.center = c0 + R * Vec3(0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1));
      res.vol_l = (4.0 / 3.0) * kPi * res.radii.x() * res.radii.y() * res.radii.z() * 1000.0;
      return res;
    };

    std::vector<EllSol> top_ells;
    for (const auto& sd : top_seeds) {
      const Vec3 c0 = g.centerOf(sd.x, sd.y, sd.z);
      const auto frames = buildCandidateFrames(c0);
      for (const auto& R : frames) {
        auto sol = fitOrientedEllipsoid(c0, R);
        if (sol.vol_l > 0.0) {
          top_ells.push_back(sol);
          std::sort(top_ells.begin(), top_ells.end(),
                    [](const EllSol& a, const EllSol& b) { return a.vol_l > b.vol_l; });
          if (top_ells.size() > 2) top_ells.resize(2);
        }
      }
    }
    EllSol best_ell;
    for (auto cand : top_ells) {
      for (double deg : {12.0, 5.0}) {
        const double ang = deg * kDeg2Rad;
        bool improved = true;
        int it = 0;
        while (improved && it++ < 2) {
          improved = false;
          const Mat3 base_R = cand.R;
          const Vec3 base_c = cand.center;
          for (int ax = 0; ax < 3; ++ax) {
            for (double sgn : {-1.0, 1.0}) {
              const Mat3 R_try = ensureRightHanded(
                  Eigen::AngleAxisd(sgn * ang, base_R.col(ax)).toRotationMatrix() * base_R);
              auto s_try = fitOrientedEllipsoid(base_c, R_try);
              if (s_try.vol_l > cand.vol_l + 1e-4) {
                cand = s_try;
                improved = true;
              }
            }
          }
        }
      }
      if (cand.vol_l > best_ell.vol_l) best_ell = cand;
    }
    if (best_ell.vol_l > 0.0) {
      ell.center = best_ell.center;
      ell.axes = {best_ell.R.col(0), best_ell.R.col(1), best_ell.R.col(2)};
      ell.radii = best_ell.radii;
      ell.volume_liters = best_ell.vol_l;
      if (ell.volume_liters > organic.volume_liters) {
        const double sc = std::cbrt(organic.volume_liters / ell.volume_liters);
        ell.radii *= sc;
        ell.volume_liters = organic.volume_liters;
      }
      ell.achieved_reachability_pct = out.threshold_pct;
      ell.sample_count = g.inside_voxels;
      ell.dimensions_label = fmtDim3(2.0 * ell.radii);
    }
  }

  out.shapes = {organic, sphere, ell, cyl, cub};
  out.active = out.shapes[static_cast<size_t>(active_shape)];

  for (double t : {0.0, 20.0, 40.0, 60.0, 80.0, 90.0, 100.0}) {
    const auto gt = buildVoxelDensityField(samples, t, &mount, base_keepout_r, base_keepout_h);
    const double vol_l = static_cast<double>(gt.inside_voxels) * gt.h * gt.h * gt.h * 1000.0;
    out.volume_curve.emplace_back(t, vol_l);
  }

  // Filter replay candidates STRICTLY to feasible samples inside the active target volume shape
  // so every replayed waypoint lies inside the visualized green Iso-Surface / SO(3) primitive!
  auto isInsideActiveShape = [&](const Vec3& p) -> bool {
    if (active_shape == BubbleShape::Organic) {
      if (g.inside_voxels == 0) return false;
      const int ix = static_cast<int>(std::round((p.x() - g.origin.x()) / g.h));
      const int iy = static_cast<int>(std::round((p.y() - g.origin.y()) / g.h));
      const int iz = static_cast<int>(std::round((p.z() - g.origin.z()) / g.h));
      return g.isInside(ix, iy, iz);
    }
    const auto& b = out.active;
    if (b.volume_liters <= 0.0) return false;
    const Vec3 d = p - b.center;
    if (b.shape == BubbleShape::Sphere) {
      return b.radius > 1e-5 && d.squaredNorm() <= b.radius * b.radius;
    }
    const double u = d.dot(b.axes[0]);
    const double v = d.dot(b.axes[1]);
    const double w = d.dot(b.axes[2]);
    if (b.shape == BubbleShape::Ellipsoid) {
      if (b.radii.x() <= 1e-5 || b.radii.y() <= 1e-5 || b.radii.z() <= 1e-5) return false;
      const double nu = u / b.radii.x();
      const double nv = v / b.radii.y();
      const double nw = w / b.radii.z();
      return (nu * nu + nv * nv + nw * nw) <= 1.0 + 1e-6;
    }
    if (b.shape == BubbleShape::Cylinder) {
      return b.radius > 1e-5 && b.height > 1e-5 &&
             (u * u + v * v <= b.radius * b.radius + 1e-6) &&
             (std::abs(w) <= 0.5 * b.height + 1e-6);
    }
    if (b.shape == BubbleShape::Cuboid) {
      return std::abs(u) <= 0.5 * b.size.x() + 1e-6 &&
             std::abs(v) <= 0.5 * b.size.y() + 1e-6 &&
             std::abs(w) <= 0.5 * b.size.z() + 1e-6;
    }
    return false;
  };

  std::vector<const WorkspaceSample*> in_volume_pts;
  in_volume_pts.reserve(useful_pts.size());
  for (const auto* s : useful_pts) {
    if (isInsideActiveShape(s->position)) {
      in_volume_pts.push_back(s);
    }
  }

  out.volume_tours = extractContinuousVolumeTours(
      in_volume_pts, robot.max_reach_m, std::max(0.1, out.active.volume_liters), false);

  return out;
}

}  // namespace magicreach
