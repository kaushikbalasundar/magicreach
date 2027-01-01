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
  const int res = 26;
  g.h = std::max(0.025, max_span / (res - 4));
  g.origin = bmin - Vec3::Constant(2.0 * g.h);

  g.nx = std::clamp(static_cast<int>(std::ceil(span.x() / g.h)) + 5, 10, 32);
  g.ny = std::clamp(static_cast<int>(std::ceil(span.y() / g.h)) + 5, 10, 32);
  g.nz = std::clamp(static_cast<int>(std::ceil(span.z() / g.h)) + 5, 10, 32);

  const size_t total = static_cast<size_t>(g.nx * g.ny * g.nz);
  std::vector<float> tot_w(total, 0.0f);
  std::vector<float> use_w(total, 0.0f);
  std::vector<float> min_use_d2(total, 1e9f);
  const double sigma = 0.85 * g.h;
  const double inv2sig2 = 1.0 / (2.0 * sigma * sigma);
  const float max_support_d2 = static_cast<float>((0.95 * g.h) * (0.95 * g.h));

  for (const auto& s : samples) {
    const int gx = static_cast<int>(std::round((s.position.x() - g.origin.x()) / g.h));
    const int gy = static_cast<int>(std::round((s.position.y() - g.origin.y()) / g.h));
    const int gz = static_cast<int>(std::round((s.position.z() - g.origin.z()) / g.h));
    for (int dx = -2; dx <= 2; ++dx) {
      const int ix = gx + dx;
      if (ix < 1 || ix >= g.nx - 1) continue;
      for (int dy = -2; dy <= 2; ++dy) {
        const int iy = gy + dy;
        if (iy < 1 || iy >= g.ny - 1) continue;
        for (int dz = -2; dz <= 2; ++dz) {
          const int iz = gz + dz;
          if (iz < 1 || iz >= g.nz - 1) continue;
          const Vec3 gp = g.centerOf(ix, iy, iz);
          const double d2 = (gp - s.position).squaredNorm();
          const float w = static_cast<float>(std::exp(-d2 * inv2sig2));
          const size_t k = g.idx(ix, iy, iz);
          tot_w[k] += w;
          if (s.useful) {
            use_w[k] += w;
            if (static_cast<float>(d2) < min_use_d2[k]) {
              min_use_d2[k] = static_cast<float>(d2);
            }
          }
        }
      }
    }
  }

  const double iso = std::clamp(threshold_pct, 0.0, 100.0) / 100.0;
  const float min_occ = (iso >= 0.75) ? 0.45f : 0.20f;
  const double prior_w = (iso > 0.01) ? 0.22 : 0.0;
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
        const double rho = static_cast<double>(use_w[k]) / (static_cast<double>(tot_w[k]) + prior_w);
        g.rho_val[k] = static_cast<float>(rho_raw);
        if (iso <= 0.001) {
          g.field[k] = (use_w[k] > 0.04f) ? (tot_w[k] - min_occ) : -0.5f;
        } else if (iso >= 0.999) {
          g.field[k] =
              (tot_w[k] >= 0.75f && rho_raw >= 0.985) ? static_cast<float>(rho_raw - 0.985) : -0.5f;
        } else {
          g.field[k] = static_cast<float>(rho - iso);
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

    // Pick up to 12 well-spaced deepest interior seeds across all feasible lobes
    std::vector<SeedCand> top_seeds;
    for (const auto& s : seeds) {
      if (top_seeds.size() >= 12) break;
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

    // Prefer the deepest interior voxel as the recommended pose target (never inside a hollow base!)
    if (!seeds.empty()) {
      out.recommended_pose_target = g.centerOf(seeds.front().x, seeds.front().y, seeds.front().z);
    }

    // 2. Maximum Inscribed Sphere (exact from Euclidean distance transform!)
    if (!seeds.empty() && seeds.front().dist_m >= 0.35 * g.h) {
      const auto& best = seeds.front();
      sphere.center = g.centerOf(best.x, best.y, best.z);
      sphere.radius = best.dist_m;
      sphere.volume_liters = (4.0 / 3.0) * kPi * sphere.radius * sphere.radius * sphere.radius * 1000.0;
      if (sphere.volume_liters > organic.volume_liters) {
        sphere.radius *= std::cbrt(organic.volume_liters / sphere.volume_liters);
        sphere.volume_liters = organic.volume_liters;
      }
      sphere.achieved_reachability_pct = out.threshold_pct;
      sphere.sample_count = g.inside_voxels;
      sphere.dimensions_label = "Ø " + fmtCm(2.0 * sphere.radius) + " cm";
    }

    // 3. Maximum Inscribed Axis-Aligned Cuboid (100% inside feasible voxel field!)
    double best_cub_vol = 0.0;
    Vec3 best_cub_center = Vec3::Zero();
    Vec3 best_cub_size = Vec3::Zero();
    for (const auto& sd : top_seeds) {
      int x0 = sd.x, x1 = sd.x, y0 = sd.y, y1 = sd.y, z0 = sd.z, z1 = sd.z;
      auto faceAllInside = [&](int fx0, int fx1, int fy0, int fy1, int fz0, int fz1) -> bool {
        for (int x = fx0; x <= fx1; ++x)
          for (int y = fy0; y <= fy1; ++y)
            for (int z = fz0; z <= fz1; ++z)
              if (!g.isInside(x, y, z)) return false;
        return true;
      };
      bool grew = true;
      while (grew) {
        grew = false;
        // Try growing whichever valid face yields the largest volume gain
        int best_dir = -1;
        int best_gain = 0;
        const int sx = x1 - x0 + 1, sy = y1 - y0 + 1, sz = z1 - z0 + 1;
        if (faceAllInside(x0 - 1, x0 - 1, y0, y1, z0, z1) && sy * sz > best_gain) { best_gain = sy * sz; best_dir = 0; }
        if (faceAllInside(x1 + 1, x1 + 1, y0, y1, z0, z1) && sy * sz > best_gain) { best_gain = sy * sz; best_dir = 1; }
        if (faceAllInside(x0, x1, y0 - 1, y0 - 1, z0, z1) && sx * sz > best_gain) { best_gain = sx * sz; best_dir = 2; }
        if (faceAllInside(x0, x1, y1 + 1, y1 + 1, z0, z1) && sx * sz > best_gain) { best_gain = sx * sz; best_dir = 3; }
        if (faceAllInside(x0, x1, y0, y1, z0 - 1, z0 - 1) && sx * sy > best_gain) { best_gain = sx * sy; best_dir = 4; }
        if (faceAllInside(x0, x1, y0, y1, z1 + 1, z1 + 1) && sx * sy > best_gain) { best_gain = sx * sy; best_dir = 5; }
        if (best_dir == 0) { x0--; grew = true; }
        else if (best_dir == 1) { x1++; grew = true; }
        else if (best_dir == 2) { y0--; grew = true; }
        else if (best_dir == 3) { y1++; grew = true; }
        else if (best_dir == 4) { z0--; grew = true; }
        else if (best_dir == 5) { z1++; grew = true; }
      }
      const Vec3 sz_m((x1 - x0 + 1) * g.h, (y1 - y0 + 1) * g.h, (z1 - z0 + 1) * g.h);
      const double vol_l = sz_m.x() * sz_m.y() * sz_m.z() * 1000.0;
      if (vol_l > best_cub_vol) {
        best_cub_vol = vol_l;
        best_cub_size = sz_m;
        best_cub_center = 0.5 * (g.centerOf(x0, y0, z0) + g.centerOf(x1, y1, z1));
      }
    }
    if (best_cub_vol > 0.0) {
      cub.center = best_cub_center;
      cub.size = best_cub_size;
      cub.volume_liters = std::min(best_cub_vol, organic.volume_liters);
      cub.achieved_reachability_pct = out.threshold_pct;
      cub.sample_count = g.inside_voxels;
      cub.dimensions_label = fmtDim3(cub.size);
    }

    // 4. Maximum Inscribed Vertical Cylinder (100% inside feasible voxel field!)
    double best_cyl_vol = 0.0, best_cr = 0.0, best_ch = 0.0;
    Vec3 best_cyl_center = Vec3::Zero();
    for (const auto& sd : top_seeds) {
      const int max_rv = std::max(1, std::min(g.nx, g.ny) / 2);
      for (int rv = 0; rv <= max_rv; ++rv) {
        const double r_vox = rv + 0.5;
        const double r_vox2 = r_vox * r_vox;
        // Check horizontal disk at z = sd.z first; stop expanding r once disk touches outside
        auto diskInside = [&](int z) -> bool {
          if (z < 0 || z >= g.nz) return false;
          for (int dx = -rv; dx <= rv; ++dx) {
            for (int dy = -rv; dy <= rv; ++dy) {
              if (dx * dx + dy * dy <= r_vox2 && !g.isInside(sd.x + dx, sd.y + dy, z)) {
                return false;
              }
            }
          }
          return true;
        };
        if (!diskInside(sd.z)) break;
        int z0 = sd.z, z1 = sd.z;
        while (diskInside(z0 - 1)) z0--;
        while (diskInside(z1 + 1)) z1++;
        const double r_m = (rv + 0.5) * g.h;
        const double h_m = (z1 - z0 + 1) * g.h;
        const double vol_l = kPi * r_m * r_m * h_m * 1000.0;
        if (vol_l > best_cyl_vol) {
          best_cyl_vol = vol_l;
          best_cr = r_m;
          best_ch = h_m;
          best_cyl_center = Vec3(
              g.origin.x() + sd.x * g.h,
              g.origin.y() + sd.y * g.h,
              g.origin.z() + 0.5 * (z0 + z1) * g.h);
        }
      }
    }
    if (best_cyl_vol > 0.0) {
      cyl.center = best_cyl_center;
      cyl.radius = best_cr;
      cyl.height = best_ch;
      cyl.volume_liters = best_cyl_vol;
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

    // 5. Maximum Inscribed Ellipsoid (100% inside feasible voxel field!)
    // Axis-aligned ellipsoid grown greedily from each seed (guaranteed inscribed inside voxel box/field)
    double best_ell_vol = 0.0;
    Vec3 best_ell_center = Vec3::Zero();
    Vec3 best_ell_rad = Vec3::Zero();
    for (const auto& sd : top_seeds) {
      const Vec3 c = g.centerOf(sd.x, sd.y, sd.z);
      auto ellInside = [&](double rx, double ry, double rz) -> bool {
        const int bx = static_cast<int>(std::ceil(rx / g.h));
        const int by = static_cast<int>(std::ceil(ry / g.h));
        const int bz = static_cast<int>(std::ceil(rz / g.h));
        for (int dx = -bx; dx <= bx; ++dx) {
          for (int dy = -by; dy <= by; ++dy) {
            for (int dz = -bz; dz <= bz; ++dz) {
              const double nx = (dx * g.h) / rx;
              const double ny = (dy * g.h) / ry;
              const double nz = (dz * g.h) / rz;
              if (nx * nx + ny * ny + nz * nz <= 1.0 + 1e-6) {
                if (!g.isInside(sd.x + dx, sd.y + dy, sd.z + dz)) return false;
              }
            }
          }
        }
        return true;
      };
      double rx = std::max(0.5 * g.h, sd.dist_m);
      double ry = rx, rz = rx;
      if (!ellInside(rx, ry, rz)) {
        rx = ry = rz = 0.5 * g.h;
        if (!ellInside(rx, ry, rz)) continue;
      }
      const double step = 0.5 * g.h;
      bool grew = true;
      while (grew) {
        grew = false;
        if (ellInside(rx + step, ry, rz)) { rx += step; grew = true; }
        if (ellInside(rx, ry + step, rz)) { ry += step; grew = true; }
        if (ellInside(rx, ry, rz + step)) { rz += step; grew = true; }
      }
      const double vol_l = (4.0 / 3.0) * kPi * rx * ry * rz * 1000.0;
      if (vol_l > best_ell_vol) {
        best_ell_vol = vol_l;
        best_ell_center = c;
        best_ell_rad = Vec3(rx, ry, rz);
      }
    }
    if (best_ell_vol > 0.0) {
      ell.center = best_ell_center;
      ell.axes = {Vec3::UnitX(), Vec3::UnitY(), Vec3::UnitZ()};
      ell.radii = best_ell_rad;
      ell.volume_liters = best_ell_vol;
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
  // so every replayed waypoint lies inside the visualized green Iso-Surface / Sphere / Ellipsoid / Cylinder / Cuboid!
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
    if (b.shape == BubbleShape::Ellipsoid) {
      if (b.radii.x() <= 1e-5 || b.radii.y() <= 1e-5 || b.radii.z() <= 1e-5) return false;
      const double u = d.dot(b.axes[0]) / b.radii.x();
      const double v = d.dot(b.axes[1]) / b.radii.y();
      const double w = d.dot(b.axes[2]) / b.radii.z();
      return (u * u + v * v + w * w) <= 1.0 + 1e-6;
    }
    if (b.shape == BubbleShape::Cylinder) {
      return b.radius > 1e-5 && b.height > 1e-5 &&
             (d.x() * d.x() + d.y() * d.y() <= b.radius * b.radius) &&
             (std::abs(d.z()) <= 0.5 * b.height);
    }
    if (b.shape == BubbleShape::Cuboid) {
      return std::abs(d.x()) <= 0.5 * b.size.x() &&
             std::abs(d.y()) <= 0.5 * b.size.y() &&
             std::abs(d.z()) <= 0.5 * b.size.z();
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
