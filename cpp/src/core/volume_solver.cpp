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

}  // namespace

TriangleMesh buildFreeformIsoSurface(
    std::span<const WorkspaceSample> samples,
    double threshold_pct,
    const MountConfig* mount,
    double base_keepout_r,
    double base_keepout_h) {
  TriangleMesh mesh;
  if (samples.size() < 12) return mesh;

  Vec3 bmin = Vec3::Constant(1e9);
  Vec3 bmax = Vec3::Constant(-1e9);
  Vec3 use_min = Vec3::Constant(1e9);
  Vec3 use_max = Vec3::Constant(-1e9);
  std::vector<Vec3> useful_positions;
  useful_positions.reserve(samples.size());
  for (const auto& s : samples) {
    bmin = bmin.cwiseMin(s.position);
    bmax = bmax.cwiseMax(s.position);
    if (s.useful) {
      use_min = use_min.cwiseMin(s.position);
      use_max = use_max.cwiseMax(s.position);
      useful_positions.push_back(s.position);
    }
  }
  if (useful_positions.size() < 4) return mesh;

  const Vec3 span = bmax - bmin;
  const double max_span = std::max({span.x(), span.y(), span.z(), 0.25});
  const int res = 26;
  const double h = std::max(0.025, max_span / (res - 4));
  const Vec3 origin = bmin - Vec3::Constant(2.0 * h);

  const int nx = std::clamp(static_cast<int>(std::ceil(span.x() / h)) + 5, 10, 32);
  const int ny = std::clamp(static_cast<int>(std::ceil(span.y() / h)) + 5, 10, 32);
  const int nz = std::clamp(static_cast<int>(std::ceil(span.z() / h)) + 5, 10, 32);
  const auto idx = [&](int x, int y, int z) -> size_t {
    return static_cast<size_t>((x * ny + y) * nz + z);
  };

  const size_t total = static_cast<size_t>(nx * ny * nz);
  std::vector<float> tot_w(total, 0.0f);
  std::vector<float> use_w(total, 0.0f);
  std::vector<float> min_use_d2(total, 1e9f);
  const double sigma = 0.85 * h;
  const double inv2sig2 = 1.0 / (2.0 * sigma * sigma);
  const float max_support_d2 = static_cast<float>((0.95 * h) * (0.95 * h));

  // Tighter Gaussian KDE splat with exact nearest-useful-sample support distance
  for (const auto& s : samples) {
    const int gx = static_cast<int>(std::round((s.position.x() - origin.x()) / h));
    const int gy = static_cast<int>(std::round((s.position.y() - origin.y()) / h));
    const int gz = static_cast<int>(std::round((s.position.z() - origin.z()) / h));
    for (int dx = -2; dx <= 2; ++dx) {
      const int ix = gx + dx;
      if (ix < 1 || ix >= nx - 1) continue;
      for (int dy = -2; dy <= 2; ++dy) {
        const int iy = gy + dy;
        if (iy < 1 || iy >= ny - 1) continue;
        for (int dz = -2; dz <= 2; ++dz) {
          const int iz = gz + dz;
          if (iz < 1 || iz >= nz - 1) continue;
          const Vec3 gp(origin.x() + ix * h, origin.y() + iy * h, origin.z() + iz * h);
          const double d2 = (gp - s.position).squaredNorm();
          const float w = static_cast<float>(std::exp(-d2 * inv2sig2));
          const size_t k = idx(ix, iy, iz);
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

  // Signed density field with strict physical-reach support, base housing keep-out & Bayesian shrinkage
  // Prevents isolated outer-fringe samples from claiming 90-100% density or bridging across the robot base.
  const double iso = std::clamp(threshold_pct, 0.0, 100.0) / 100.0;
  const float min_occ = (iso >= 0.75) ? 0.45f : 0.20f;
  const double prior_w = (iso > 0.01) ? 0.22 : 0.0;
  std::vector<float> field(total, -1.0f);
  int inside_voxels = 0;

  const Isometry3 T_base_world =
      (mount != nullptr) ? mount->worldToBase().inverse() : Isometry3::Identity();
  const bool carve_base = (mount != nullptr && base_keepout_r > 1e-3 && base_keepout_h > 1e-3);

  for (int ix = 0; ix < nx; ++ix) {
    for (int iy = 0; iy < ny; ++iy) {
      for (int iz = 0; iz < nz; ++iz) {
        const size_t k = idx(ix, iy, iz);
        if (carve_base) {
          const Vec3 gp_world(origin.x() + ix * h, origin.y() + iy * h, origin.z() + iz * h);
          const Vec3 p_base = T_base_world * gp_world;
          const double r_xy = std::hypot(p_base.x(), p_base.y());
          // Physical robot base housing & pedestal column keep-out so envelope never swallows the base
          if (r_xy < base_keepout_r && p_base.z() >= -0.15 && p_base.z() <= base_keepout_h) {
            field[k] = -1.0f;
            continue;
          }
        }
        // Must be directly supported by an actual feasible sample within 0.95*h AND meet density support
        if (tot_w[k] < min_occ || min_use_d2[k] > max_support_d2) {
          field[k] = -1.0f;
          continue;
        }
        const double rho_raw = static_cast<double>(use_w[k]) / static_cast<double>(tot_w[k]);
        const double rho = static_cast<double>(use_w[k]) / (static_cast<double>(tot_w[k]) + prior_w);
        if (iso <= 0.001) {
          field[k] = (use_w[k] > 0.04f) ? (tot_w[k] - min_occ) : -0.5f;
        } else if (iso >= 0.999) {
          field[k] = (tot_w[k] >= 0.75f && rho_raw >= 0.985) ? static_cast<float>(rho_raw - 0.985) : -0.5f;
        } else {
          field[k] = static_cast<float>(rho - iso);
        }
        if (field[k] >= 0.0f) inside_voxels++;
      }
    }
  }

  mesh.volume_liters = static_cast<double>(inside_voxels) * h * h * h * 1000.0;
  if (inside_voxels == 0) return mesh;

  // Dual Surface Nets: place 1 vertex per sign-changing cell and emit quads across sign-changing edges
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

  for (int x = 0; x < nx - 1; ++x) {
    for (int y = 0; y < ny - 1; ++y) {
      for (int z = 0; z < nz - 1; ++z) {
        float val[8];
        int mask = 0;
        for (int c = 0; c < 8; ++c) {
          val[c] = field[idx(x + kCorners[c][0], y + kCorners[c][1], z + kCorners[c][2])];
          if (val[c] >= 0.0f) mask |= (1 << c);
        }
        if (mask == 0 || mask == 255) continue;

        Vec3 avg = Vec3::Zero();
        int crossings = 0;
        for (const auto& e : kEdges) {
          const float v0 = val[e[0]];
          const float v1 = val[e[1]];
          if ((v0 >= 0.0f) == (v1 >= 0.0f)) continue;
          const double t = std::clamp(static_cast<double>(v0) / static_cast<double>(v0 - v1), 0.0, 1.0);
          const double px = kCorners[e[0]][0] + t * (kCorners[e[1]][0] - kCorners[e[0]][0]);
          const double py = kCorners[e[0]][1] + t * (kCorners[e[1]][1] - kCorners[e[0]][1]);
          const double pz = kCorners[e[0]][2] + t * (kCorners[e[1]][2] - kCorners[e[0]][2]);
          avg += Vec3(origin.x() + (x + px) * h,
                      origin.y() + (y + py) * h,
                      origin.z() + (z + pz) * h);
          crossings++;
        }
        if (crossings > 0) {
          cell_vert[idx(x, y, z)] = static_cast<int32_t>(mesh.vertices.size());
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

  for (int x = 1; x < nx - 1; ++x) {
    for (int y = 1; y < ny - 1; ++y) {
      for (int z = 1; z < nz - 1; ++z) {
        const float f0 = field[idx(x, y, z)];
        const bool in0 = f0 >= 0.0f;

        if (x + 1 < nx - 1 && (in0 != (field[idx(x + 1, y, z)] >= 0.0f))) {
          add_quad(cell_vert[idx(x, y - 1, z - 1)], cell_vert[idx(x, y, z - 1)],
                   cell_vert[idx(x, y, z)], cell_vert[idx(x, y - 1, z)], !in0);
        }
        if (y + 1 < ny - 1 && (in0 != (field[idx(x, y + 1, z)] >= 0.0f))) {
          add_quad(cell_vert[idx(x - 1, y, z - 1)], cell_vert[idx(x - 1, y, z)],
                   cell_vert[idx(x, y, z)], cell_vert[idx(x, y, z - 1)], !in0);
        }
        if (z + 1 < nz - 1 && (in0 != (field[idx(x, y, z + 1)] >= 0.0f))) {
          add_quad(cell_vert[idx(x - 1, y - 1, z)], cell_vert[idx(x, y - 1, z)],
                   cell_vert[idx(x, y, z)], cell_vert[idx(x - 1, y, z)], !in0);
        }
      }
    }
  }

  // 2 passes of Taubin smoothing (shrink + inflate) for organic smooth contours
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

    // Pull any boundary vertex strictly within physical reach of its nearest useful sample (<= 0.45 * h)
    const double max_v_dist = 0.45 * h;
    for (auto& v : mesh.vertices) {
      v = v.cwiseMax(use_min - Vec3::Constant(0.35 * h))
              .cwiseMin(use_max + Vec3::Constant(0.35 * h));
      double best_d2 = std::numeric_limits<double>::infinity();
      Vec3 nearest = v;
      for (const auto& up : useful_positions) {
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

namespace {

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
  const double joint_thresh_rad = 68.0 * kDeg2Rad;  // continuous joint-space proximity for 1-Branch

  // Spatial voxel acceleration grid so 4,200+ samples cluster in < 3 ms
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

    // 1. Greedy farthest-point sampling inside this continuous volume for good spatial coverage
    const size_t kTargetTourPts = std::min<size_t>(10, cl.size());
    std::vector<size_t> selected;
    selected.reserve(kTargetTourPts);

    // Start from sample closest to cluster centroid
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

    // 2. Order selected points by shortest joint-space path so robot transitions smoothly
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

  // Collect useful samples for centroid & PCA axes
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

  // 1. Freeform Iso-Surface (with base housing cavity carved cleanly)
  out.iso_surface = buildFreeformIsoSurface(
      samples, out.threshold_pct, &mount, base_keepout_r, base_keepout_h);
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

  // Helper to find largest scale of a parameterized region centered at centroid meeting threshold_pct
  auto eval_region = [&](auto inside_fn) -> std::pair<int, double> {
    int tot = 0, use = 0;
    for (const auto& s : samples) {
      if (inside_fn(s.position)) {
        tot++;
        if (s.useful) use++;
      }
    }
    const double pct = tot > 0 ? (100.0 * use) / tot : 0.0;
    return {tot, pct};
  };

  // 2. Inscribed Sphere
  double best_r = 0.0;
  double best_r_pct = 0.0;
  int best_r_cnt = 0;
  for (int k = 1; k <= 24; ++k) {
    const double r = (robot.max_reach_m * 0.95) * (static_cast<double>(k) / 24.0);
    auto [cnt, pct] = eval_region([&](const Vec3& p) { return (p - centroid).squaredNorm() <= r * r; });
    if (cnt >= 4 && pct >= out.threshold_pct - 1e-6) {
      best_r = r;
      best_r_pct = pct;
      best_r_cnt = cnt;
    }
  }
  SolvedBubble sphere;
  sphere.shape = BubbleShape::Sphere;
  sphere.label = "Inscribed Sphere";
  sphere.center = centroid;
  sphere.radius = best_r;
  sphere.volume_liters = (4.0 / 3.0) * kPi * best_r * best_r * best_r * 1000.0;
  sphere.achieved_reachability_pct = best_r_pct;
  sphere.sample_count = best_r_cnt;
  sphere.dimensions_label = best_r > 0.0 ? ("Ø " + fmtCm(2.0 * best_r) + " cm") : "No feasible core";

  // 3. PCA Inscribed Ellipsoid (bounded strictly by actual useful sample extent along each PCA axis)
  Mat3 cov = Mat3::Zero();
  for (const auto* s : useful_pts) {
    const Vec3 d = s->position - centroid;
    cov += d * d.transpose();
  }
  cov /= static_cast<double>(useful_pts.size());
  Eigen::SelfAdjointEigenSolver<Mat3> es(cov);
  std::array<Vec3, 3> pca_axes;
  Vec3 pca_std;
  Vec3 pca_max_ext = Vec3::Constant(0.05);
  for (int i = 0; i < 3; ++i) {
    pca_axes[i] = es.eigenvectors().col(2 - i).normalized();
    pca_std[i] = std::max(0.04, std::sqrt(std::max(1e-5, es.eigenvalues()[2 - i])));
  }
  for (const auto* s : useful_pts) {
    const Vec3 d = s->position - centroid;
    for (int i = 0; i < 3; ++i) {
      pca_max_ext[i] = std::max(pca_max_ext[i], std::abs(d.dot(pca_axes[i])));
    }
  }
  const double max_ell_scale = std::min({
      pca_max_ext.x() / pca_std.x(),
      pca_max_ext.y() / pca_std.y(),
      pca_max_ext.z() / pca_std.z(),
      2.15,
  });

  double best_es = 0.0, best_epct = 0.0;
  int best_ecnt = 0;
  for (int k = 1; k <= 24; ++k) {
    const double sc = max_ell_scale * (static_cast<double>(k) / 24.0);
    const Vec3 rad = (pca_std * sc).cwiseMin(pca_max_ext);
    auto [cnt, pct] = eval_region([&](const Vec3& p) {
      const Vec3 d = p - centroid;
      const double u = d.dot(pca_axes[0]) / rad.x();
      const double v = d.dot(pca_axes[1]) / rad.y();
      const double w = d.dot(pca_axes[2]) / rad.z();
      return u * u + v * v + w * w <= 1.0;
    });
    if (cnt >= 4 && pct >= out.threshold_pct - 1e-6) {
      best_es = sc;
      best_epct = pct;
      best_ecnt = cnt;
    }
  }
  SolvedBubble ell;
  ell.shape = BubbleShape::Ellipsoid;
  ell.label = "Inscribed Ellipsoid";
  ell.center = centroid;
  ell.axes = pca_axes;
  ell.radii = (pca_std * best_es).cwiseMin(pca_max_ext);
  ell.volume_liters = (4.0 / 3.0) * kPi * ell.radii.x() * ell.radii.y() * ell.radii.z() * 1000.0;
  if (organic.volume_liters > 0.0 && ell.volume_liters > organic.volume_liters) {
    const double shrink = std::cbrt(organic.volume_liters / ell.volume_liters);
    ell.radii *= shrink;
    ell.volume_liters = organic.volume_liters;
  }
  ell.achieved_reachability_pct = best_epct;
  ell.sample_count = best_ecnt;
  ell.dimensions_label = best_es > 0.0 ? fmtDim3(2.0 * ell.radii) : "No feasible core";

  // 4. Inscribed Vertical Cylinder
  double best_cr = 0.0, best_ch = 0.0, best_cpct = 0.0;
  int best_ccnt = 0;
  for (int k = 1; k <= 22; ++k) {
    const double sc = (robot.max_reach_m * 0.95) * (static_cast<double>(k) / 22.0);
    const double r = sc * 0.72;
    const double h_cyl = sc * 1.15;
    auto [cnt, pct] = eval_region([&](const Vec3& p) {
      const Vec3 d = p - centroid;
      return (d.x() * d.x() + d.y() * d.y() <= r * r) && (std::abs(d.z()) <= 0.5 * h_cyl);
    });
    if (cnt >= 4 && pct >= out.threshold_pct - 1e-6) {
      best_cr = r;
      best_ch = h_cyl;
      best_cpct = pct;
      best_ccnt = cnt;
    }
  }
  SolvedBubble cyl;
  cyl.shape = BubbleShape::Cylinder;
  cyl.label = "Inscribed Cylinder";
  cyl.center = centroid;
  cyl.radius = best_cr;
  cyl.height = best_ch;
  cyl.volume_liters = kPi * best_cr * best_cr * best_ch * 1000.0;
  cyl.achieved_reachability_pct = best_cpct;
  cyl.sample_count = best_ccnt;
  cyl.dimensions_label = best_cr > 0.0 ? ("Ø " + fmtCm(2.0 * best_cr) + " × " + fmtCm(best_ch) + " cm") : "No feasible core";

  // 5. Inscribed Axis-Aligned Cuboid
  Vec3 box_aspect = Vec3::Zero();
  for (const auto* s : useful_pts) {
    box_aspect = box_aspect.cwiseMax((s->position - centroid).cwiseAbs());
  }
  box_aspect = box_aspect.cwiseMax(Vec3::Constant(0.05)).normalized();

  Vec3 best_bs = Vec3::Zero();
  double best_bpct = 0.0;
  int best_bcnt = 0;
  for (int k = 1; k <= 24; ++k) {
    const Vec3 half = box_aspect * (robot.max_reach_m * 0.95 * (static_cast<double>(k) / 24.0));
    auto [cnt, pct] = eval_region([&](const Vec3& p) {
      const Vec3 d = (p - centroid).cwiseAbs();
      return d.x() <= half.x() && d.y() <= half.y() && d.z() <= half.z();
    });
    if (cnt >= 4 && pct >= out.threshold_pct - 1e-6) {
      best_bs = 2.0 * half;
      best_bpct = pct;
      best_bcnt = cnt;
    }
  }
  SolvedBubble cub;
  cub.shape = BubbleShape::Cuboid;
  cub.label = "Inscribed Cuboid";
  cub.center = centroid;
  cub.size = best_bs;
  cub.volume_liters = best_bs.x() * best_bs.y() * best_bs.z() * 1000.0;
  cub.achieved_reachability_pct = best_bpct;
  cub.sample_count = best_bcnt;
  cub.dimensions_label = best_bs.x() > 0.0 ? fmtDim3(best_bs) : "No feasible core";

  out.shapes = {organic, sphere, ell, cyl, cub};
  out.active = out.shapes[static_cast<size_t>(active_shape)];

  for (double t : {0.0, 20.0, 40.0, 60.0, 80.0, 90.0, 100.0}) {
    const auto m = buildFreeformIsoSurface(
        samples, t, &mount, base_keepout_r, base_keepout_h);
    out.volume_curve.emplace_back(t, m.volume_liters);
  }

  out.volume_tours = extractContinuousVolumeTours(
      useful_pts, robot.max_reach_m, std::max(0.1, organic.volume_liters), false);

  return out;
}

}  // namespace magicreach
