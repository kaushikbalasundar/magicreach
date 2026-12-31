#include "magicreach/core/volume_solver.hpp"

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <iomanip>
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
    double threshold_pct) {
  TriangleMesh mesh;
  if (samples.size() < 12) return mesh;

  Vec3 bmin = Vec3::Constant(1e9);
  Vec3 bmax = Vec3::Constant(-1e9);
  for (const auto& s : samples) {
    bmin = bmin.cwiseMin(s.position);
    bmax = bmax.cwiseMax(s.position);
  }
  const Vec3 span = bmax - bmin;
  const double max_span = std::max({span.x(), span.y(), span.z(), 0.25});
  const int res = 22;
  const double h = std::max(0.03, max_span / (res - 5));
  const Vec3 origin = bmin - Vec3::Constant(2.0 * h);

  const int nx = std::clamp(static_cast<int>(std::ceil(span.x() / h)) + 5, 8, 28);
  const int ny = std::clamp(static_cast<int>(std::ceil(span.y() / h)) + 5, 8, 28);
  const int nz = std::clamp(static_cast<int>(std::ceil(span.z() / h)) + 5, 8, 28);
  const auto idx = [&](int x, int y, int z) -> size_t {
    return static_cast<size_t>((x * ny + y) * nz + z);
  };

  const size_t total = static_cast<size_t>(nx * ny * nz);
  std::vector<float> tot_w(total, 0.0f);
  std::vector<float> use_w(total, 0.0f);
  const double inv2sig2 = 1.0 / (2.0 * (1.25 * h) * (1.25 * h));

  // Gaussian KDE splat into 3D scalar field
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
          if (s.useful) use_w[k] += w;
        }
      }
    }
  }

  // Signed density field: positive inside feasible region (rho >= threshold)
  const double iso = std::clamp(threshold_pct, 0.0, 100.0) / 100.0;
  const float min_occ = 0.08f;
  std::vector<float> field(total, -1.0f);
  int inside_voxels = 0;

  for (size_t k = 0; k < total; ++k) {
    if (tot_w[k] < min_occ) {
      field[k] = -1.0f;
      continue;
    }
    const double rho = static_cast<double>(use_w[k]) / static_cast<double>(tot_w[k]);
    if (iso <= 0.001) {
      field[k] = (use_w[k] > 0.02f) ? (tot_w[k] - min_occ) : -0.5f;
    } else if (iso >= 0.999) {
      field[k] = static_cast<float>(rho - 0.985);
    } else {
      field[k] = static_cast<float>(rho - iso);
    }
    if (field[k] >= 0.0f) inside_voxels++;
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
  }

  return mesh;
}

SolvedWorkspaceVolume solveUsefulWorkspaceVolume(
    std::span<const WorkspaceSample> samples,
    const RobotMetadata& robot,
    const MountConfig& /*mount*/,
    double threshold_pct,
    BubbleShape active_shape) {
  SolvedWorkspaceVolume out;
  out.threshold_pct = std::clamp(threshold_pct, 0.0, 100.0);
  out.active_shape = active_shape;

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

  // 1. Freeform Iso-Surface
  out.iso_surface = buildFreeformIsoSurface(samples, out.threshold_pct);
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

  // 3. PCA Inscribed Ellipsoid
  Mat3 cov = Mat3::Zero();
  for (const auto* s : useful_pts) {
    const Vec3 d = s->position - centroid;
    cov += d * d.transpose();
  }
  cov /= static_cast<double>(useful_pts.size());
  Eigen::SelfAdjointEigenSolver<Mat3> es(cov);
  std::array<Vec3, 3> pca_axes;
  Vec3 pca_std;
  for (int i = 0; i < 3; ++i) {
    pca_axes[i] = es.eigenvectors().col(2 - i).normalized();
    pca_std[i] = std::max(0.04, std::sqrt(std::max(1e-5, es.eigenvalues()[2 - i])));
  }

  double best_es = 0.0, best_epct = 0.0;
  int best_ecnt = 0;
  for (int k = 1; k <= 24; ++k) {
    const double sc = 3.2 * (static_cast<double>(k) / 24.0);
    const Vec3 rad = pca_std * sc;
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
  ell.radii = pca_std * best_es;
  ell.volume_liters = (4.0 / 3.0) * kPi * ell.radii.x() * ell.radii.y() * ell.radii.z() * 1000.0;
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
    const auto m = buildFreeformIsoSurface(samples, t);
    out.volume_curve.emplace_back(t, m.volume_liters);
  }

  return out;
}

}  // namespace magicreach
