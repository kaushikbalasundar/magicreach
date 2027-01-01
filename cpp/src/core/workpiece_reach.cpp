#include "magicreach/core/workpiece_reach.hpp"

#include "magicreach/core/velocity_polytope.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <numeric>
#include <random>
#include <sstream>
#include <stdexcept>
#include <thread>

namespace magicreach {

namespace {

Mat3 rpyToRot(const Vec3& rpy) {
  return (Eigen::AngleAxisd(rpy.z(), Vec3::UnitZ()) *
          Eigen::AngleAxisd(rpy.y(), Vec3::UnitY()) *
          Eigen::AngleAxisd(rpy.x(), Vec3::UnitX()))
      .toRotationMatrix();
}

void ensureConsistentGridWinding(WorkpieceMesh& mesh, const Vec3& desired_normal_hint) {
  for (auto& tri : mesh.triangles) {
    const Vec3& a = mesh.vertices[tri[0]];
    const Vec3& b = mesh.vertices[tri[1]];
    const Vec3& c = mesh.vertices[tri[2]];
    const Vec3 n = (b - a).cross(c - a);
    if (n.dot(desired_normal_hint) < 0.0) {
      std::swap(tri[1], tri[2]);
    }
  }
}

void decimateIfNeeded(WorkpieceMesh& mesh, size_t max_triangles = 3600) {
  if (mesh.triangles.size() <= max_triangles) return;
  const size_t stride = (mesh.triangles.size() + max_triangles - 1) / max_triangles;
  std::vector<std::array<uint32_t, 3>> kept;
  kept.reserve(max_triangles);
  for (size_t i = 0; i < mesh.triangles.size(); i += stride) {
    kept.push_back(mesh.triangles[i]);
  }
  mesh.triangles = std::move(kept);
}

void centerAndNormalizeMesh(WorkpieceMesh& mesh, std::string* note_out) {
  if (mesh.vertices.empty()) return;
  Vec3 lo = mesh.vertices.front();
  Vec3 hi = mesh.vertices.front();
  for (const auto& v : mesh.vertices) {
    lo = lo.cwiseMin(v);
    hi = hi.cwiseMax(v);
  }
  const Vec3 center = 0.5 * (lo + hi);
  const Vec3 extent = hi - lo;
  const double max_ext = extent.maxCoeff();
  const double auto_scale = (max_ext > 5.0) ? 0.001 : 1.0;
  for (auto& v : mesh.vertices) {
    v = (v - center) * auto_scale;
  }
  if (auto_scale < 1.0 && note_out) {
    *note_out = "Auto-scaled millimeter mesh (×0.001) to ROS meters.";
  }
}

WorkpieceMesh parseObj(const std::string& bytes, const std::string& name) {
  WorkpieceMesh mesh;
  mesh.name = name;
  std::istringstream iss(bytes);
  std::string line;
  while (std::getline(iss, line)) {
    if (line.empty() || line[0] == '#') continue;
    std::istringstream ls(line);
    std::string tok;
    ls >> tok;
    if (tok == "v") {
      double x = 0.0, y = 0.0, z = 0.0;
      if (ls >> x >> y >> z) {
        mesh.vertices.emplace_back(x, y, z);
      }
    } else if (tok == "f") {
      std::vector<uint32_t> face_idx;
      std::string vert_tok;
      while (ls >> vert_tok) {
        const auto slash = vert_tok.find('/');
        const std::string idx_str = slash == std::string::npos ? vert_tok : vert_tok.substr(0, slash);
        if (idx_str.empty()) continue;
        int idx = std::stoi(idx_str);
        if (idx < 0) idx = static_cast<int>(mesh.vertices.size()) + idx;
        else idx -= 1;
        if (idx >= 0 && static_cast<size_t>(idx) < mesh.vertices.size()) {
          face_idx.push_back(static_cast<uint32_t>(idx));
        }
      }
      for (size_t i = 1; i + 1 < face_idx.size(); ++i) {
        mesh.triangles.push_back({face_idx[0], face_idx[i], face_idx[i + 1]});
      }
    }
  }
  return mesh;
}

WorkpieceMesh parseAsciiStl(const std::string& bytes, const std::string& name) {
  WorkpieceMesh mesh;
  mesh.name = name;
  std::istringstream iss(bytes);
  std::string tok;
  std::array<uint32_t, 3> tri{};
  int vcount = 0;
  while (iss >> tok) {
    if (tok == "vertex") {
      double x = 0.0, y = 0.0, z = 0.0;
      if (iss >> x >> y >> z) {
        tri[static_cast<size_t>(vcount++)] = static_cast<uint32_t>(mesh.vertices.size());
        mesh.vertices.emplace_back(x, y, z);
        if (vcount == 3) {
          mesh.triangles.push_back(tri);
          vcount = 0;
        }
      }
    }
  }
  return mesh;
}

WorkpieceMesh parseBinaryStl(const std::string& bytes, const std::string& name) {
  WorkpieceMesh mesh;
  mesh.name = name;
  if (bytes.size() < 84) return mesh;
  uint32_t num_tris = 0;
  std::memcpy(&num_tris, bytes.data() + 80, sizeof(uint32_t));
  const size_t expected = 84u + static_cast<size_t>(num_tris) * 50u;
  if (bytes.size() < expected || num_tris == 0 || num_tris > 2000000u) return mesh;

  mesh.vertices.reserve(static_cast<size_t>(num_tris) * 3u);
  mesh.triangles.reserve(num_tris);
  for (uint32_t i = 0; i < num_tris; ++i) {
    const char* p = bytes.data() + 84u + static_cast<size_t>(i) * 50u + 12u;
    std::array<uint32_t, 3> tri{};
    for (int v = 0; v < 3; ++v) {
      float xyz[3]{};
      std::memcpy(xyz, p + v * 12, 12);
      tri[static_cast<size_t>(v)] = static_cast<uint32_t>(mesh.vertices.size());
      mesh.vertices.emplace_back(static_cast<double>(xyz[0]),
                                 static_cast<double>(xyz[1]),
                                 static_cast<double>(xyz[2]));
    }
    mesh.triangles.push_back(tri);
  }
  return mesh;
}

}  // namespace

WorkpieceMesh buildWorkpiecePreset(const std::string& preset_id) {
  WorkpieceMesh mesh;

  if (preset_id == "l-bracket") {
    mesh.name = "L-Bracket";
    const int nu = 10;
    const int nw = 10;
    const double width = 0.34;
    const double base_len = 0.28;
    const double wall_h = 0.26;
    const double fillet = 0.04;

    // Profile along u: horizontal flange -> smooth fillet -> vertical flange
    auto profile = [&](double u) -> std::pair<double, double> {
      if (u < 0.44) {
        const double t = u / 0.44;
        return {(1.0 - t) * (base_len - fillet) + t * 0.0, 0.0};
      }
      if (u < 0.56) {
        const double t = (u - 0.44) / 0.12;
        const double ang = -kPi * 0.5 + t * (-kPi * 0.5);
        return {-fillet * (1.0 - std::cos(t * kPi * 0.5)),
                fillet * (1.0 - std::sin((1.0 - t) * kPi * 0.5))};
        (void)ang;
      }
      const double t = (u - 0.56) / 0.44;
      return {-fillet, fillet + t * (wall_h - fillet)};
    };

    for (int iu = 0; iu <= nu; ++iu) {
      const double u = static_cast<double>(iu) / nu;
      const auto [px, pz] = profile(u);
      for (int iw = 0; iw <= nw; ++iw) {
        const double y = (static_cast<double>(iw) / nw - 0.5) * width;
        mesh.vertices.emplace_back(px - 0.08, y, pz - 0.10);
      }
    }
    const int stride = nw + 1;
    for (int iu = 0; iu < nu; ++iu) {
      for (int iw = 0; iw < nw; ++iw) {
        const uint32_t a = static_cast<uint32_t>(iu * stride + iw);
        const uint32_t b = a + 1;
        const uint32_t c = static_cast<uint32_t>((iu + 1) * stride + iw);
        const uint32_t d = c + 1;
        mesh.triangles.push_back({a, c, b});
        mesh.triangles.push_back({b, c, d});
      }
    }
    // Orient outward normals generally toward (+X, 0, +Z) so tool approaches down & from front
    ensureConsistentGridWinding(mesh, Vec3(0.7, 0.0, 0.7).normalized());
    return mesh;
  }

  if (preset_id == "dome") {
    mesh.name = "Scan Dome";
    const int n_lat = 10;
    const int n_lon = 24;
    const double radius = 0.22;
    const double max_theta = 72.0 * kDeg2Rad;

    mesh.vertices.emplace_back(0.0, 0.0, radius);
    for (int il = 1; il <= n_lat; ++il) {
      const double theta = (static_cast<double>(il) / n_lat) * max_theta;
      const double st = std::sin(theta);
      const double ct = std::cos(theta);
      for (int ip = 0; ip < n_lon; ++ip) {
        const double phi = (static_cast<double>(ip) / n_lon) * 2.0 * kPi;
        mesh.vertices.emplace_back(radius * st * std::cos(phi),
                                   radius * st * std::sin(phi),
                                   radius * ct - 0.08);
      }
    }
    for (int ip = 0; ip < n_lon; ++ip) {
      const uint32_t a = 0;
      const uint32_t b = static_cast<uint32_t>(1 + ip);
      const uint32_t c = static_cast<uint32_t>(1 + ((ip + 1) % n_lon));
      mesh.triangles.push_back({a, b, c});
    }
    for (int il = 0; il + 1 < n_lat; ++il) {
      const uint32_t row0 = static_cast<uint32_t>(1 + il * n_lon);
      const uint32_t row1 = static_cast<uint32_t>(1 + (il + 1) * n_lon);
      for (int ip = 0; ip < n_lon; ++ip) {
        const uint32_t next = static_cast<uint32_t>((ip + 1) % n_lon);
        mesh.triangles.push_back({row0 + static_cast<uint32_t>(ip), row1 + static_cast<uint32_t>(ip),
                                  row0 + next});
        mesh.triangles.push_back({row0 + next, row1 + static_cast<uint32_t>(ip), row1 + next});
      }
    }
    return mesh;
  }

  // Default: curved-panel (automotive door/hood style double-curved sheet)
  mesh.name = "Curved Panel";
  const int nx = 14;
  const int ny = 14;
  const double lx = 0.36;
  const double ly = 0.42;
  for (int ix = 0; ix <= nx; ++ix) {
    const double u = static_cast<double>(ix) / nx - 0.5;
    for (int iy = 0; iy <= ny; ++iy) {
      const double v = static_cast<double>(iy) / ny - 0.5;
      const double x = u * lx;
      const double y = v * ly;
      const double z = 0.065 * std::cos(u * kPi * 1.15) * std::cos(v * kPi * 0.95) +
                       0.025 * std::sin(v * kPi * 1.6);
      mesh.vertices.emplace_back(x, y, z);
    }
  }
  const int stride = ny + 1;
  for (int ix = 0; ix < nx; ++ix) {
    for (int iy = 0; iy < ny; ++iy) {
      const uint32_t a = static_cast<uint32_t>(ix * stride + iy);
      const uint32_t b = a + 1;
      const uint32_t c = static_cast<uint32_t>((ix + 1) * stride + iy);
      const uint32_t d = c + 1;
      mesh.triangles.push_back({a, c, b});
      mesh.triangles.push_back({b, c, d});
    }
  }
  ensureConsistentGridWinding(mesh, Vec3::UnitZ());
  return mesh;
}

WorkpieceMesh parseWorkpieceMesh(
    const std::string& bytes, const std::string& filename, std::string* note_out) {
  if (bytes.empty()) {
    throw std::invalid_argument("Empty workpiece mesh payload");
  }
  std::string lower_name = filename;
  std::transform(lower_name.begin(), lower_name.end(), lower_name.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

  WorkpieceMesh mesh;
  if (lower_name.ends_with(".obj")) {
    mesh = parseObj(bytes, filename.empty() ? "Uploaded OBJ" : filename);
  } else {
    // Auto-detect Binary vs ASCII STL
    bool is_binary = false;
    if (bytes.size() >= 84) {
      uint32_t tri_cnt = 0;
      std::memcpy(&tri_cnt, bytes.data() + 80, sizeof(uint32_t));
      if (84u + static_cast<size_t>(tri_cnt) * 50u == bytes.size()) {
        is_binary = true;
      }
    }
    mesh = is_binary ? parseBinaryStl(bytes, filename.empty() ? "Uploaded STL" : filename)
                     : parseAsciiStl(bytes, filename.empty() ? "Uploaded STL" : filename);
    if (mesh.triangles.empty() && !is_binary) {
      mesh = parseObj(bytes, filename.empty() ? "Uploaded Mesh" : filename);
    }
  }

  if (mesh.vertices.empty() || mesh.triangles.empty()) {
    throw std::runtime_error("Failed to parse triangles from workpiece mesh: " + filename);
  }
  decimateIfNeeded(mesh, 3600);
  centerAndNormalizeMesh(mesh, note_out);
  return mesh;
}

std::array<float, 3> reachScoreToRgb(double score, bool reachable) {
  if (!reachable || score <= 0.01) {
    return {0.93f, 0.24f, 0.26f};  // Vivid red
  }
  const double s = std::clamp(score, 0.0, 1.0);
  auto lerp3 = [](const std::array<float, 3>& a, const std::array<float, 3>& b, double t) {
    const float f = static_cast<float>(std::clamp(t, 0.0, 1.0));
    return std::array<float, 3>{a[0] + (b[0] - a[0]) * f,
                                a[1] + (b[1] - a[1]) * f,
                                a[2] + (b[2] - a[2]) * f};
  };
  const std::array<float, 3> red{0.93f, 0.27f, 0.27f};
  const std::array<float, 3> amber{0.96f, 0.62f, 0.06f};
  const std::array<float, 3> emerald{0.08f, 0.78f, 0.45f};
  const std::array<float, 3> cyan{0.13f, 0.83f, 0.93f};
  if (s < 0.45) return lerp3(red, amber, s / 0.45);
  if (s < 0.82) return lerp3(amber, emerald, (s - 0.45) / 0.37);
  return lerp3(emerald, cyan, (s - 0.82) / 0.18);
}

WorkpieceReachResult analyzeWorkpieceReach(
    const IKinematicsModel& model,
    const IIkSolver& ik_solver,
    const ICollisionChecker& collision,
    const MountConfig& mount,
    const TaskConstraints& task,
    const WorkpieceReachSpec& spec) {
  (void)collision;
  const auto t0 = std::chrono::steady_clock::now();

  WorkpieceReachResult result;
  WorkpieceMesh base_mesh;
  if (!spec.custom_mesh_bytes.empty()) {
    base_mesh = parseWorkpieceMesh(spec.custom_mesh_bytes, spec.filename, &result.note);
  } else {
    base_mesh = buildWorkpiecePreset(spec.preset_id);
  }

  // Transform mesh into world frame
  const Mat3 R = rpyToRot(spec.rpy);
  const double sc = std::clamp(spec.scale, 0.2, 5.0);
  result.transformed_mesh.name = base_mesh.name;
  result.transformed_mesh.triangles = base_mesh.triangles;
  result.transformed_mesh.vertices.reserve(base_mesh.vertices.size());
  for (const auto& v : base_mesh.vertices) {
    result.transformed_mesh.vertices.push_back(spec.position + R * (v * sc));
  }

  // Build area-weighted triangle CDF for uniform surface sampling
  const auto& verts = result.transformed_mesh.vertices;
  const auto& tris = result.transformed_mesh.triangles;
  if (tris.empty()) return result;

  std::vector<double> cdf(tris.size(), 0.0);
  std::vector<Vec3> tri_normals(tris.size(), Vec3::UnitZ());
  double total_area = 0.0;
  for (size_t i = 0; i < tris.size(); ++i) {
    const Vec3& a = verts[tris[i][0]];
    const Vec3& b = verts[tris[i][1]];
    const Vec3& c = verts[tris[i][2]];
    const Vec3 cross = (b - a).cross(c - a);
    const double area = 0.5 * cross.norm();
    if (area > 1e-10) {
      tri_normals[i] = cross / (2.0 * area);
      total_area += area;
    }
    cdf[i] = total_area;
  }
  if (total_area <= 1e-10) return result;

  const int n_targets = std::clamp(spec.target_count, 24, 300);
  std::mt19937 rng(42u);
  std::uniform_real_distribution<double> u01(0.0, 1.0);

  std::vector<std::pair<Vec3, Vec3>> sampled_poses;
  sampled_poses.reserve(static_cast<size_t>(n_targets));
  for (int k = 0; k < n_targets; ++k) {
    const double target_a = (static_cast<double>(k) + 0.5) / n_targets * total_area;
    auto it = std::lower_bound(cdf.begin(), cdf.end(), target_a);
    const size_t ti = static_cast<size_t>(std::min<ptrdiff_t>(it - cdf.begin(), static_cast<ptrdiff_t>(tris.size()) - 1));
    const Vec3& a = verts[tris[ti][0]];
    const Vec3& b = verts[tris[ti][1]];
    const Vec3& c = verts[tris[ti][2]];
    double r1 = std::sqrt(u01(rng));
    double r2 = u01(rng);
    const Vec3 p = (1.0 - r1) * a + r1 * (1.0 - r2) * b + r1 * r2 * c;
    sampled_poses.emplace_back(p, tri_normals[ti]);
  }

  // Evaluate surface target poses in parallel with worker-cloned TRAC-IK solvers
  const auto& meta = model.metadata();
  const bool payload_over_rated = (meta.payload_kg > 0.0 && task.payload_kg > meta.payload_kg + 1e-6);
  const double torque_limit = 1.0 / std::max(1.0, task.torque_safety_factor);
  const double max_tilt = std::min(task.approach.max_tilt_deg, 20.0);
  const double pos_tol = std::max(0.012, meta.max_reach_m * 0.015);
  const double manip_ref = std::max(model.computeManipulability(model.computeForwardKinematics(model.homeAngles(), mount)).yoshikawa * 1.4, 0.01);

  result.targets.resize(sampled_poses.size());
  const unsigned int hw = std::thread::hardware_concurrency();
  const size_t num_workers = std::clamp<size_t>(hw == 0 ? 4 : hw, 1, 8);
  std::atomic<size_t> next_idx{0};

  auto worker_fn = [&]() {
    auto local_ik = ik_solver.createWorkerClone();
    while (true) {
      const size_t i = next_idx.fetch_add(1, std::memory_order_relaxed);
      if (i >= sampled_poses.size()) break;

      const auto& [p, n_out] = sampled_poses[i];
      WorkpieceTargetResult tr;
      tr.position = p;
      tr.normal = n_out;

      if (payload_over_rated) {
        tr.failure_reason = "Payload exceeds rated max";
        result.targets[i] = std::move(tr);
        continue;
      }

      IkRequest req;
      req.target_position = p;
      ApproachConstraint app;
      app.mode = ApproachMode::Custom;
      app.axis = -n_out;  // Tool Z opposes outward surface normal (ros-industrial/reach convention)
      app.max_tilt_deg = max_tilt;
      req.approach = app;
      req.mount = mount;
      req.obstacles = task.obstacles;
      req.payload_kg = task.payload_kg;
      req.min_clearance_m = task.min_clearance_m;
      req.position_tolerance_m = pos_tol;
      req.timeout_sec = 0.0025;
      req.multi_start = true;
      req.strategy = IkSolveStrategy::Speed;

      const auto sol = local_ik->solve(req);
      const bool pos_ok = sol.position_error_m <= pos_tol * 1.5;
      const bool app_ok = sol.orientation_error_deg <= max_tilt + 3.0;
      const bool col_ok = sol.collision.collision_free;
      const bool tau_ok = sol.max_torque_ratio <= torque_limit;
      const double jmargin = model.minJointMargin(sol.joint_angles);
      const auto vel = computeVelocityCapabilities(model, sol.fk, task.max_linear_speed_ms, task.max_angular_speed_deg_s);

      tr.reachable = pos_ok && app_ok;
      tr.clearance_m = sol.collision.min_clearance_m;
      tr.manipulability = sol.ellipsoid.yoshikawa;
      if (tr.reachable) {
        tr.joint_angles = sol.joint_angles;
      }

      if (!pos_ok) {
        tr.failure_reason = "Out of reach";
      } else if (!app_ok) {
        tr.failure_reason = "Normal orientation unreachable";
      } else if (!col_ok) {
        tr.failure_reason = sol.collision.colliding_object;
      } else if (!tau_ok) {
        tr.failure_reason = "Torque limit exceeded";
      } else if (!vel.feasible) {
        tr.failure_reason = "Velocity limit exceeded";
      } else {
        tr.feasible = true;
        const double manip_norm = std::min(1.0, std::cbrt(std::max(0.0, sol.ellipsoid.yoshikawa / manip_ref)));
        const double jpen = std::clamp(jmargin / 0.15, 0.0, 1.0);
        const double clr_sc = task.obstacles.empty()
                                  ? 1.0
                                  : std::clamp(sol.collision.min_clearance_m /
                                                   std::max(0.08, task.min_clearance_m * 2.0 + 0.06),
                                               0.0, 1.0);
        const double tau_sc = std::clamp(1.0 - sol.max_torque_ratio * 0.7, 0.1, 1.0);
        tr.reach_score = std::clamp(std::pow(std::max(1e-4, manip_norm) *
                                                 std::max(0.1, sol.ellipsoid.isotropy) *
                                                 std::max(0.05, jpen) *
                                                 std::max(0.05, clr_sc) *
                                                 tau_sc,
                                             0.25),
                                    0.0, 1.0);
      }

      result.targets[i] = std::move(tr);
    }
  };

  std::vector<std::thread> threads;
  threads.reserve(num_workers);
  for (size_t w = 0; w < num_workers; ++w) {
    threads.emplace_back(worker_fn);
  }
  for (auto& t : threads) t.join();

  // Summary metrics
  result.target_count = static_cast<int>(result.targets.size());
  double sum_score = 0.0;
  double sum_clr = 0.0;
  int clr_cnt = 0;
  for (const auto& t : result.targets) {
    if (t.reachable) result.reachable_count++;
    if (t.feasible) {
      result.feasible_count++;
      sum_score += t.reach_score;
      sum_clr += t.clearance_m;
      clr_cnt++;
    }
  }
  result.coverage_pct = result.target_count > 0 ? (100.0 * result.feasible_count) / result.target_count : 0.0;
  result.mean_reach_score = result.feasible_count > 0 ? sum_score / result.feasible_count : 0.0;
  result.mean_clearance_m = clr_cnt > 0 ? sum_clr / clr_cnt : 0.0;

  // Project target scores onto every mesh vertex via inverse-distance weighting (k=6 nearest)
  const size_t nv = verts.size();
  result.vertex_scores.resize(nv, 0.0);
  result.vertex_colors.resize(nv, {0.93f, 0.24f, 0.26f});

  constexpr size_t kNeighbors = 6;
  std::vector<std::pair<double, size_t>> dists(result.targets.size());
  for (size_t vi = 0; vi < nv; ++vi) {
    const Vec3& vp = verts[vi];
    for (size_t ti = 0; ti < result.targets.size(); ++ti) {
      dists[ti] = {(vp - result.targets[ti].position).squaredNorm(), ti};
    }
    const size_t k = std::min(kNeighbors, dists.size());
    std::partial_sort(dists.begin(), dists.begin() + static_cast<ptrdiff_t>(k), dists.end(),
                      [](const auto& a, const auto& b) { return a.first < b.first; });
    double wsum = 0.0;
    double ssum = 0.0;
    double rsum = 0.0;
    for (size_t j = 0; j < k; ++j) {
      const double w = 1.0 / (dists[j].first + 1e-4);
      wsum += w;
      ssum += w * result.targets[dists[j].second].reach_score;
      rsum += w * (result.targets[dists[j].second].reachable ? 1.0 : 0.0);
    }
    const double score = wsum > 0.0 ? ssum / wsum : 0.0;
    const bool any_reach = wsum > 0.0 && (rsum / wsum) >= 0.25;
    result.vertex_scores[vi] = score;
    result.vertex_colors[vi] = reachScoreToRgb(score, any_reach);
  }

  const auto t1 = std::chrono::steady_clock::now();
  result.compute_time_ms = static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count());
  return result;
}

}  // namespace magicreach
