#include "magicreach/core/base_placement.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <numeric>
#include <thread>

namespace magicreach {

namespace {

struct TargetPose {
  Vec3 position;
  std::optional<Vec3> approach_axis;
};

Mat3 rpyToRot(const Vec3& rpy) {
  return (Eigen::AngleAxisd(rpy.z(), Vec3::UnitZ()) *
          Eigen::AngleAxisd(rpy.y(), Vec3::UnitY()) *
          Eigen::AngleAxisd(rpy.x(), Vec3::UnitX()))
      .toRotationMatrix();
}

bool baseCollidesWithObstacles(const Vec3& base_pos,
                               const std::vector<ObstacleBox>& obstacles,
                               double base_radius = 0.085) {
  for (const auto& obs : obstacles) {
    if (obs.kind == "table" || obs.kind == "ceiling") continue;
    const Vec3 lo = obs.center - 0.5 * obs.size;
    const Vec3 hi = obs.center + 0.5 * obs.size;
    const Vec3 clamped = base_pos.cwiseMax(lo).cwiseMin(hi);
    if ((clamped - base_pos).norm() < base_radius) return true;
  }
  return false;
}

std::vector<TargetPose> collectTargetPoses(
    const IKinematicsModel& model,
    const TaskConstraints& task,
    const WorkpieceReachResult* active_workpiece) {
  std::vector<TargetPose> poses;
  if (active_workpiece != nullptr && !active_workpiece->targets.empty()) {
    const size_t n = active_workpiece->targets.size();
    const size_t max_n = 36;
    const size_t stride = n > max_n ? (n + max_n - 1) / max_n : 1;
    for (size_t i = 0; i < n && poses.size() < max_n; i += stride) {
      const auto& t = active_workpiece->targets[i];
      poses.push_back({t.position, Vec3(-t.normal)});
    }
    return poses;
  }

  const double R = std::max(0.35, model.metadata().max_reach_m);
  TargetZone z = task.target_zone;
  if (z.shape == "none" || z.shape.empty()) {
    z.shape = "box";
    z.center = Vec3(R * 0.48, 0.0, R * 0.28);
    z.size = Vec3(R * 0.42, R * 0.42, R * 0.24);
    z.rpy = Vec3::Zero();
  }
  const Mat3 Rot = rpyToRot(z.rpy);
  const int nx = 3, ny = 3, nz = (z.shape == "surface") ? 1 : 2;
  const auto app = task.approach.targetAxis();
  for (int ix = 0; ix < nx; ++ix) {
    const double tx = (nx == 1) ? 0.0 : static_cast<double>(ix) / (nx - 1) - 0.5;
    for (int iy = 0; iy < ny; ++iy) {
      const double ty = (ny == 1) ? 0.0 : static_cast<double>(iy) / (ny - 1) - 0.5;
      for (int iz = 0; iz < nz; ++iz) {
        const double tz = (nz == 1) ? 0.0 : static_cast<double>(iz) / (nz - 1) - 0.5;
        const Vec3 loc(tx * z.size.x(), ty * z.size.y(), tz * z.size.z());
        if (z.shape == "cylinder" && std::hypot(loc.x(), loc.y()) > z.size.x() * 0.5 + 1e-6) {
          continue;
        }
        poses.push_back({z.center + Rot * loc, app});
      }
    }
  }
  return poses;
}

std::pair<double, double> evaluateExactMount(
    const IKinematicsModel& model,
    const IIkSolver& ik_solver,
    const ICollisionChecker& collision,
    const MountConfig& mount,
    const TaskConstraints& task,
    const std::vector<TargetPose>& poses,
    double torque_limit) {
  (void)collision;
  if (poses.empty()) return {0.0, 0.0};
  const auto& meta = model.metadata();
  if (meta.payload_kg > 0.0 && task.payload_kg > meta.payload_kg + 1e-6) return {0.0, 0.0};

  const double pos_tol = std::max(0.015, meta.max_reach_m * 0.018);
  const double manip_ref = std::max(
      model.computeManipulability(model.computeForwardKinematics(model.homeAngles(), mount)).yoshikawa * 1.4,
      0.01);

  std::atomic<size_t> next_i{0};
  std::atomic<int> feasible_cnt{0};
  std::atomic<double> score_sum{0.0};
  const unsigned int hw = std::thread::hardware_concurrency();
  const size_t n_workers = std::clamp<size_t>(hw == 0 ? 4 : hw, 1, 6);

  auto worker = [&]() {
    auto local_ik = ik_solver.createWorkerClone();
    double local_score = 0.0;
    int local_ok = 0;
    while (true) {
      const size_t i = next_i.fetch_add(1, std::memory_order_relaxed);
      if (i >= poses.size()) break;
      IkRequest req;
      req.target_position = poses[i].position;
      if (poses[i].approach_axis.has_value()) {
        ApproachConstraint app;
        app.mode = ApproachMode::Custom;
        app.axis = *poses[i].approach_axis;
        app.max_tilt_deg = std::min(task.approach.max_tilt_deg, 35.0);
        req.approach = app;
      }
      req.mount = mount;
      req.obstacles = task.obstacles;
      req.payload_kg = task.payload_kg;
      req.min_clearance_m = task.min_clearance_m;
      req.position_tolerance_m = pos_tol;
      req.timeout_sec = 0.0020;
      req.multi_start = true;
      req.strategy = IkSolveStrategy::Speed;

      const auto sol = local_ik->solve(req);
      const bool pos_ok = sol.position_error_m <= pos_tol * 1.5;
      const bool app_ok = !poses[i].approach_axis.has_value() ||
                          sol.orientation_error_deg <= std::min(task.approach.max_tilt_deg, 35.0) + 3.0;
      const bool col_ok = sol.collision.collision_free;
      const bool tau_ok = sol.max_torque_ratio <= torque_limit;
      if (pos_ok && app_ok && col_ok && tau_ok) {
        local_ok++;
        const double mn = std::min(1.0, std::cbrt(std::max(0.0, sol.ellipsoid.yoshikawa / manip_ref)));
        const double jm = std::clamp(model.minJointMargin(sol.joint_angles) / 0.15, 0.0, 1.0);
        local_score += std::clamp(mn * 0.55 + sol.ellipsoid.isotropy * 0.30 + jm * 0.15, 0.05, 1.0);
      }
    }
    feasible_cnt.fetch_add(local_ok, std::memory_order_relaxed);
    double prev = score_sum.load(std::memory_order_relaxed);
    while (!score_sum.compare_exchange_weak(prev, prev + local_score, std::memory_order_relaxed)) {
    }
  };

  std::vector<std::thread> threads;
  for (size_t w = 0; w < n_workers; ++w) threads.emplace_back(worker);
  for (auto& t : threads) t.join();

  const double cov = (100.0 * feasible_cnt.load()) / static_cast<double>(poses.size());
  const double mean_sc = feasible_cnt.load() > 0 ? score_sum.load() / feasible_cnt.load() : 0.0;
  return {cov, mean_sc};
}

}  // namespace

BasePlacementResult computeBasePlacementMap(
    const IKinematicsModel& model,
    const IIkSolver& ik_solver,
    const ICollisionChecker& collision,
    const MountConfig& current_mount,
    const TaskConstraints& task,
    double grid_extent_m,
    double cell_size_m,
    const WorkpieceReachResult* active_workpiece) {
  const auto t0 = std::chrono::steady_clock::now();

  BasePlacementResult result;
  const auto& meta = model.metadata();
  const double R = std::max(0.35, meta.max_reach_m);
  const double torque_limit = 1.0 / std::max(1.0, task.torque_safety_factor);
  const auto poses = collectTargetPoses(model, task, active_workpiece);
  if (poses.empty()) return result;

  Vec3 centroid = Vec3::Zero();
  for (const auto& tp : poses) centroid += tp.position;
  centroid /= static_cast<double>(poses.size());

  const double floor_z = current_mount.base_position.z();
  const double extent = grid_extent_m > 0.1 ? grid_extent_m : R * 1.15;
  constexpr int kGridN = 13;
  const double step = cell_size_m > 0.02 ? cell_size_m : (2.0 * extent) / (kGridN - 1);
  result.cell_size_m = step;

  // 1. RM4D-inspired J1-symmetry-reduced (r, dz) capability lookup slice along +X
  constexpr int kRBins = 16;
  constexpr int kZBins = 10;
  const double r_min = R * 0.08;
  const double r_max = R * 1.06;
  const double dz_min = -R * 0.35;
  const double dz_max = R * 1.05;
  const double dr = (r_max - r_min) / (kRBins - 1);
  const double dz_step = (dz_max - dz_min) / (kZBins - 1);

  MountConfig slice_mount;
  slice_mount.base_position = Vec3::Zero();
  slice_mount.base_rpy = Vec3::Zero();
  slice_mount.tcp_offset = current_mount.tcp_offset;
  slice_mount.tcp_rpy = current_mount.tcp_rpy;

  const double manip_ref = std::max(
      model.computeManipulability(model.computeForwardKinematics(model.homeAngles(), slice_mount)).yoshikawa * 1.4,
      0.01);

  struct LookupEntry {
    bool reachable{false};
    double score{0.0};
  };
  std::vector<LookupEntry> lut(kRBins * kZBins);

  const bool payload_over = (meta.payload_kg > 0.0 && task.payload_kg > meta.payload_kg + 1e-6);
  if (!payload_over) {
    std::atomic<int> next_bin{0};
    const unsigned int hw = std::thread::hardware_concurrency();
    const size_t n_workers = std::clamp<size_t>(hw == 0 ? 4 : hw, 1, 8);
    auto slice_worker = [&]() {
      auto local_ik = ik_solver.createWorkerClone();
      while (true) {
        const int idx = next_bin.fetch_add(1, std::memory_order_relaxed);
        if (idx >= kRBins * kZBins) break;
        const int ir = idx / kZBins;
        const int iz = idx % kZBins;
        const double r = r_min + ir * dr;
        const double dz = dz_min + iz * dz_step;

        IkRequest req;
        req.target_position = Vec3(r, 0.0, dz);
        if (task.approach.mode != ApproachMode::Any) {
          req.approach = task.approach;
        }
        req.mount = slice_mount;
        req.payload_kg = task.payload_kg;
        req.position_tolerance_m = std::max(0.02, R * 0.025);
        req.timeout_sec = 0.0014;
        req.multi_start = true;
        req.strategy = IkSolveStrategy::Speed;

        const auto sol = local_ik->solve(req);
        if (sol.position_error_m <= req.position_tolerance_m * 1.6 &&
            sol.max_torque_ratio <= torque_limit) {
          const double mn = std::min(1.0, std::cbrt(std::max(0.0, sol.ellipsoid.yoshikawa / manip_ref)));
          const double jm = std::clamp(model.minJointMargin(sol.joint_angles) / 0.15, 0.0, 1.0);
          lut[static_cast<size_t>(idx)] = {
              true, std::clamp(mn * 0.55 + sol.ellipsoid.isotropy * 0.30 + jm * 0.15, 0.05, 1.0)};
        }
      }
    };
    std::vector<std::thread> threads;
    for (size_t w = 0; w < n_workers; ++w) threads.emplace_back(slice_worker);
    for (auto& t : threads) t.join();
  }

  auto lookup_score = [&](double r, double dz) -> std::pair<bool, double> {
    if (r < r_min - 0.02 || r > r_max + 0.02 || dz < dz_min - 0.02 || dz > dz_max + 0.02) {
      return {false, 0.0};
    }
    const int ir = std::clamp(static_cast<int>(std::round((r - r_min) / dr)), 0, kRBins - 1);
    const int iz = std::clamp(static_cast<int>(std::round((dz - dz_min) / dz_step)), 0, kZBins - 1);
    const auto& e = lut[static_cast<size_t>(ir * kZBins + iz)];
    return {e.reachable, e.score};
  };

  // 2. Score 2D floor grid around target centroid using RM4D symmetry lookup
  const int nx = std::clamp(static_cast<int>(std::round(2.0 * extent / step)) + 1, 7, 17);
  result.cells.reserve(static_cast<size_t>(nx * nx));
  for (int ix = 0; ix < nx; ++ix) {
    const double bx = centroid.x() + (static_cast<double>(ix) - 0.5 * (nx - 1)) * step;
    for (int iy = 0; iy < nx; ++iy) {
      const double by = centroid.y() + (static_cast<double>(iy) - 0.5 * (nx - 1)) * step;
      BasePlacementCell cell;
      cell.x = bx;
      cell.y = by;
      cell.z = floor_z;
      cell.optimal_yaw_rad = std::atan2(centroid.y() - by, centroid.x() - bx);

      if (baseCollidesWithObstacles(Vec3(bx, by, floor_z + 0.12), task.obstacles)) {
        cell.valid = false;
        result.cells.push_back(cell);
        continue;
      }

      int ok_cnt = 0;
      double sc_sum = 0.0;
      for (const auto& tp : poses) {
        const double r = std::hypot(tp.position.x() - bx, tp.position.y() - by);
        const double dz = tp.position.z() - floor_z;
        const auto [ok, sc] = lookup_score(r, dz);
        if (ok) {
          ok_cnt++;
          sc_sum += sc;
        }
      }
      cell.coverage_pct = (100.0 * ok_cnt) / static_cast<double>(poses.size());
      cell.mean_reach_score = ok_cnt > 0 ? sc_sum / ok_cnt : 0.0;
      cell.valid = ok_cnt > 0;
      if (cell.valid) result.valid_cells++;
      result.cells.push_back(cell);
    }
  }
  result.total_cells = static_cast<int>(result.cells.size());

  // 3. Exact TRAC-IK + Coal + Pinocchio verification over top 6 cells + current mount
  std::vector<size_t> order(result.cells.size());
  std::iota(order.begin(), order.end(), 0);
  std::sort(order.begin(), order.end(), [&](size_t a, size_t b) {
    const double sa = result.cells[a].coverage_pct * 0.8 + result.cells[a].mean_reach_score * 20.0;
    const double sb = result.cells[b].coverage_pct * 0.8 + result.cells[b].mean_reach_score * 20.0;
    return sa > sb;
  });

  const auto [cur_cov, cur_sc] = evaluateExactMount(
      model, ik_solver, collision, current_mount, task, poses, torque_limit);
  (void)cur_sc;
  result.current_coverage_pct = cur_cov;
  result.best_position = current_mount.base_position;
  result.best_yaw_rad = current_mount.base_rpy.z();
  result.best_coverage_pct = cur_cov;
  result.best_score = cur_cov * 0.8 + cur_sc * 20.0;

  const size_t n_polish = std::min<size_t>(6, order.size());
  for (size_t k = 0; k < n_polish; ++k) {
    auto& cell = result.cells[order[k]];
    if (!cell.valid) continue;
    MountConfig cand = current_mount;
    cand.base_position = Vec3(cell.x, cell.y, cell.z);
    cand.base_rpy.z() = cell.optimal_yaw_rad;
    const auto [cov, msc] = evaluateExactMount(
        model, ik_solver, collision, cand, task, poses, torque_limit);
    cell.coverage_pct = cov;
    cell.mean_reach_score = msc;
    cell.valid = (cov > 0.0);
    const double combined = cov * 0.8 + msc * 20.0;
    if (combined > result.best_score) {
      result.best_score = combined;
      result.best_coverage_pct = cov;
      result.best_position = cand.base_position;
      result.best_yaw_rad = cell.optimal_yaw_rad;
    }
  }
  result.gain_pct = result.best_coverage_pct - result.current_coverage_pct;

  const auto t1 = std::chrono::steady_clock::now();
  result.compute_time_ms = static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count());
  return result;
}

}  // namespace magicreach
