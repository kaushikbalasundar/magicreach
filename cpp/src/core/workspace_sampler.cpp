#include "magicreach/core/workspace_sampler.hpp"

#include "magicreach/app/decision_brief.hpp"
#include "magicreach/core/axial_spin.hpp"
#include "magicreach/core/velocity_polytope.hpp"
#include "magicreach/core/volume_solver.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <mutex>
#include <queue>
#include <random>
#include <sstream>
#include <thread>
#include <tuple>
#include <unordered_map>
#include <unordered_set>

namespace magicreach {

namespace {

Mat3 targetZoneRotation(const Vec3& rpy) {
  return (Eigen::AngleAxisd(rpy.z(), Vec3::UnitZ()) *
          Eigen::AngleAxisd(rpy.y(), Vec3::UnitY()) *
          Eigen::AngleAxisd(rpy.x(), Vec3::UnitX()))
      .toRotationMatrix();
}

bool isPointInTargetZone(const Vec3& p, const TargetZone& z) {
  constexpr double eps = 1e-6;
  const Mat3 R = targetZoneRotation(z.rpy);
  const Vec3 loc = R.transpose() * (p - z.center);
  const double dx = std::abs(loc.x());
  const double dy = std::abs(loc.y());
  const double dz = std::abs(loc.z());
  if (z.shape == "cylinder") {
    const double r = z.size.x() * 0.5 + eps;
    return dx * dx + dy * dy <= r * r && dz <= z.size.z() * 0.5 + eps;
  }
  return dx <= z.size.x() * 0.5 + eps &&
         dy <= z.size.y() * 0.5 + eps &&
         dz <= z.size.z() * 0.5 + eps;
}

std::vector<Vec3> generateTargetGridPoints(const TargetZone& z,
                                           const std::array<int, 3>& dims) {
  if (z.shape == "none" || z.shape.empty()) return {};
  const int nx = std::max(1, dims[0]);
  const int ny = std::max(1, dims[1]);
  const int nz = (z.shape == "surface") ? 1 : std::max(1, dims[2]);
  const Mat3 R = targetZoneRotation(z.rpy);
  std::vector<Vec3> pts;
  pts.reserve(static_cast<size_t>(nx * ny * nz));

  for (int ix = 0; ix < nx; ++ix) {
    const double tx = (nx == 1) ? 0.0 : static_cast<double>(ix) / (nx - 1) - 0.5;
    for (int iy = 0; iy < ny; ++iy) {
      const double ty = (ny == 1) ? 0.0 : static_cast<double>(iy) / (ny - 1) - 0.5;
      for (int iz = 0; iz < nz; ++iz) {
        const double tz = (nz == 1) ? 0.0 : static_cast<double>(iz) / (nz - 1) - 0.5;
        const Vec3 loc(tx * z.size.x(), ty * z.size.y(), tz * z.size.z());
        if (z.shape == "cylinder") {
          if (std::hypot(loc.x(), loc.y()) > z.size.x() * 0.5 + 1e-6) continue;
        }
        pts.push_back(z.center + R * loc);
      }
    }
  }
  return pts;
}

struct VoxelKey {
  int x, y, z;
  bool operator==(const VoxelKey& o) const = default;
};

struct VoxelKeyHash {
  size_t operator()(const VoxelKey& k) const noexcept {
    size_t h = static_cast<size_t>(k.x) * 73856093u;
    h ^= static_cast<size_t>(k.y) * 19349663u;
    h ^= static_cast<size_t>(k.z) * 83492791u;
    return h;
  }
};

struct RawSample {
  Vec3 pos;
  Vec3 tool_axis;
  Eigen::VectorXd q;
  double manip{0.0};
  double isotropy{0.0};
  double torque_ratio{0.0};
  double joint_margin{0.0};
  double achievable_spin_deg{0.0};
  double max_linear_speed_ms{0.0};
  double max_angular_speed_deg_s{0.0};
  bool in_target_zone{false};
  bool meets_approach{true};
  bool meets_spin{true};
  bool velocity_feasible{true};
  bool collision_free{true};
  bool torque_feasible{true};
  bool branch_connected{true};
  double task_reliability{0.0};
  double min_clearance_m{1.0};
};

}  // namespace

WorkspaceAnalysisResult analyzeWorkspace(
    const IKinematicsModel& model,
    const IIkSolver& ik_solver,
    const ICollisionChecker& collision_checker,
    const MountConfig& mount,
    const TaskConstraints& task,
    const WorkspaceAnalyzeOptions& options) {
  const auto t0 = std::chrono::steady_clock::now();
  auto emit_progress = [&](double pct, const std::string& phase, int done, int total) {
    if (options.on_progress) {
      options.on_progress(std::clamp(pct, 0.0, 100.0), phase, done, total);
    }
  };
  emit_progress(2.0, "Initializing Pinocchio & TRAC-IK solver", 0, options.sample_count);

  const auto& meta = model.metadata();
  const auto joints = model.joints();
  const int n = model.dof();
  const int sample_count = options.fast_target_only ? 0 : options.sample_count;
  const double torque_limit_ratio = 1.0 / std::max(0.5, task.torque_safety_factor);
  const bool payload_over_rated =
      (meta.payload_kg > 0.0 && task.payload_kg > meta.payload_kg + 1e-6);
  const double required_spin = std::max(0.0, task.required_tool_z_spin_deg);
  const double spin_cap_deg = std::max(220.0, required_spin * 2.0 + 30.0);
  const double req_lin_speed = std::max(0.0, task.max_linear_speed_ms);
  const double req_ang_speed = std::max(0.0, task.max_angular_speed_deg_s);
  const bool enforce_single_branch = task.enforce_single_branch;

  double last_joint_half_deg = 0.0;
  if (n >= 5) {
    const auto& jl = joints[static_cast<size_t>(n - 1)];
    last_joint_half_deg =
        (jl.type == JointType::Continuous) ? 360.0 : 0.5 * (jl.upper - jl.lower) * kRad2Deg;
  }

  std::vector<RawSample> raw_samples;
  raw_samples.reserve(static_cast<size_t>(std::max(0, sample_count)));

  double max_raw_manip = 1e-6;
  std::vector<double> joint_min_used(static_cast<size_t>(n), std::numeric_limits<double>::infinity());
  std::vector<double> joint_max_used(static_cast<size_t>(n), -std::numeric_limits<double>::infinity());
  std::vector<double> joint_peak_torque(static_cast<size_t>(n), 0.0);

  double max_reach_r = 0.0;
  int blocked_vel = 0;
  int blocked_flip = 0;

  const double voxel_size = std::clamp(meta.max_reach_m * 0.08, 0.035, 0.09);
  const double voxel_vol_liters = voxel_size * voxel_size * voxel_size * 1000.0;
  std::unordered_set<VoxelKey, VoxelKeyHash> total_voxels;
  std::unordered_set<VoxelKey, VoxelKeyHash> useful_voxels;

  auto record_envelope = [&](const Vec3& p, const Eigen::VectorXd& taus, double manip) {
    if (manip > max_raw_manip) max_raw_manip = manip;
    max_reach_r = std::max(max_reach_r, (p - mount.base_position).norm());
    total_voxels.insert({static_cast<int>(std::floor(p.x() / voxel_size)),
                         static_cast<int>(std::floor(p.y() / voxel_size)),
                         static_cast<int>(std::floor(p.z() / voxel_size))});
    for (int i = 0; i < n; ++i) {
      joint_peak_torque[static_cast<size_t>(i)] =
          std::max(joint_peak_torque[static_cast<size_t>(i)], std::abs(taus[i]));
    }
  };

  if (!options.fast_target_only && enforce_single_branch) {
    // 6-Connected Single-Branch Continuous BFS Flood-Fill using TRAC-IK Distance mode.
    // Step size and node budget scale smoothly with requested sampling granularity.
    const double step_ratio =
        sample_count >= 4000 ? 0.072 : (sample_count >= 2400 ? 0.090 : (sample_count <= 700 ? 0.145 : 0.115));
    const double step_min =
        sample_count >= 4000 ? 0.044 : (sample_count >= 2400 ? 0.056 : (sample_count <= 700 ? 0.095 : 0.075));
    const double step_max =
        sample_count >= 4000 ? 0.074 : (sample_count >= 2400 ? 0.092 : (sample_count <= 700 ? 0.145 : 0.115));
    const double step = std::clamp(meta.max_reach_m * step_ratio, step_min, step_max);
    const int max_nodes = std::clamp(static_cast<int>(sample_count * 0.65), 280, 3200);
    const double max_jump_rad = 45.0 * kDeg2Rad;
    const double pos_tol_bfs = std::max(0.014, std::min(step * 0.28, meta.max_reach_m * 0.02));

    const double R = meta.max_reach_m;
    const Vec3 bp = mount.base_position;
    const Vec3 app_dir = task.approach.targetAxis().value_or(Vec3(1.0, 0.0, 0.0));
    const std::vector<Vec3> seed_targets = {
        Vec3(bp.x() + app_dir.x() * R * 0.54,
             bp.y() + app_dir.y() * R * 0.54,
             bp.z() + std::max(R * 0.25, R * 0.42 + app_dir.z() * R * 0.2)),
        task.target_zone.center,
        Vec3(bp.x() + R * 0.52, bp.y(), bp.z() + R * 0.42),
        Vec3(bp.x() - R * 0.52, bp.y(), bp.z() + R * 0.42),
        Vec3(bp.x() - R * 0.44, bp.y() + R * 0.26, bp.z() + R * 0.42),
        Vec3(bp.x() - R * 0.44, bp.y() - R * 0.26, bp.z() + R * 0.42),
        Vec3(bp.x(), bp.y() + R * 0.52, bp.z() + R * 0.42),
        Vec3(bp.x(), bp.y() - R * 0.52, bp.z() + R * 0.42),
    };

    Eigen::VectorXd seed_q = model.homeAngles();
    Vec3 seed_pos = model.computeForwardKinematics(seed_q, mount).tcp_position;
    int best_seed_score = -1;

    auto eval_seed = [&](const Eigen::VectorXd& q_try) {
      const auto fk = model.computeForwardKinematics(q_try, mount);
      const auto col = collision_checker.checkAllCollisions(fk, task.obstacles, 0.025, task.min_clearance_m);
      const bool meets_app =
          (task.approach.mode == ApproachMode::Any) ||
          (task.approach.errorDeg(fk.tool_axis) <= task.approach.max_tilt_deg + 2.0);
      const auto [taus, max_tau] = model.computeStaticTorques(q_try, fk, mount, task.payload_kg);
      (void)taus;
      const auto vel = computeVelocityCapabilities(model, fk, req_lin_speed, req_ang_speed);
      int score = (col.collision_free ? 4 : 0) + (meets_app ? 3 : 0) +
                  (max_tau <= torque_limit_ratio ? 2 : 0) + (vel.feasible ? 3 : 0);
      if (score > best_seed_score) {
        best_seed_score = score;
        seed_q = q_try;
        seed_pos = fk.tcp_position;
      }
    };

    eval_seed(seed_q);
    for (const auto& pt : seed_targets) {
      IkRequest req;
      req.target_position = pt;
      req.approach = task.approach;
      req.mount = mount;
      req.obstacles = task.obstacles;
      req.payload_kg = task.payload_kg;
      req.min_clearance_m = task.min_clearance_m;
      req.position_tolerance_m = pos_tol_bfs;
      req.multi_start = true;
      req.strategy = IkSolveStrategy::Speed;
      const auto sol = ik_solver.solve(req);
      if (sol.success) eval_seed(sol.joint_angles);
    }

    struct BfsItem {
      VoxelKey key;
      Eigen::VectorXd q;
      Vec3 pos;
    };
    std::unordered_set<VoxelKey, VoxelKeyHash> visited;
    std::queue<BfsItem> q_bfs;
    const std::array<VoxelKey, 6> dirs = {{{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}}};

    auto push_node = [&](const VoxelKey& key, const Eigen::VectorXd& q_cur,
                         const Eigen::VectorXd* q_parent, const Vec3* p_parent) {
      const auto fk = model.computeForwardKinematics(q_cur, mount);
      const auto ell = model.computeManipulability(fk);
      const auto [taus, max_tau] = model.computeStaticTorques(q_cur, fk, mount, task.payload_kg);
      const auto vel = computeVelocityCapabilities(model, fk, req_lin_speed, req_ang_speed);

      const auto col_cur = collision_checker.checkAllCollisions(fk, task.obstacles, 0.025, task.min_clearance_m);
      bool col_free = col_cur.collision_free;
      double min_clr = col_cur.min_clearance_m;
      if (col_free && q_parent != nullptr) {
        const Eigen::VectorXd q_mid = 0.5 * (q_cur + *q_parent);
        const auto fk_mid = model.computeForwardKinematics(q_mid, mount);
        const auto col_mid = collision_checker.checkAllCollisions(fk_mid, task.obstacles, 0.025, task.min_clearance_m);
        if (!col_mid.collision_free) {
          col_free = false;
        }
        min_clr = std::min(min_clr, col_mid.min_clearance_m);
      }

      const bool meets_app =
          (task.approach.mode == ApproachMode::Any) ||
          (task.approach.errorDeg(fk.tool_axis) <= task.approach.max_tilt_deg + 2.0);
      const bool torque_ok = max_tau <= torque_limit_ratio;

      bool jump_ok = true;
      bool edge_vel_ok = true;
      if (q_parent != nullptr && p_parent != nullptr) {
        if ((q_cur - *q_parent).cwiseAbs().maxCoeff() > max_jump_rad) {
          jump_ok = false;
          blocked_flip++;
        }
        if (jump_ok && req_lin_speed > 0.0) {
          const double edge_dist = std::max(1e-4, (fk.tcp_position - *p_parent).norm());
          const double dt_edge = edge_dist / req_lin_speed;
          for (int k = 0; k < n; ++k) {
            const double v_lim = std::max(0.05, joints[static_cast<size_t>(k)].velocity);
            if (std::abs(q_cur[k] - (*q_parent)[k]) / dt_edge > v_lim * 1.08) {
              edge_vel_ok = false;
              blocked_vel++;
              break;
            }
          }
        }
      }
      if (jump_ok && edge_vel_ok && !vel.feasible) blocked_vel++;
      const bool vel_ok = jump_ok && edge_vel_ok && vel.feasible;

      double spin_deg = last_joint_half_deg;
      if (required_spin > 0.0 && meets_app && col_free && torque_ok && vel_ok) {
        AxialSpinOptions sopt;
        sopt.mount = mount;
        sopt.obstacles = task.obstacles;
        sopt.max_total_span_deg = spin_cap_deg;
        sopt.step_deg = 30.0;
        sopt.position_tolerance_m = std::max(0.018, meta.max_reach_m * 0.022);
        sopt.required_angular_speed_deg_s = req_ang_speed;
        spin_deg = computeContinuousToolZSpin(model, ik_solver, collision_checker, q_cur, sopt)
                       .achievable_spin_deg;
      } else if (required_spin > 0.0) {
        spin_deg = 0.0;
      }
      const bool meets_spin = (required_spin <= 0.0) || (spin_deg >= required_spin - 1.0);
      const bool can_expand = jump_ok && vel_ok && meets_app && col_free && torque_ok && meets_spin;

      record_envelope(fk.tcp_position, taus, ell.yoshikawa);
      raw_samples.push_back(RawSample{
          fk.tcp_position,
          fk.tool_axis,
          q_cur,
          ell.yoshikawa,
          ell.isotropy,
          max_tau,
          model.minJointMargin(q_cur),
          spin_deg,
          vel.max_linear_speed_ms,
          vel.max_angular_speed_deg_s,
          isPointInTargetZone(fk.tcp_position, task.target_zone),
          meets_app,
          meets_spin,
          vel_ok,
          col_free,
          torque_ok,
          can_expand,
          can_expand ? 1.0 : 0.0,
          min_clr,
      });

      if (can_expand || q_parent == nullptr) {
        q_bfs.push({key, q_cur, fk.tcp_position});
      }
    };

    visited.insert({0, 0, 0});
    push_node({0, 0, 0}, seed_q, nullptr, nullptr);

    while (!q_bfs.empty() && static_cast<int>(raw_samples.size()) < max_nodes) {
      if (raw_samples.size() % 20 == 0) {
        const double frac = static_cast<double>(raw_samples.size()) / std::max(1, max_nodes);
        emit_progress(8.0 + frac * 57.0,
                      "Single-branch BFS flood-fill (TRAC-IK + Coal)",
                      static_cast<int>(raw_samples.size()), max_nodes);
      }
      const auto cur = q_bfs.front();
      q_bfs.pop();
      for (const auto& d : dirs) {
        if (static_cast<int>(raw_samples.size()) >= max_nodes) break;
        const VoxelKey nk{cur.key.x + d.x, cur.key.y + d.y, cur.key.z + d.z};
        if (visited.contains(nk)) continue;
        const Vec3 target_pt(seed_pos.x() + nk.x * step,
                             seed_pos.y() + nk.y * step,
                             seed_pos.z() + nk.z * step);
        if ((target_pt - mount.base_position).norm() > meta.max_reach_m * 1.06) continue;
        visited.insert(nk);

        IkRequest req;
        req.target_position = target_pt;
        req.approach = task.approach;
        req.mount = mount;
        req.seed = cur.q;
        req.obstacles = task.obstacles;
        req.payload_kg = task.payload_kg;
        req.position_tolerance_m = pos_tol_bfs;
        req.timeout_sec = 0.002;
        req.multi_start = false;
        req.strategy = IkSolveStrategy::Distance;

        const auto ik = ik_solver.solve(req);
        if (ik.position_error_m > pos_tol_bfs * 1.6) continue;
        push_node(nk, ik.joint_angles, &cur.q, &cur.pos);
      }
    }
  } else if (!options.fast_target_only) {
    // =========================================================================
    // Multi-Threaded 3D Task-Space IK Capability Map (Zacharias / MoveIt Standard)
    // Evaluates a structured 3D voxel grid directly with warm-started TRAC-IK
    // against the exact Approach Cone, Tool-Z Spin, Coal Collisions, Pinocchio
    // Gravity Torques, Velocity Polytope, and 6-DOF SVD Singularities.
    // =========================================================================
    const int kFkDiscovery = std::clamp(sample_count, 1200, 3200);
    emit_progress(5.0, "Discovering kinematic reach envelope (Pinocchio FK)", 0, kFkDiscovery);

    std::mt19937 rng(options.seed);
    std::uniform_real_distribution<double> uni(0.0, 1.0);
    Eigen::VectorXd q_fk(n);

    Vec3 fk_min = Vec3::Constant(1e9);
    Vec3 fk_max = Vec3::Constant(-1e9);
    Vec3 fk_centroid = Vec3::Zero();

    struct FkSeed {
      Vec3 pos;
      Eigen::VectorXd q;
    };
    std::vector<FkSeed> fk_seeds;
    fk_seeds.reserve(static_cast<size_t>(kFkDiscovery));

    for (int s = 0; s < kFkDiscovery; ++s) {
      for (int i = 0; i < n; ++i) {
        const auto& j = joints[static_cast<size_t>(i)];
        const double lo = (j.type == JointType::Continuous) ? -kPi : j.lower;
        const double hi = (j.type == JointType::Continuous) ? kPi : j.upper;
        const double pad = (j.type == JointType::Continuous) ? 0.0 : 0.02 * (hi - lo);
        q_fk[i] = (lo + pad) + uni(rng) * ((hi - pad) - (lo + pad));
      }
      const auto fk = model.computeForwardKinematics(q_fk, mount);
      const auto ell = model.computeManipulability(fk);
      if (ell.yoshikawa > max_raw_manip) max_raw_manip = ell.yoshikawa;
      max_reach_r = std::max(max_reach_r, (fk.tcp_position - mount.base_position).norm());
      fk_min = fk_min.cwiseMin(fk.tcp_position);
      fk_max = fk_max.cwiseMax(fk.tcp_position);
      fk_centroid += fk.tcp_position;
      fk_seeds.push_back({fk.tcp_position, q_fk});
    }
    fk_centroid /= static_cast<double>(kFkDiscovery);

    // Build structured 3D Cartesian grid over the robot's physical bounding box.
    // Resolution scales smoothly with requested sample_count (Coarse -> Standard -> Fine -> Ultra).
    const Vec3 span = fk_max - fk_min;
    const double max_span = std::max({span.x(), span.y(), span.z(), 0.25});
    const int target_res = sample_count >= 4000 ? 24
                         : sample_count >= 2400 ? 20
                         : sample_count >= 1200 ? 15
                         : sample_count >= 700  ? 13
                                                : 10;
    const double min_h_grid = sample_count >= 4000 ? 0.026
                            : sample_count >= 2400 ? 0.036
                            : sample_count >= 1200 ? 0.050
                                                   : 0.068;
    const int max_axis_dim = std::max(18, std::min(28, target_res + 4));
    const double h_grid = std::max(min_h_grid, max_span / static_cast<double>(target_res - 1));
    const int nx = std::clamp(static_cast<int>(std::ceil(span.x() / h_grid)) + 1, 5, max_axis_dim);
    const int ny = std::clamp(static_cast<int>(std::ceil(span.y() / h_grid)) + 1, 5, max_axis_dim);
    const int nz = std::clamp(static_cast<int>(std::ceil(span.z() / h_grid)) + 1, 5, max_axis_dim);
    const Vec3 grid_origin = 0.5 * (fk_min + fk_max) -
                             0.5 * Vec3((nx - 1) * h_grid, (ny - 1) * h_grid, (nz - 1) * h_grid);

    // Spatial hash of Phase-1 FK seeds per grid cell for instant warm-starting
    std::unordered_map<VoxelKey, Eigen::VectorXd, VoxelKeyHash> cell_seeds;
    cell_seeds.reserve(kFkDiscovery);
    for (const auto& fs : fk_seeds) {
      const VoxelKey vk{
          static_cast<int>(std::round((fs.pos.x() - grid_origin.x()) / h_grid)),
          static_cast<int>(std::round((fs.pos.y() - grid_origin.y()) / h_grid)),
          static_cast<int>(std::round((fs.pos.z() - grid_origin.z()) / h_grid)),
      };
      cell_seeds.try_emplace(vk, fs.q);
    }

    // Group candidate voxels by (ix, iy) column so each worker warm-starts along Z
    const Isometry3 T_base_world = mount.worldToBase().inverse();
    const double base_keepout_r = std::clamp(meta.max_reach_m * 0.13, 0.06, 0.12);
    const double base_keepout_h = std::clamp(meta.max_reach_m * 0.34, 0.13, 0.34);
    const double max_r_bound = std::max(max_reach_r, meta.max_reach_m) * 1.04;

    struct GridColumn {
      int ix, iy;
      std::vector<int> izs;
    };
    std::vector<GridColumn> columns;
    int total_voxels = 0;

    for (int ix = 0; ix < nx; ++ix) {
      for (int iy = 0; iy < ny; ++iy) {
        GridColumn col{ix, iy, {}};
        for (int iz = 0; iz < nz; ++iz) {
          const Vec3 p(grid_origin.x() + ix * h_grid,
                       grid_origin.y() + iy * h_grid,
                       grid_origin.z() + iz * h_grid);
          if ((p - mount.base_position).norm() > max_r_bound) continue;
          const Vec3 p_base = T_base_world * p;
          if (std::hypot(p_base.x(), p_base.y()) < base_keepout_r &&
              p_base.z() >= -0.10 && p_base.z() <= base_keepout_h) {
            continue;
          }
          // Skip voxels far outside any Phase-1 FK reach neighborhood (> 1.6 * h_grid)
          bool near_fk = false;
          for (int dx = -1; dx <= 1 && !near_fk; ++dx) {
            for (int dy = -1; dy <= 1 && !near_fk; ++dy) {
              for (int dz = -1; dz <= 1 && !near_fk; ++dz) {
                if (cell_seeds.contains({ix + dx, iy + dy, iz + dz})) near_fk = true;
              }
            }
          }
          if (!near_fk) continue;
          col.izs.push_back(iz);
          total_voxels++;
        }
        if (!col.izs.empty()) columns.push_back(std::move(col));
      }
    }

    // Each Capability Map voxel directly evaluates exact task-space feasibility for the user's
    // requested approach cone (tolerance), continuous Tool-Z spin, Coal collisions, Pinocchio
    // gravity torques, velocity polytope, and 6-DOF SVD dexterity. Passing voxels get reliability=1.0
    // and failing voxels get 0.0; the 3D Gaussian density field rho(p) then produces a smooth,
    // hole-free 0%..100% spatial reliability gradient from boundary margin to guaranteed core.
    const int hw_threads = static_cast<int>(std::thread::hardware_concurrency());
    const int num_workers = std::clamp(hw_threads > 0 ? hw_threads : 4, 1, 8);
    const double pos_tol_map = std::max(0.014, meta.max_reach_m * 0.018);
    const double iso_thresh_map = task.min_manipulability * 0.60;
    const double manip_ref = std::max(max_raw_manip, 1e-6);

    std::atomic<size_t> next_col{0};
    std::atomic<int> done_voxels{0};
    std::atomic<int> blocked_vel_atomic{0};
    std::mutex progress_mtx;
    std::vector<std::vector<RawSample>> thread_samples(static_cast<size_t>(num_workers));

    auto worker_fn = [&](int tid) {
      auto local_ik = ik_solver.createWorkerClone();
      auto& out_vec = thread_samples[static_cast<size_t>(tid)];
      out_vec.reserve(static_cast<size_t>(total_voxels / num_workers + 32));
      std::mt19937 local_rng(options.seed + static_cast<uint32_t>(tid * 1009 + 17));
      std::uniform_real_distribution<double> u01(0.0, 1.0);
      const Eigen::VectorXd home_q = model.homeAngles();

      while (true) {
        const size_t cidx = next_col.fetch_add(1, std::memory_order_relaxed);
        if (cidx >= columns.size()) break;
        const auto& col = columns[cidx];
        std::optional<Eigen::VectorXd> warm_q;

        for (int iz : col.izs) {
          const Vec3 pt(grid_origin.x() + col.ix * h_grid,
                        grid_origin.y() + col.iy * h_grid,
                        grid_origin.z() + iz * h_grid);

          // Choose best seed: adjacent Z warm-start or Phase-1 FK seed in this cell
          std::optional<Eigen::VectorXd> seed_q = warm_q;
          if (!seed_q.has_value()) {
            auto it = cell_seeds.find({col.ix, col.iy, iz});
            if (it != cell_seeds.end()) seed_q = it->second;
          }

          IkRequest req;
          req.target_position = pt;
          req.approach = task.approach;
          req.mount = mount;
          req.seed = seed_q;
          req.obstacles = task.obstacles;
          req.payload_kg = task.payload_kg;
          req.min_clearance_m = task.min_clearance_m;
          req.position_tolerance_m = pos_tol_map;
          req.timeout_sec = 0.0018;
          req.multi_start = false;
          req.strategy = IkSolveStrategy::Speed;

          auto sol = local_ik->solve(req);
          const bool reachable = sol.position_error_m <= pos_tol_map * 1.45;
          if (!reachable) {
            // Try once more with yaw-aligned seed pointing directly toward pt
            Eigen::VectorXd yaw_seed = home_q;
            if (n > 0) {
              const Vec3 rel_pt = pt - mount.base_position;
              yaw_seed[0] = std::atan2(rel_pt.y(), rel_pt.x()) - mount.base_rpy.z();
            }
            req.seed = model.clampToLimits(yaw_seed);
            sol = local_ik->solve(req);
          }

          const bool reach_ok = sol.position_error_m <= pos_tol_map * 1.45;
          if (!reach_ok) {
            const int d = done_voxels.fetch_add(1, std::memory_order_relaxed) + 1;
            if (d % 40 == 0) {
              std::lock_guard<std::mutex> lk(progress_mtx);
              emit_progress(8.0 + 58.0 * (static_cast<double>(d) / std::max(1, total_voxels)),
                            "Solving 3D Task-Space IK Capability Map", d, total_voxels);
            }
            continue;
          }

          auto eval_dex = [&](const IkSolution& s_ik) -> bool {
            const double cm = std::min(1.0, std::cbrt(std::max(0.0, s_ik.ellipsoid.yoshikawa / manip_ref)));
            return s_ik.ellipsoid.isotropy >= iso_thresh_map &&
                   cm >= task.min_manipulability &&
                   model.minJointMargin(s_ik.joint_angles) >= task.min_joint_margin * 0.35;
          };

          // If first IK pose landed near a wrist/elbow singularity or collision, try 1 manipulability re-seed
          if (!eval_dex(sol) || !sol.collision.collision_free) {
            Eigen::VectorXd alt_seed(n);
            for (int i = 0; i < n; ++i) {
              const auto& j = joints[static_cast<size_t>(i)];
              const double lo = (j.type == JointType::Continuous) ? -kPi : j.lower;
              const double hi = (j.type == JointType::Continuous) ? kPi : j.upper;
              alt_seed[i] = lo + (0.15 + 0.70 * u01(local_rng)) * (hi - lo);
            }
            req.seed = alt_seed;
            req.multi_start = false;
            req.timeout_sec = 0.0022;
            req.strategy = IkSolveStrategy::Manipulability;
            const auto alt = local_ik->solve(req);
            if (alt.position_error_m <= pos_tol_map * 1.45 &&
                alt.collision.collision_free &&
                (eval_dex(alt) || alt.ellipsoid.isotropy > sol.ellipsoid.isotropy)) {
              sol = alt;
            }
          }

          const bool meets_app =
              (task.approach.mode == ApproachMode::Any) ||
              (sol.orientation_error_deg <= task.approach.max_tilt_deg + 2.0);
          const bool col_free = sol.collision.collision_free;
          const bool torque_ok = sol.max_torque_ratio <= torque_limit_ratio;
          const auto vel = computeVelocityCapabilities(model, sol.fk, req_lin_speed, req_ang_speed);
          const bool vel_ok = vel.feasible;
          if (!vel_ok) blocked_vel_atomic.fetch_add(1, std::memory_order_relaxed);
          const bool dex_ok = eval_dex(sol);

          double spin_deg = last_joint_half_deg;
          if (required_spin > 0.0 && meets_app && col_free && torque_ok && vel_ok && dex_ok) {
            AxialSpinOptions sopt;
            sopt.mount = mount;
            sopt.obstacles = task.obstacles;
            sopt.max_total_span_deg = spin_cap_deg;
            sopt.step_deg = 30.0;
            sopt.position_tolerance_m = std::max(0.018, meta.max_reach_m * 0.022);
            sopt.required_angular_speed_deg_s = req_ang_speed;
            spin_deg = computeContinuousToolZSpin(model, *local_ik, collision_checker, sol.joint_angles, sopt)
                           .achievable_spin_deg;
          } else if (required_spin > 0.0) {
            spin_deg = 0.0;
          }
          const bool meets_spin = (required_spin <= 0.0) || (spin_deg >= required_spin - 1.0);
          const bool primary_ok = meets_app && col_free && torque_ok && vel_ok && dex_ok && meets_spin;

          double reliability = 0.0;
          if (primary_ok) {
            warm_q = sol.joint_angles;
            reliability = 1.0;
          }

          out_vec.push_back(RawSample{
              sol.fk.tcp_position,
              sol.fk.tool_axis,
              sol.joint_angles,
              sol.ellipsoid.yoshikawa,
              sol.ellipsoid.isotropy,
              sol.max_torque_ratio,
              model.minJointMargin(sol.joint_angles),
              spin_deg,
              vel.max_linear_speed_ms,
              vel.max_angular_speed_deg_s,
              isPointInTargetZone(sol.fk.tcp_position, task.target_zone),
              meets_app,
              meets_spin,
              vel_ok,
              col_free,
              torque_ok,
              true,
              reliability,
              sol.collision.min_clearance_m,
          });

          const int d = done_voxels.fetch_add(1, std::memory_order_relaxed) + 1;
          if (d % 40 == 0) {
            std::lock_guard<std::mutex> lk(progress_mtx);
            emit_progress(8.0 + 58.0 * (static_cast<double>(d) / std::max(1, total_voxels)),
                          "Solving 3D Task-Space IK Capability Map", d, total_voxels);
          }
        }
      }
    };

    std::vector<std::thread> threads;
    threads.reserve(static_cast<size_t>(num_workers));
    for (int t = 0; t < num_workers; ++t) {
      threads.emplace_back(worker_fn, t);
    }
    for (auto& th : threads) th.join();

    blocked_vel += blocked_vel_atomic.load(std::memory_order_relaxed);
    for (auto& tv : thread_samples) {
      for (auto& rs : tv) {
        const auto [taus, mt] = model.computeStaticTorques(
            rs.q, model.computeForwardKinematics(rs.q, mount), mount, task.payload_kg);
        (void)mt;
        record_envelope(rs.pos, taus, rs.manip);
        raw_samples.push_back(std::move(rs));
      }
    }
  }

  if (raw_samples.empty()) {
    const auto fk_home = model.computeForwardKinematics(model.homeAngles(), mount);
    max_raw_manip = std::max(model.computeManipulability(fk_home).yoshikawa * 1.4, 0.01);
  }

  // 2. Structured Target Zone IK Grid
  emit_progress(68.0, "Probing target zone with TRAC-IK", 0, 1);
  const auto grid_pts = generateTargetGridPoints(task.target_zone, options.target_grid_dims);
  std::vector<TargetGridPoint> target_grid;
  target_grid.reserve(grid_pts.size());

  int fail_reach = 0, fail_app = 0, fail_col = 0, fail_torque = 0, fail_vel = 0, fail_spin = 0, fail_dex = 0;
  std::unordered_set<std::string> colliding_names;
  std::optional<Eigen::VectorXd> prev_q;

  size_t grid_idx = 0;
  for (const auto& pt : grid_pts) {
    if (grid_idx % 8 == 0) {
      const double frac = static_cast<double>(grid_idx) / std::max<size_t>(1, grid_pts.size());
      emit_progress(68.0 + frac * 14.0, "Probing target zone with TRAC-IK",
                    static_cast<int>(grid_idx), static_cast<int>(grid_pts.size()));
    }
    grid_idx++;
    IkRequest req;
    req.target_position = pt;
    req.approach = task.approach;
    req.mount = mount;
    req.seed = prev_q;
    req.obstacles = task.obstacles;
    req.payload_kg = task.payload_kg;
    req.min_clearance_m = task.min_clearance_m;
    req.position_tolerance_m = std::max(0.012, meta.max_reach_m * 0.015);
    req.multi_start = !(enforce_single_branch && prev_q.has_value());
    req.strategy = (enforce_single_branch && prev_q.has_value())
                       ? IkSolveStrategy::Distance
                       : IkSolveStrategy::Speed;

    const auto ik = ik_solver.solve(req);
    if (ik.ellipsoid.yoshikawa > max_raw_manip) max_raw_manip = ik.ellipsoid.yoshikawa;

    const double pos_tol = std::max(0.018, meta.max_reach_m * 0.022);
    const bool reachable = ik.position_error_m <= pos_tol;
    const bool meets_app =
        (task.approach.mode == ApproachMode::Any) ||
        (ik.orientation_error_deg <= task.approach.max_tilt_deg + 2.0);
    const bool torque_ok = ik.max_torque_ratio <= torque_limit_ratio;
    const auto vel = computeVelocityCapabilities(model, ik.fk, req_lin_speed, req_ang_speed);
    const bool vel_ok = vel.feasible;
    // Full 6-DOF inverse condition number (isotropy = sigma_min / sigma_max) catches shoulder,
    // elbow/boundary, and wrist singularities simultaneously (default threshold ~0.072 -> kappa ~14).
    const double iso_thresh = task.min_manipulability * 0.60;
    const double cbrt_manip = std::min(1.0, std::cbrt(std::max(0.0, ik.ellipsoid.yoshikawa / max_raw_manip)));
    const double manip_norm = std::min(cbrt_manip, ik.ellipsoid.isotropy * 1.5);
    const double jmargin = model.minJointMargin(ik.joint_angles);
    const bool dexterous = ik.ellipsoid.isotropy >= iso_thresh &&
                           cbrt_manip >= task.min_manipulability &&
                           jmargin >= task.min_joint_margin * 0.35;
    const bool col_free = ik.collision.collision_free;

    double spin_deg = last_joint_half_deg;
    if (reachable && col_free && required_spin > 0.0) {
      AxialSpinOptions sopt;
      sopt.mount = mount;
      sopt.obstacles = task.obstacles;
      sopt.max_total_span_deg = spin_cap_deg;
      sopt.step_deg = options.fast_target_only ? 28.0 : 20.0;
      sopt.position_tolerance_m = std::max(0.015, meta.max_reach_m * 0.018);
      sopt.required_angular_speed_deg_s = req_ang_speed;
      spin_deg = computeContinuousToolZSpin(model, ik_solver, collision_checker, ik.joint_angles, sopt)
                     .achievable_spin_deg;
    } else if (!reachable || !col_free) {
      spin_deg = 0.0;
    }
    const bool meets_spin = (required_spin <= 0.0) || (spin_deg >= required_spin - 1.0);
    const bool useful = reachable && meets_app && col_free && torque_ok && vel_ok && dexterous && meets_spin;

    std::string reason;
    if (!reachable) {
      fail_reach++;
      reason = "Out of kinematic reach";
    } else if (!meets_app) {
      fail_app++;
      reason = "Approach cone violation";
    } else if (!col_free) {
      fail_col++;
      colliding_names.insert(ik.collision.colliding_object);
      reason = "Collision: " + ik.collision.colliding_object;
    } else if (!torque_ok) {
      fail_torque++;
      reason = "Static gravity torque limit exceeded";
    } else if (!vel_ok) {
      fail_vel++;
      reason = "Joint velocity limit exceeded";
    } else if (!meets_spin) {
      fail_spin++;
      reason = "Continuous Tool-Z spin limit exceeded";
    } else if (!dexterous) {
      fail_dex++;
      reason = "Near kinematic singularity";
    }

    if (reachable) {
      prev_q = ik.joint_angles;
      for (int i = 0; i < n; ++i) {
        const size_t ui = static_cast<size_t>(i);
        joint_min_used[ui] = std::min(joint_min_used[ui], ik.joint_angles[i]);
        joint_max_used[ui] = std::max(joint_max_used[ui], ik.joint_angles[i]);
        joint_peak_torque[ui] = std::max(joint_peak_torque[ui], std::abs(ik.torques_nm[i]));
      }
    }

    const double g_char_len = std::max(0.20, meta.characteristic_length_m);
    const double g_scaled_manip = ik.ellipsoid.yoshikawa / g_char_len;
    const double g_jpen = std::clamp(jmargin / 0.15, 0.0, 1.0);
    const double g_clr_score =
        task.obstacles.empty()
            ? 1.0
            : std::clamp(ik.collision.min_clearance_m / std::max(0.08, task.min_clearance_m * 2.0 + 0.06), 0.0, 1.0);
    const double g_tau_score = std::clamp(1.0 - ik.max_torque_ratio * 0.7, 0.1, 1.0);
    const double g_reach_score =
        useful ? std::clamp(std::pow(std::max(1e-4, manip_norm) *
                                         std::max(0.1, ik.ellipsoid.isotropy) *
                                         std::max(0.05, g_jpen) *
                                         std::max(0.05, g_clr_score) *
                                         g_tau_score,
                                     0.25),
                            0.0, 1.0)
               : 0.0;

    target_grid.push_back(TargetGridPoint{
        pt,
        reachable,
        useful,
        meets_app,
        meets_spin,
        vel_ok,
        col_free,
        torque_ok,
        dexterous,
        ik.ellipsoid.yoshikawa,
        manip_norm,
        ik.ellipsoid.isotropy,
        ik.max_torque_ratio,
        spin_deg,
        vel.max_linear_speed_ms,
        vel.max_angular_speed_deg_s,
        reachable ? ik.joint_angles : Eigen::VectorXd(),
        reason,
        ik.collision.min_clearance_m,
        g_scaled_manip,
        g_jpen,
        g_reach_score,
    });
  }

  // 3. Finalize samples & metrics
  std::vector<WorkspaceSample> samples;
  samples.reserve(raw_samples.size());
  int useful_cnt = 0, torque_pass = 0, vel_pass = 0, col_pass = 0, app_pass = 0, spin_pass = 0;
  double sum_manip = 0.0, sum_manip_norm = 0.0, sum_iso = 0.0, sum_spin = 0.0;
  double sum_lin = 0.0, sum_ang = 0.0, max_sample_spin = 0.0, max_torque_overall = 0.0;
  double sum_clr = 0.0, min_clr_overall = 1.0, sum_scaled_manip = 0.0, sum_reach_score = 0.0;
  int eval_cnt = 0;
  const double char_len = std::max(0.20, meta.characteristic_length_m);

  const double iso_thresh = task.min_manipulability * 0.60;
  for (const auto& s : raw_samples) {
    const double cbrt_manip = std::min(1.0, std::cbrt(std::max(0.0, s.manip / max_raw_manip)));
    const double manip_norm = std::min(cbrt_manip, s.isotropy * 1.5);
    const bool dex = s.isotropy >= iso_thresh &&
                     cbrt_manip >= task.min_manipulability &&
                     s.joint_margin >= task.min_joint_margin * 0.35;
    const bool useful = s.branch_connected && s.meets_approach && s.collision_free &&
                        s.torque_feasible && s.velocity_feasible && dex && s.meets_spin;

    const double scaled_manip = s.manip / char_len;
    const double jpen = std::clamp(s.joint_margin / 0.15, 0.0, 1.0);
    const double clr_score =
        task.obstacles.empty()
            ? 1.0
            : std::clamp(s.min_clearance_m / std::max(0.08, task.min_clearance_m * 2.0 + 0.06), 0.0, 1.0);
    const double tau_score = std::clamp(1.0 - s.torque_ratio * 0.7, 0.1, 1.0);
    const double reach_score =
        useful ? std::clamp(std::pow(std::max(1e-4, manip_norm) *
                                         std::max(0.1, s.isotropy) *
                                         std::max(0.05, jpen) *
                                         std::max(0.05, clr_score) *
                                         tau_score,
                                     0.25),
                            0.0, 1.0)
               : 0.0;

    if (useful) {
      useful_cnt++;
      useful_voxels.insert({static_cast<int>(std::floor(s.pos.x() / voxel_size)),
                            static_cast<int>(std::floor(s.pos.y() / voxel_size)),
                            static_cast<int>(std::floor(s.pos.z() / voxel_size))});
      sum_clr += s.min_clearance_m;
      min_clr_overall = std::min(min_clr_overall, s.min_clearance_m);
      sum_scaled_manip += scaled_manip;
      sum_reach_score += reach_score;
      eval_cnt++;
    }
    if (s.torque_feasible) torque_pass++;
    if (s.velocity_feasible) vel_pass++;
    if (s.collision_free) col_pass++;
    if (s.meets_approach) app_pass++;
    if (s.meets_spin) spin_pass++;
    max_torque_overall = std::max(max_torque_overall, s.torque_ratio);
    max_sample_spin = std::max(max_sample_spin, s.achievable_spin_deg);
    sum_spin += s.achievable_spin_deg;
    sum_lin += s.max_linear_speed_ms;
    sum_ang += s.max_angular_speed_deg_s;
    sum_manip += s.manip;
    sum_manip_norm += manip_norm;
    sum_iso += s.isotropy;

    samples.push_back(WorkspaceSample{
        s.pos,
        s.tool_axis,
        s.q,
        s.manip,
        manip_norm,
        s.isotropy,
        s.torque_ratio,
        s.joint_margin,
        s.achievable_spin_deg,
        s.max_linear_speed_ms,
        s.max_angular_speed_deg_s,
        s.in_target_zone,
        s.meets_approach,
        s.meets_spin,
        s.velocity_feasible,
        s.collision_free,
        s.torque_feasible,
        dex,
        useful,
        useful ? (s.task_reliability > 0.0 ? s.task_reliability : 1.0) : 0.0,
        s.min_clearance_m,
        scaled_manip,
        jpen,
        reach_score,
    });
  }

  const int total_grid = std::max(1, static_cast<int>(target_grid.size()));
  int grid_reach = 0, grid_useful = 0;
  double g_manip = 0.0, g_manip_norm = 0.0, g_iso = 0.0, g_spin = 0.0, g_max_spin = 0.0;
  double g_lin = 0.0, g_ang = 0.0;
  for (const auto& g : target_grid) {
    if (g.reachable) {
      grid_reach++;
      g_manip += g.manipulability;
      g_manip_norm += g.manipulability_norm;
      g_iso += g.isotropy;
      g_spin += g.achievable_spin_deg;
      g_max_spin = std::max(g_max_spin, g.achievable_spin_deg);
      g_lin += g.max_linear_speed_ms;
      g_ang += g.max_angular_speed_deg_s;
      max_torque_overall = std::max(max_torque_overall, g.torque_ratio);
    }
    if (g.useful) grid_useful++;
  }

  const int ns = static_cast<int>(samples.size());
  const double target_cov = (100.0 * grid_useful) / total_grid;
  const double target_reach_pct = (100.0 * grid_reach) / total_grid;

  WorkspaceMetrics m;
  m.total_reachable_volume_liters = total_voxels.size() * voxel_vol_liters;
  m.useful_volume_liters = useful_voxels.size() * voxel_vol_liters;
  m.useful_fraction_pct = ns > 0 ? (100.0 * useful_cnt) / ns : 0.0;
  m.target_coverage_pct = target_cov;
  m.target_reach_only_pct = target_reach_pct;
  m.mean_manipulability = grid_reach > 0 ? g_manip / grid_reach : (ns > 0 ? sum_manip / ns : 0.0);
  m.mean_manipulability_norm = grid_reach > 0 ? g_manip_norm / grid_reach : (ns > 0 ? sum_manip_norm / ns : 0.0);
  m.mean_isotropy = grid_reach > 0 ? g_iso / grid_reach : (ns > 0 ? sum_iso / ns : 0.0);
  m.max_reach_radius_m = max_reach_r > 0.0 ? max_reach_r : meta.max_reach_m;
  m.torque_feasible_pct = payload_over_rated ? 0.0 : (ns > 0 ? (100.0 * torque_pass) / ns : 100.0);
  if (payload_over_rated) {
    max_torque_overall = std::max(max_torque_overall, task.payload_kg / meta.payload_kg);
  }
  m.max_torque_utilization_pct = std::min(500.0, max_torque_overall * 100.0);
  m.collision_free_pct = ns > 0 ? (100.0 * col_pass) / ns : 100.0;
  m.approach_pass_pct = ns > 0 ? (100.0 * app_pass) / ns : 100.0;
  m.roll_pass_pct = (required_spin <= 0.0) ? 100.0 : (ns > 0 ? (100.0 * spin_pass) / ns : 0.0);
  m.mean_achievable_roll_deg = grid_reach > 0 ? g_spin / grid_reach : (ns > 0 ? sum_spin / ns : last_joint_half_deg);
  m.max_achievable_roll_deg = std::max(g_max_spin, max_sample_spin);
  m.velocity_feasible_pct =
      (req_lin_speed <= 0.0 && req_ang_speed <= 0.0 && !enforce_single_branch)
          ? 100.0
          : (ns > 0 ? (100.0 * vel_pass) / ns : 100.0);
  m.mean_max_linear_speed_ms = ns > 0 ? sum_lin / ns : (grid_reach > 0 ? g_lin / grid_reach : 0.0);
  m.mean_max_angular_speed_deg_s = ns > 0 ? sum_ang / ns : (grid_reach > 0 ? g_ang / grid_reach : 0.0);
  m.single_branch_continuous = enforce_single_branch;
  m.blocked_by_velocity_count = blocked_vel;
  m.blocked_by_branch_flip_count = blocked_flip;
  if (eval_cnt > 0) {
    m.mean_clearance_m = sum_clr / eval_cnt;
    m.min_clearance_m = min_clr_overall;
    m.mean_scaled_manipulability = sum_scaled_manip / eval_cnt;
    m.mean_reach_score = sum_reach_score / eval_cnt;
  } else if (grid_useful > 0) {
    double gc = 0.0, gm = 1.0, gs = 0.0, gr = 0.0;
    for (const auto& g : target_grid) {
      if (!g.useful) continue;
      gc += g.min_clearance_m;
      gm = std::min(gm, g.min_clearance_m);
      gs += g.scaled_manipulability;
      gr += g.reach_score;
    }
    m.mean_clearance_m = gc / grid_useful;
    m.min_clearance_m = gm;
    m.mean_scaled_manipulability = gs / grid_useful;
    m.mean_reach_score = gr / grid_useful;
  } else {
    m.mean_clearance_m = 0.0;
    m.min_clearance_m = 0.0;
    m.mean_scaled_manipulability = 0.0;
    m.mean_reach_score = 0.0;
  }

  if (target_cov >= 88.0) m.verdict = "optimal";
  else if (target_cov >= 65.0) m.verdict = "viable";
  else if (target_cov >= 30.0) m.verdict = "marginal";
  else m.verdict = "infeasible";

  const auto home = model.homeAngles();
  for (int i = 0; i < n; ++i) {
    const size_t ui = static_cast<size_t>(i);
    const auto& j = joints[ui];
    const double lo = (j.type == JointType::Continuous) ? -kPi : j.lower;
    const double hi = (j.type == JointType::Continuous) ? kPi : j.upper;
    const double span = std::max(1e-5, hi - lo);
    const double umin = std::isfinite(joint_min_used[ui]) ? joint_min_used[ui] : home[i];
    const double umax = std::isfinite(joint_max_used[ui]) ? joint_max_used[ui] : home[i];
    const double eff = std::max(0.1, j.effort);
    m.joint_utilization.push_back(JointUtilizationStat{
        j.name,
        lo * kRad2Deg,
        hi * kRad2Deg,
        umin * kRad2Deg,
        umax * kRad2Deg,
        std::clamp(((umax - umin) / span) * 100.0, 0.0, 100.0),
        joint_peak_torque[ui],
        eff,
        std::min(200.0, (joint_peak_torque[ui] / eff) * 100.0),
    });
  }

  if (payload_over_rated) {
    std::ostringstream oss;
    oss << std::fixed;
    oss.precision(1);
    oss << "Requested payload (" << task.payload_kg << " kg) exceeds " << meta.name
        << " rated max payload (" << meta.payload_kg << " kg) — zero feasible workspace.";
    m.bottlenecks.push_back(oss.str());
  }
  if (!target_grid.empty()) {
    if (fail_reach > 0) m.bottlenecks.push_back(std::to_string((100 * fail_reach) / total_grid) + "% of target zone is outside kinematic reach.");
    if (fail_app > 0) m.bottlenecks.push_back(std::to_string((100 * fail_app) / total_grid) + "% of target points violate the approach cone.");
    if (fail_col > 0) m.bottlenecks.push_back(std::to_string((100 * fail_col) / total_grid) + "% of target points fail Coal self/obstacle collision checks.");
    if (fail_torque > 0 && !payload_over_rated) m.bottlenecks.push_back(std::to_string((100 * fail_torque) / total_grid) + "% of target points exceed Pinocchio static gravity torque limits.");
    if (fail_vel > 0 || (enforce_single_branch && (blocked_vel > 0 || blocked_flip > 0))) {
      m.bottlenecks.push_back("Velocity/continuity constraints active (" +
                              std::to_string(blocked_flip) + " branch flips & " +
                              std::to_string(blocked_vel) + " velocity spikes blocked).");
    }
    if (fail_spin > 0 && required_spin > 0.0) m.bottlenecks.push_back(std::to_string((100 * fail_spin) / total_grid) + "% of target points cannot complete continuous Tool-Z spin.");
    if (fail_dex > 0) m.bottlenecks.push_back(std::to_string((100 * fail_dex) / total_grid) + "% of target points lie near kinematic singularities.");
  } else if (ns > 0 && !payload_over_rated) {
    // Sample-level bottleneck diagnostics when Target Grid is OFF
    double max_joint_vel_deg = 0.0;
    for (const auto& j : joints) {
      max_joint_vel_deg = std::max(max_joint_vel_deg, j.velocity * kRad2Deg);
    }
    if ((req_lin_speed > 0.0 || req_ang_speed > 0.0) && m.velocity_feasible_pct < 95.0) {
      std::ostringstream oss;
      oss << std::fixed;
      oss.precision(0);
      oss << "TCP speed limit (";
      if (req_lin_speed > 0.0) {
        oss.precision(2);
        oss << req_lin_speed << " m/s";
        if (req_ang_speed > 0.0) oss << ", ";
      }
      if (req_ang_speed > 0.0) {
        oss.precision(0);
        oss << req_ang_speed << "°/s";
      }
      oss.precision(0);
      oss << ") blocked " << std::round(100.0 - m.velocity_feasible_pct) << "% of workspace — "
          << meta.name << " max joint speed is " << std::round(max_joint_vel_deg)
          << "°/s (mean isotropic v=" ;
      oss.precision(2);
      oss << m.mean_max_linear_speed_ms << " m/s, ω=";
      oss.precision(0);
      oss << std::round(m.mean_max_angular_speed_deg_s) << "°/s).";
      m.bottlenecks.push_back(oss.str());
    }
    if (m.torque_feasible_pct < 95.0) {
      m.bottlenecks.push_back(
          std::to_string(static_cast<int>(std::round(100.0 - m.torque_feasible_pct))) +
          "% of workspace exceeded Pinocchio static gravity torque limits.");
    }
    if (required_spin > 0.0 && m.roll_pass_pct < 95.0) {
      m.bottlenecks.push_back(
          std::to_string(static_cast<int>(std::round(100.0 - m.roll_pass_pct))) +
          "% of workspace could not complete continuous ±" +
          std::to_string(static_cast<int>(std::round(required_spin))) + "° Tool-Z spin.");
    }
    if (m.collision_free_pct < 95.0) {
      m.bottlenecks.push_back(
          std::to_string(static_cast<int>(std::round(100.0 - m.collision_free_pct))) +
          "% of workspace failed Coal self/obstacle collision checks.");
    }
    if (m.approach_pass_pct < 95.0) {
      m.bottlenecks.push_back(
          std::to_string(static_cast<int>(std::round(100.0 - m.approach_pass_pct))) +
          "% of workspace violated the requested approach cone.");
    }
  }
  if (m.bottlenecks.empty()) {
    m.bottlenecks.push_back("Workspace satisfies reach, approach, collision, gravity torque, velocity, and dexterity constraints.");
  }

  WorkspaceAnalysisResult res;
  res.robot_id = meta.id;
  res.robot_name = meta.name;
  res.mount = mount;
  res.task = task;
  res.samples = std::move(samples);
  res.target_grid = std::move(target_grid);
  res.metrics = std::move(m);
  emit_progress(86.0, "Solving Surface Nets iso-surface & continuous volumes",
                static_cast<int>(res.samples.size()), static_cast<int>(res.samples.size()));
  res.solved_volume = solveUsefulWorkspaceVolume(
      res.samples, meta, mount, task.min_reachability_pct, task.bubble_shape);
  // Ensure total_reachable_volume_liters uses the same continuous voxel field basis as the
  // solved feasible volume so Reach Env accurately reflects the full nominal 3D volume
  // and always satisfies Feasible <= Reach Env.
  if (!res.samples.empty()) {
    std::vector<WorkspaceSample> all_as_useful = res.samples;
    for (auto& s : all_as_useful) {
      s.useful = true;
      s.task_reliability = 1.0;
    }
    const auto full_env = buildFreeformIsoSurface(all_as_useful, 0.0);
    if (full_env.volume_liters > res.metrics.total_reachable_volume_liters) {
      res.metrics.total_reachable_volume_liters = full_env.volume_liters;
    }
    res.solved_volume.reach_envelope = full_env;
    if (res.solved_volume.active.volume_liters > res.metrics.total_reachable_volume_liters) {
      res.metrics.total_reachable_volume_liters = res.solved_volume.active.volume_liters;
    }
    res.metrics.useful_volume_liters = res.solved_volume.active.volume_liters;
  }
  if (payload_over_rated || (!res.samples.empty() && res.solved_volume.active.volume_liters <= 0.0)) {
    res.metrics.verdict = "infeasible";
  } else if (res.target_grid.empty() && !res.samples.empty()) {
    const double frac =
        res.metrics.total_reachable_volume_liters > 1e-6
            ? res.solved_volume.active.volume_liters / res.metrics.total_reachable_volume_liters
            : 0.0;
    if (frac >= 0.45) res.metrics.verdict = "optimal";
    else if (frac >= 0.15) res.metrics.verdict = "viable";
    else res.metrics.verdict = "marginal";
  }
  res.max_raw_manipulability = max_raw_manip;
  emit_progress(96.0, "Generating decision brief & replay trajectories",
                static_cast<int>(res.samples.size()), static_cast<int>(res.samples.size()));
  res.brief = buildDecisionBrief(meta, res);
  res.compute_time_ms = static_cast<int>(
      std::chrono::duration_cast<std::chrono::milliseconds>(
          std::chrono::steady_clock::now() - t0)
          .count());
  emit_progress(100.0, "Workspace solved",
                static_cast<int>(res.samples.size()), static_cast<int>(res.samples.size()));
  return res;
}

}  // namespace magicreach
