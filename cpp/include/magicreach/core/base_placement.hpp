#pragma once

#include "magicreach/core/ports.hpp"
#include "magicreach/core/types.hpp"
#include "magicreach/core/workpiece_reach.hpp"

#include <vector>

namespace magicreach {

struct BasePlacementCell {
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double coverage_pct{0.0};
  double mean_reach_score{0.0};
  double optimal_yaw_rad{0.0};
  bool valid{false};
};

struct BasePlacementResult {
  std::vector<BasePlacementCell> cells;
  Vec3 best_position{Vec3::Zero()};
  double best_yaw_rad{0.0};
  double best_coverage_pct{0.0};
  double best_score{0.0};
  double current_coverage_pct{0.0};
  double gain_pct{0.0};
  double cell_size_m{0.12};
  int valid_cells{0};
  int total_cells{0};
  int compute_time_ms{0};
};

/**
 * Inverse Reachability Map (IRM) & Optimal Base Placement optimizer inspired by
 * mrudorfer/rm4d (ICRA 2025) and Reuleaux.
 * 1. Builds a fast J1-symmetry-reduced (r, dz) capability lookup table (~160 IK solves).
 * 2. Scores a 2D floor grid around the target zone / workpiece while rejecting obstacle collisions.
 * 3. Runs exact multi-threaded TRAC-IK + Coal + Pinocchio verification over the top 6 cells
 *    plus the current base position to lock in physically verified best_position & gain_pct.
 */
[[nodiscard]] BasePlacementResult computeBasePlacementMap(
    const IKinematicsModel& model,
    const IIkSolver& ik_solver,
    const ICollisionChecker& collision,
    const MountConfig& current_mount,
    const TaskConstraints& task,
    double grid_extent_m = 0.0,
    double cell_size_m = 0.0,
    const WorkpieceReachResult* active_workpiece = nullptr);

}  // namespace magicreach
