#pragma once

#include "magicreach/core/ports.hpp"

namespace magicreach {

struct WorkspaceAnalyzeOptions {
  int sample_count{2000};
  std::array<int, 3> target_grid_dims{4, 4, 3};
  uint32_t seed{42};
  bool fast_target_only{false};
};

/**
 * Runs complete workspace analysis:
 *   - Monte Carlo FK sampling OR 4-quadrant 6-connected Single-Branch BFS Flood-Fill
 *   - Structured target-zone IK probe grid
 *   - Velocity polytope, Coal self & obstacle collision, Pinocchio gravity torque, Tool-Z spin
 */
[[nodiscard]] WorkspaceAnalysisResult analyzeWorkspace(
    const IKinematicsModel& model,
    const IIkSolver& ik_solver,
    const ICollisionChecker& collision_checker,
    const MountConfig& mount,
    const TaskConstraints& task,
    const WorkspaceAnalyzeOptions& options = {});

}  // namespace magicreach
