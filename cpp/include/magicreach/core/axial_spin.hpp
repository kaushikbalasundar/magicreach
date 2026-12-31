#pragma once

#include "magicreach/core/ports.hpp"

namespace magicreach {

struct AxialSpinOptions {
  MountConfig mount;
  std::vector<ObstacleBox> obstacles;
  double max_total_span_deg{720.0};
  double step_deg{24.0};
  double position_tolerance_m{0.016};
  double orientation_tolerance_deg{8.5};
  double required_angular_speed_deg_s{0.0};
};

/**
 * Computes the maximum uninterrupted continuous axial rotation Rz(Delta theta_z)
 * about the tool0 +Z axis while holding TCP position and pointing axis fixed,
 * respecting joint limits, self & scene collisions, and URDF joint velocity limits.
 * Uses IIkSolver in Distance mode (TRAC-IK) with null-space continuity.
 */
[[nodiscard]] AxialSpinResult computeContinuousToolZSpin(
    const IKinematicsModel& model,
    const IIkSolver& ik_solver,
    const ICollisionChecker& collision_checker,
    const Eigen::VectorXd& initial_q,
    const AxialSpinOptions& options);

}  // namespace magicreach
