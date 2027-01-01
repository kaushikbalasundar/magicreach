#include "magicreach/core/axial_spin.hpp"

#include <algorithm>
#include <cmath>

namespace magicreach {

AxialSpinResult computeContinuousToolZSpin(
    const IKinematicsModel& model,
    const IIkSolver& ik_solver,
    const ICollisionChecker& collision_checker,
    const Eigen::VectorXd& initial_q,
    const AxialSpinOptions& options) {
  const int n = model.dof();
  if (n < 5) return {};

  const Eigen::VectorXd q0 = model.clampToLimits(initial_q);
  const auto fk0 = model.computeForwardKinematics(q0, options.mount);
  if (!collision_checker.checkAllCollisions(fk0, options.obstacles).collision_free) {
    return {};
  }

  const Vec3 p0 = fk0.tcp_position;
  const Mat3 R0 = fk0.tcp_pose.linear();
  const auto joints = model.joints();
  const double step_deg = std::max(5.0, options.step_deg);
  const double max_jump_rad = std::max(step_deg * 2.5, 45.0) * kDeg2Rad;

  // Fast exact analytical check: if the distal flange joint (n-1) is purely coaxial with tool0 +Z
  // (zero TCP linear velocity and angular axis parallel to tool_axis), spinning about tool0 +Z
  // within that joint's mechanical limits requires ZERO numerical IK calls!
  const auto& j_last = joints[static_cast<size_t>(n - 1)];
  const Vec3 jv_last = fk0.jacobian_world.block<3, 1>(0, n - 1);
  const Vec3 jw_last = fk0.jacobian_world.block<3, 1>(3, n - 1);
  const bool coaxial_flange =
      (jv_last.norm() < 2e-3) && (std::abs(jw_last.dot(fk0.tool_axis)) > 0.995);

  if (coaxial_flange) {
    const bool speed_ok =
        (options.required_angular_speed_deg_s <= 0.0) ||
        (j_last.velocity * kRad2Deg >= options.required_angular_speed_deg_s * 0.95);
    if (speed_ok) {
      double pos_a = 0.0;
      double neg_a = 0.0;
      if (j_last.type == JointType::Continuous) {
        pos_a = options.max_total_span_deg * 0.5;
        neg_a = options.max_total_span_deg * 0.5;
      } else {
        const double sign = (jw_last.dot(fk0.tool_axis) >= 0.0) ? 1.0 : -1.0;
        const double up_deg = std::max(0.0, (j_last.upper - q0[n - 1]) * kRad2Deg);
        const double lo_deg = std::max(0.0, (q0[n - 1] - j_last.lower) * kRad2Deg);
        pos_a = (sign > 0.0) ? up_deg : lo_deg;
        neg_a = (sign > 0.0) ? lo_deg : up_deg;
      }
      const double total_a = std::min(options.max_total_span_deg, pos_a + neg_a);
      // If pure flange rotation already covers the full requested span (or arm is non-redundant 6-DOF
      // where TCP pose is fixed so no other joint can add axial spin), return immediately in < 1 us!
      if (total_a >= options.max_total_span_deg - 1.0 || n <= 6) {
        return AxialSpinResult{pos_a, neg_a, total_a, 0.5 * total_a};
      }
    }
  }

  auto sweep = [&](int dir, double max_dir_deg) -> double {
    Eigen::VectorXd q_cur = q0;
    const int max_steps = static_cast<int>(std::ceil(max_dir_deg / step_deg));
    double achieved = 0.0;

    for (int s = 1; s <= max_steps; ++s) {
      const double phi_deg = std::min(max_dir_deg, s * step_deg);
      const double phi = dir * phi_deg * kDeg2Rad;
      const Mat3 R_des = R0 * Eigen::AngleAxisd(phi, Vec3::UnitZ()).toRotationMatrix();

      IkRequest req;
      req.target_position = p0;
      req.target_orientation = R_des;
      req.mount = options.mount;
      req.seed = q_cur;
      req.obstacles = options.obstacles;
      req.position_tolerance_m = options.position_tolerance_m;
      req.orientation_tolerance_rad = options.orientation_tolerance_deg * kDeg2Rad;
      req.timeout_sec = 0.0012;
      req.multi_start = false;
      req.strategy = IkSolveStrategy::Distance;

      const auto sol = ik_solver.solve(req);
      if (!sol.success || !sol.collision.collision_free) break;

      // Enforce joint continuity (no branch flips during axial spin)
      const double max_dq = (sol.joint_angles - q_cur).cwiseAbs().maxCoeff();
      if (max_dq > max_jump_rad) break;

      // Enforce URDF joint velocity limits along the spin step when rotational speed is required
      if (options.required_angular_speed_deg_s > 0.0) {
        const double dt_step = step_deg / options.required_angular_speed_deg_s;
        bool vel_ok = true;
        for (int k = 0; k < n; ++k) {
          const double v_lim = std::max(0.05, joints[static_cast<size_t>(k)].velocity);
          if (std::abs(sol.joint_angles[k] - q_cur[k]) / dt_step > v_lim * 1.05) {
            vel_ok = false;
            break;
          }
        }
        if (!vel_ok) break;
      }

      q_cur = sol.joint_angles;
      achieved = phi_deg;
    }
    return achieved;
  };

  const double cap_side = std::min(options.max_total_span_deg,
                                   std::max(400.0, options.max_total_span_deg * 0.78));
  const double pos = sweep(+1, cap_side);
  const double neg_budget = std::min(
      cap_side,
      std::max(options.max_total_span_deg - pos + step_deg, options.max_total_span_deg * 0.5));
  const double neg = sweep(-1, neg_budget);
  const double total = std::min(options.max_total_span_deg, pos + neg);

  return AxialSpinResult{pos, neg, total, 0.5 * total};
}

}  // namespace magicreach
