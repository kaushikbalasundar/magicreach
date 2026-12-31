#include "magicreach/core/velocity_polytope.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>

namespace magicreach {

VelocityCapabilities computeVelocityCapabilities(
    const IKinematicsModel& model,
    const ForwardKinematicsState& fk,
    double req_linear_speed_ms,
    double req_angular_speed_deg_s) {
  const int n = model.dof();
  VelocityCapabilities out;
  if (n == 0) {
    out.linear_ratio = req_linear_speed_ms > 0.0 ? 99.0 : 0.0;
    out.angular_ratio = req_angular_speed_deg_s > 0.0 ? 99.0 : 0.0;
    out.feasible = (req_linear_speed_ms <= 0.0 && req_angular_speed_deg_s <= 0.0);
    return out;
  }

  const auto joints = model.joints();
  Eigen::VectorXd qdot_max(n);
  for (int i = 0; i < n; ++i) {
    qdot_max[i] = std::max(0.05, joints[static_cast<size_t>(i)].velocity);
  }

  const bool use_full_6 = (n >= 6);
  const int rows = use_full_6 ? 6 : 3;

  // J_tilde = J * diag(qdot_max) so ||qdot_tilde||_inf <= 1 <=> |qdot_i| <= qdot_max_i
  Eigen::MatrixXd Jt = fk.jacobian_world.topRows(rows) * qdot_max.asDiagonal();
  Eigen::MatrixXd A = Jt * Jt.transpose() + 1e-4 * Eigen::MatrixXd::Identity(rows, rows);

  // M = Jt^+ = Jt^T * A^-1 (n x rows)
  const Eigen::MatrixXd M = Jt.transpose() * A.ldlt().solve(Eigen::MatrixXd::Identity(rows, rows));

  double worst_lin = 0.0;
  for (int k = 0; k < n; ++k) {
    worst_lin = std::max(worst_lin, M.block<1, 3>(k, 0).norm());
  }
  out.max_linear_speed_ms = (worst_lin > 1e-6) ? std::min(10.0, 1.0 / worst_lin) : 0.0;

  double max_ang_rad = 0.0;
  double max_axial_rad = 0.0;
  if (use_full_6) {
    double worst_ang = 0.0;
    double worst_axial = 0.0;
    for (int k = 0; k < n; ++k) {
      const Vec3 mw = M.block<1, 3>(k, 3).transpose();
      worst_ang = std::max(worst_ang, mw.norm());
      worst_axial = std::max(worst_axial, std::abs(mw.dot(fk.tool_axis)));
    }
    max_ang_rad = (worst_ang > 1e-6) ? std::min(25.0, 1.0 / worst_ang) : 0.0;
    max_axial_rad = (worst_axial > 1e-6) ? std::min(25.0, 1.0 / worst_axial) : 0.0;
  } else if (n == 5) {
    // 5-DOF distal roll estimate from last rotational Jacobian column projected onto tool0 +Z
    const Vec3 last_w = fk.jacobian_world.block<3, 1>(3, n - 1);
    max_axial_rad = std::abs(last_w.dot(fk.tool_axis)) * qdot_max[n - 1];
    max_ang_rad = max_axial_rad * 0.5;
  }

  out.max_angular_speed_deg_s = max_ang_rad * kRad2Deg;
  out.max_axial_spin_deg_s = max_axial_rad * kRad2Deg;
  out.linear_ratio =
      (req_linear_speed_ms <= 0.0)
          ? 0.0
          : (out.max_linear_speed_ms > 1e-6 ? req_linear_speed_ms / out.max_linear_speed_ms : 99.0);
  out.angular_ratio =
      (req_angular_speed_deg_s <= 0.0)
          ? 0.0
          : (out.max_angular_speed_deg_s > 1e-4 ? req_angular_speed_deg_s / out.max_angular_speed_deg_s : 99.0);
  out.feasible = (out.linear_ratio <= 1.0 && out.angular_ratio <= 1.0);
  return out;
}

}  // namespace magicreach
