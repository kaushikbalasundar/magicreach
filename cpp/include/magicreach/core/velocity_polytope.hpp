#pragma once

#include "magicreach/core/ports.hpp"

namespace magicreach {

/**
 * Computes guaranteed worst-case isotropic linear (m/s), angular (deg/s), and axial spin (deg/s)
 * TCP speeds within the URDF joint-velocity polytope via the velocity-weighted pseudoinverse
 * J_W^+ = D_v^2 J^T (J D_v^2 J^T + lambda^2 I)^-1, D_v = diag(qdot_max).
 */
[[nodiscard]] VelocityCapabilities computeVelocityCapabilities(
    const IKinematicsModel& model,
    const ForwardKinematicsState& fk,
    double req_linear_speed_ms = 0.0,
    double req_angular_speed_deg_s = 0.0);

}  // namespace magicreach
