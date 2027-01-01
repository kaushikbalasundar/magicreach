#pragma once

#include "magicreach/core/types.hpp"

#include <memory>
#include <span>

namespace magicreach {

/**
 * Pure domain port for rigid-body kinematics, analytical Jacobians, and gravity/dynamics.
 * Implemented by PinocchioModel (ros-lyrical-pinocchio).
 */
class IKinematicsModel {
 public:
  virtual ~IKinematicsModel() = default;

  [[nodiscard]] virtual const RobotMetadata& metadata() const = 0;
  [[nodiscard]] virtual std::span<const JointSpec> joints() const = 0;
  [[nodiscard]] virtual int dof() const = 0;
  [[nodiscard]] virtual Eigen::VectorXd homeAngles() const = 0;
  [[nodiscard]] virtual Eigen::VectorXd clampToLimits(const Eigen::VectorXd& q) const = 0;
  [[nodiscard]] virtual double minJointMargin(const Eigen::VectorXd& q) const = 0;

  [[nodiscard]] virtual ForwardKinematicsState computeForwardKinematics(
      const Eigen::VectorXd& q, const MountConfig& mount) const = 0;

  [[nodiscard]] virtual ManipulabilityEllipsoid computeManipulability(
      const ForwardKinematicsState& fk) const = 0;

  /**
   * Computes static gravity holding torques (N*m) for links + TCP payload
   * and returns (torques_nm, max_torque_ratio).
   */
  [[nodiscard]] virtual std::pair<Eigen::VectorXd, double> computeStaticTorques(
      const Eigen::VectorXd& q, const ForwardKinematicsState& fk,
      const MountConfig& mount, double payload_kg) const = 0;
};

/**
 * Pure domain port for 3D self-collision and scene-obstacle collision checking.
 * Implemented by CoalCollisionChecker (ros-lyrical-coal / FCL).
 */
class ICollisionChecker {
 public:
  virtual ~ICollisionChecker() = default;

  [[nodiscard]] virtual CollisionResult checkSelfCollision(
      const ForwardKinematicsState& fk) const = 0;

  [[nodiscard]] virtual CollisionResult checkAllCollisions(
      const ForwardKinematicsState& fk,
      std::span<const ObstacleBox> obstacles,
      double link_radius = 0.025,
      double required_clearance_m = 0.0) const = 0;
};

/**
 * Pure domain port for inverse kinematics.
 * Implemented by TracIkSolver (ros-lyrical-trac-ik-lib + orocos-kdl).
 */
class IIkSolver {
 public:
  virtual ~IIkSolver() = default;

  [[nodiscard]] virtual IkSolution solve(const IkRequest& req) const = 0;

  /** Creates a lightweight thread-private clone for lock-free parallel IK solving. */
  [[nodiscard]] virtual std::unique_ptr<IIkSolver> createWorkerClone() const = 0;
};

}  // namespace magicreach
