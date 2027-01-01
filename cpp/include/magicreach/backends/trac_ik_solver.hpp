#pragma once

#include "magicreach/core/ports.hpp"

#include <kdl/chain.hpp>
#include <kdl/jntarray.hpp>
#include <trac_ik/trac_ik.hpp>

#include <memory>
#include <mutex>

namespace magicreach {

/**
 * Off-the-shelf TRAC-IK (KDL + NLopt SQP) + Orocos KDL LMA implementation of IIkSolver.
 * Supports 4-DOF, 5-DOF, 6-DOF, and 7-DOF arbitrary URDF chains, partial-DOF approach cone
 * bounds via KDL::Twist, and collision/self-collision-aware multi-start selection.
 */
class TracIkSolver final : public IIkSolver {
 public:
  TracIkSolver(std::shared_ptr<const IKinematicsModel> model,
               std::shared_ptr<const ICollisionChecker> collision_checker);

  [[nodiscard]] IkSolution solve(const IkRequest& req) const override;
  [[nodiscard]] std::unique_ptr<IIkSolver> createWorkerClone() const override;

 private:
  TracIkSolver(std::shared_ptr<const IKinematicsModel> model,
               std::shared_ptr<const ICollisionChecker> collision_checker,
               KDL::Chain chain,
               KDL::JntArray q_min,
               KDL::JntArray q_max);
  [[nodiscard]] TRAC_IK::TRAC_IK& getOrBuildTracIk(const MountConfig& mount, bool fast_mode) const;

  [[nodiscard]] bool solveSingleSeed(
      TRAC_IK::TRAC_IK& solver,
      const Eigen::VectorXd& seed,
      const KDL::Frame& target_base_tcp,
      const KDL::Twist& bounds,
      IkSolveStrategy strategy,
      Eigen::VectorXd& out_q) const;

  std::shared_ptr<const IKinematicsModel> model_;
  std::shared_ptr<const ICollisionChecker> collision_;
  KDL::Chain base_to_tip_chain_;
  KDL::JntArray q_min_;
  KDL::JntArray q_max_;
  mutable std::mutex solver_mutex_;
  mutable Vec3 cached_tcp_offset_{1e9, 1e9, 1e9};
  mutable Vec3 cached_tcp_rpy_{1e9, 1e9, 1e9};
  mutable std::unique_ptr<TRAC_IK::TRAC_IK> trac_ik_;
  mutable std::unique_ptr<TRAC_IK::TRAC_IK> trac_ik_fast_;
};

}  // namespace magicreach
