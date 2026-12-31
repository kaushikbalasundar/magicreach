#pragma once

#include "magicreach/core/ports.hpp"

#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>

#include <memory>
#include <mutex>

namespace magicreach {

/**
 * Pinocchio-backed implementation of IKinematicsModel.
 * Uses pinocchio::urdf::buildModelFromXML, analytical frame Jacobians,
 * and exact Pinocchio generalized gravity (supporting arbitrary world mount orientations).
 */
class PinocchioModel final : public IKinematicsModel {
 public:
  explicit PinocchioModel(RobotMetadata meta);

  [[nodiscard]] const RobotMetadata& metadata() const override { return meta_; }
  [[nodiscard]] std::span<const JointSpec> joints() const override { return joints_; }
  [[nodiscard]] int dof() const override { return static_cast<int>(joints_.size()); }
  [[nodiscard]] Eigen::VectorXd homeAngles() const override;
  [[nodiscard]] Eigen::VectorXd clampToLimits(const Eigen::VectorXd& q) const override;
  [[nodiscard]] double minJointMargin(const Eigen::VectorXd& q) const override;

  [[nodiscard]] ForwardKinematicsState computeForwardKinematics(
      const Eigen::VectorXd& q, const MountConfig& mount) const override;

  [[nodiscard]] ManipulabilityEllipsoid computeManipulability(
      const ForwardKinematicsState& fk) const override;

  [[nodiscard]] std::pair<Eigen::VectorXd, double> computeStaticTorques(
      const Eigen::VectorXd& q, const ForwardKinematicsState& fk,
      const MountConfig& mount, double payload_kg) const override;

  [[nodiscard]] const pinocchio::Model& rawModel() const { return model_; }

  [[nodiscard]] std::vector<std::pair<std::string, Isometry3>> computeAllBodyPosesWorld(
      const Eigen::VectorXd& q, const MountConfig& mount) const;

 private:
  [[nodiscard]] Eigen::VectorXd toPinocchioQ(const Eigen::VectorXd& q_rad) const;

  RobotMetadata meta_;
  pinocchio::Model model_;
  pinocchio::FrameIndex tip_frame_id_{0};
  std::vector<pinocchio::FrameIndex> chain_frame_ids_;
  std::vector<JointSpec> joints_;
  std::vector<int> active_to_pin_joint_id_;
  std::vector<int> active_to_pin_idx_q_;
  std::vector<int> active_to_pin_nq_;
  std::vector<int> active_to_pin_idx_v_;
  mutable std::mutex data_mutex_;
  mutable pinocchio::Data data_;
};

}  // namespace magicreach
