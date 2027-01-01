#include "magicreach/backends/pinocchio_model.hpp"

#include <Eigen/Eigenvalues>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace magicreach {

namespace {

Mat3 rpyToRotation(const Vec3& rpy) {
  return (Eigen::AngleAxisd(rpy.z(), Vec3::UnitZ()) *
          Eigen::AngleAxisd(rpy.y(), Vec3::UnitY()) *
          Eigen::AngleAxisd(rpy.x(), Vec3::UnitX()))
      .toRotationMatrix();
}

Mat3 skewSymmetric(const Vec3& v) {
  Mat3 m;
  m << 0.0, -v.z(), v.y(),
       v.z(), 0.0, -v.x(),
      -v.y(), v.x(), 0.0;
  return m;
}

}  // namespace

Isometry3 MountConfig::worldToBase() const {
  Isometry3 T = Isometry3::Identity();
  T.linear() = rpyToRotation(base_rpy);
  T.translation() = base_position;
  return T;
}

Isometry3 MountConfig::tipToTcp() const {
  Isometry3 T = Isometry3::Identity();
  T.linear() = rpyToRotation(tcp_rpy);
  T.translation() = tcp_offset;
  return T;
}

std::optional<Vec3> ApproachConstraint::targetAxis() const {
  switch (mode) {
    case ApproachMode::Any:
      return std::nullopt;
    case ApproachMode::TopDown:
      return Vec3(0.0, 0.0, -1.0);
    case ApproachMode::BottomUp:
      return Vec3(0.0, 0.0, 1.0);
    case ApproachMode::HorizontalX:
      return Vec3(1.0, 0.0, 0.0);
    case ApproachMode::HorizontalNegX:
      return Vec3(-1.0, 0.0, 0.0);
    case ApproachMode::HorizontalY:
      return Vec3(0.0, 1.0, 0.0);
    case ApproachMode::HorizontalNegY:
      return Vec3(0.0, -1.0, 0.0);
    case ApproachMode::Custom: {
      const double n = axis.norm();
      return n > 1e-9 ? Vec3(axis / n) : Vec3(0.0, 0.0, -1.0);
    }
  }
  return std::nullopt;
}

double ApproachConstraint::errorDeg(const Vec3& tool_axis) const {
  const auto target = targetAxis();
  if (!target.has_value()) return 0.0;
  const double d = std::clamp(tool_axis.normalized().dot(*target), -1.0, 1.0);
  return std::acos(d) * kRad2Deg;
}

std::string toString(ApproachMode mode) {
  switch (mode) {
    case ApproachMode::Any: return "any";
    case ApproachMode::TopDown: return "top-down";
    case ApproachMode::BottomUp: return "bottom-up";
    case ApproachMode::HorizontalX: return "horizontal-x";
    case ApproachMode::HorizontalNegX: return "horizontal-neg-x";
    case ApproachMode::HorizontalY: return "horizontal-y";
    case ApproachMode::HorizontalNegY: return "horizontal-neg-y";
    case ApproachMode::Custom: return "custom";
  }
  return "any";
}

ApproachMode approachModeFromString(const std::string& s) {
  if (s == "top-down") return ApproachMode::TopDown;
  if (s == "bottom-up") return ApproachMode::BottomUp;
  if (s == "horizontal-x") return ApproachMode::HorizontalX;
  if (s == "horizontal-neg-x") return ApproachMode::HorizontalNegX;
  if (s == "horizontal-y") return ApproachMode::HorizontalY;
  if (s == "horizontal-neg-y") return ApproachMode::HorizontalNegY;
  if (s == "custom") return ApproachMode::Custom;
  return ApproachMode::Any;
}

std::string toString(BubbleShape shape) {
  switch (shape) {
    case BubbleShape::Organic: return "organic";
    case BubbleShape::Sphere: return "sphere";
    case BubbleShape::Ellipsoid: return "ellipsoid";
    case BubbleShape::Cylinder: return "cylinder";
    case BubbleShape::Cuboid: return "cuboid";
  }
  return "organic";
}

BubbleShape bubbleShapeFromString(const std::string& s) {
  if (s == "sphere") return BubbleShape::Sphere;
  if (s == "ellipsoid") return BubbleShape::Ellipsoid;
  if (s == "cylinder") return BubbleShape::Cylinder;
  if (s == "cuboid") return BubbleShape::Cuboid;
  return BubbleShape::Organic;
}

PinocchioModel::PinocchioModel(RobotMetadata meta) : meta_(std::move(meta)) {
  if (meta_.urdf_xml.empty()) {
    throw std::invalid_argument("PinocchioModel requires non-empty URDF XML");
  }
  pinocchio::urdf::buildModelFromXML(meta_.urdf_xml, model_);
  data_ = pinocchio::Data(model_);

  // Resolve tip frame (fallback to last BODY frame if tip_link is absent)
  if (!meta_.tip_link.empty() && model_.existFrame(meta_.tip_link)) {
    tip_frame_id_ = model_.getFrameId(meta_.tip_link);
  } else {
    tip_frame_id_ = 0;
    for (pinocchio::FrameIndex f = 0; f < model_.frames.size(); ++f) {
      if (model_.frames[f].type == pinocchio::BODY) {
        tip_frame_id_ = f;
        meta_.tip_link = model_.frames[f].name;
      }
    }
  }

  // Resolve base frame name
  if (meta_.base_link.empty() || !model_.existFrame(meta_.base_link)) {
    for (pinocchio::FrameIndex f = 0; f < model_.frames.size(); ++f) {
      if (model_.frames[f].type == pinocchio::BODY && model_.frames[f].parentJoint == 0) {
        meta_.base_link = model_.frames[f].name;
        break;
      }
    }
  }

  // Extract ordered active joints from Pinocchio model (j = 1..njoints-1)
  for (pinocchio::JointIndex j = 1; j < static_cast<pinocchio::JointIndex>(model_.njoints); ++j) {
    const int nq = model_.joints[j].nq();
    const int nv = model_.joints[j].nv();
    if (nv != 1) continue;
    const int idx_q = model_.joints[j].idx_q();
    const int idx_v = model_.joints[j].idx_v();

    JointSpec spec;
    spec.name = model_.names[j];
    const std::string jshort = model_.joints[j].shortname();
    if (nq == 2) {
      spec.type = JointType::Continuous;
      spec.lower = -kPi;
      spec.upper = kPi;
    } else if (jshort.find("JointModelP") != std::string::npos) {
      spec.type = JointType::Prismatic;
      spec.lower = model_.lowerPositionLimit[idx_q];
      spec.upper = model_.upperPositionLimit[idx_q];
    } else {
      spec.type = JointType::Revolute;
      double lo = model_.lowerPositionLimit[idx_q];
      double hi = model_.upperPositionLimit[idx_q];
      if (!std::isfinite(lo) || lo < -100.0) lo = -kPi;
      if (!std::isfinite(hi) || hi > 100.0) hi = kPi;
      spec.lower = lo;
      spec.upper = hi;
    }

    double eff = model_.effortLimit[idx_v];
    double vel = model_.velocityLimit[idx_v];
    spec.effort = (std::isfinite(eff) && eff > 0.05 && eff < 1e6) ? eff : 50.0;
    spec.velocity = (std::isfinite(vel) && vel > 0.05 && vel < 1e4) ? vel : 2.0;

    joints_.push_back(spec);
    active_to_pin_joint_id_.push_back(static_cast<int>(j));
    active_to_pin_idx_q_.push_back(idx_q);
    active_to_pin_nq_.push_back(nq);
    active_to_pin_idx_v_.push_back(idx_v);
  }

  meta_.dof = static_cast<int>(joints_.size());

  // Walk ancestor BODY frames from base -> tip for accurate chain_positions
  std::vector<pinocchio::FrameIndex> rev_frames;
  pinocchio::FrameIndex cur = tip_frame_id_;
  int guard = 0;
  while (guard++ < 128) {
    rev_frames.push_back(cur);
    if (cur == 0) break;
    const auto parent_f = model_.frames[cur].parentFrame;
    if (parent_f == cur) break;
    cur = parent_f;
  }
  std::reverse(rev_frames.begin(), rev_frames.end());
  for (auto f : rev_frames) {
    if (model_.frames[f].type == pinocchio::BODY || f == tip_frame_id_) {
      chain_frame_ids_.push_back(f);
    }
  }
  if (chain_frame_ids_.empty()) {
    chain_frame_ids_.push_back(0);
    chain_frame_ids_.push_back(tip_frame_id_);
  }

  // Compute characteristic chain length (sum of link segment lengths at zero config, per reach_ros2)
  {
    const Eigen::VectorXd q_zero = pinocchio::neutral(model_);
    pinocchio::forwardKinematics(model_, data_, q_zero);
    pinocchio::updateFramePlacements(model_, data_);
    double char_len = 0.0;
    for (size_t i = 1; i < chain_frame_ids_.size(); ++i) {
      char_len += (data_.oMf[chain_frame_ids_[i]].translation() -
                   data_.oMf[chain_frame_ids_[i - 1]].translation())
                      .norm();
    }
    meta_.characteristic_length_m = std::max(0.20, char_len > 0.05 ? char_len : meta_.max_reach_m);
  }

  // Ensure home angles match active DOF and lie strictly inside joint limits
  if (static_cast<int>(meta_.home_angles_rad.size()) != meta_.dof) {
    meta_.home_angles_rad.assign(meta_.dof, 0.0);
    for (int i = 0; i < meta_.dof; ++i) {
      if (joints_[i].type != JointType::Continuous) {
        meta_.home_angles_rad[i] = 0.5 * (joints_[i].lower + joints_[i].upper);
      }
    }
  } else {
    for (int i = 0; i < meta_.dof; ++i) {
      if (joints_[i].type != JointType::Continuous) {
        meta_.home_angles_rad[i] =
            std::clamp(meta_.home_angles_rad[i], joints_[i].lower, joints_[i].upper);
      }
    }
  }
}

Eigen::VectorXd PinocchioModel::homeAngles() const {
  Eigen::VectorXd q(joints_.size());
  for (size_t i = 0; i < joints_.size(); ++i) {
    q[static_cast<Eigen::Index>(i)] = meta_.home_angles_rad[i];
  }
  return q;
}

Eigen::VectorXd PinocchioModel::clampToLimits(const Eigen::VectorXd& q) const {
  Eigen::VectorXd out = Eigen::VectorXd::Zero(joints_.size());
  for (size_t i = 0; i < joints_.size(); ++i) {
    double val = i < static_cast<size_t>(q.size()) ? q[static_cast<Eigen::Index>(i)] : 0.0;
    if (joints_[i].type != JointType::Continuous) {
      val = std::clamp(val, joints_[i].lower, joints_[i].upper);
    }
    out[static_cast<Eigen::Index>(i)] = val;
  }
  return out;
}

double PinocchioModel::minJointMargin(const Eigen::VectorXd& q) const {
  double min_margin = 1.0;
  for (size_t i = 0; i < joints_.size(); ++i) {
    if (joints_[i].type == JointType::Continuous) continue;
    const double span = joints_[i].upper - joints_[i].lower;
    if (span <= 1e-6) continue;
    const double qi = i < static_cast<size_t>(q.size()) ? q[static_cast<Eigen::Index>(i)] : 0.0;
    const double dist = std::min(qi - joints_[i].lower, joints_[i].upper - qi);
    min_margin = std::min(min_margin, std::max(0.0, dist / span));
  }
  return min_margin;
}

Eigen::VectorXd PinocchioModel::toPinocchioQ(const Eigen::VectorXd& q_rad) const {
  Eigen::VectorXd q_pin = pinocchio::neutral(model_);
  for (size_t i = 0; i < joints_.size(); ++i) {
    const double val =
        i < static_cast<size_t>(q_rad.size()) ? q_rad[static_cast<Eigen::Index>(i)] : 0.0;
    const int idx_q = active_to_pin_idx_q_[i];
    if (active_to_pin_nq_[i] == 2) {
      q_pin[idx_q] = std::cos(val);
      q_pin[idx_q + 1] = std::sin(val);
    } else {
      q_pin[idx_q] = std::clamp(val, joints_[i].lower, joints_[i].upper);
    }
  }
  return q_pin;
}

ForwardKinematicsState PinocchioModel::computeForwardKinematics(
    const Eigen::VectorXd& q, const MountConfig& mount) const {
  const Eigen::VectorXd q_pin = toPinocchioQ(q);
  const Isometry3 T_world_base = mount.worldToBase();
  const Isometry3 T_tip_tcp = mount.tipToTcp();

  ForwardKinematicsState out;
  const int n = dof();
  out.jacobian_world = Eigen::Matrix<double, 6, Eigen::Dynamic>::Zero(6, n);

  // Thread-local stack pinocchio::Data makes computeForwardKinematics 100% lock-free in parallel workers
  pinocchio::Data local_data(model_);
  pinocchio::computeJointJacobians(model_, local_data, q_pin);
  pinocchio::updateFramePlacements(model_, local_data);

  out.chain_positions.reserve(chain_frame_ids_.size() + 1);
  for (auto fid : chain_frame_ids_) {
    const Vec3 p_base = local_data.oMf[fid].translation();
    out.chain_positions.push_back(T_world_base * p_base);
  }

  Isometry3 T_base_tip = Isometry3::Identity();
  T_base_tip.linear() = local_data.oMf[tip_frame_id_].rotation();
  T_base_tip.translation() = local_data.oMf[tip_frame_id_].translation();

  out.tcp_pose = T_world_base * T_base_tip * T_tip_tcp;
  out.tcp_position = out.tcp_pose.translation();
  out.tool_axis = out.tcp_pose.linear().col(2).normalized();
  out.chain_positions.push_back(out.tcp_position);

  // Analytical 6xnv Jacobian at tip frame in base-aligned coordinates
  pinocchio::Data::Matrix6x J_pin = pinocchio::Data::Matrix6x::Zero(6, model_.nv);
  pinocchio::getFrameJacobian(model_, local_data, tip_frame_id_,
                              pinocchio::LOCAL_WORLD_ALIGNED, J_pin);

  // Shift linear velocity from tip origin to TCP offset: v_tcp = v_tip + omega x r_tcp = v_tip - [r_tcp]_x * omega
  const Vec3 r_tcp_base = T_base_tip.linear() * mount.tcp_offset;
  const Mat3 skew_r = skewSymmetric(r_tcp_base);
  const Mat3 R_wb = T_world_base.linear();

  for (int i = 0; i < n; ++i) {
    const int iv = active_to_pin_idx_v_[static_cast<size_t>(i)];
    const Vec3 jv_tip = J_pin.block<3, 1>(0, iv);
    const Vec3 jw_tip = J_pin.block<3, 1>(3, iv);
    const Vec3 jv_tcp_base = jv_tip - skew_r * jw_tip;
    out.jacobian_world.block<3, 1>(0, i) = R_wb * jv_tcp_base;
    out.jacobian_world.block<3, 1>(3, i) = R_wb * jw_tip;
  }

  return out;
}

ManipulabilityEllipsoid PinocchioModel::computeManipulability(
    const ForwardKinematicsState& fk) const {
  ManipulabilityEllipsoid ell;
  const auto Jv = fk.jacobian_world.topRows<3>();
  const Mat3 M = Jv * Jv.transpose();

  Eigen::SelfAdjointEigenSolver<Mat3> es(M);
  const Vec3 evals = es.eigenvalues().cwiseMax(0.0);
  const Mat3 evecs = es.eigenvectors();

  // Sort descending (SelfAdjointEigenSolver returns ascending order)
  for (int i = 0; i < 3; ++i) {
    const int src = 2 - i;
    ell.radii[i] = std::sqrt(evals[src]);
    ell.axes[i] = evecs.col(src).normalized();
  }
  ell.yoshikawa = ell.radii[0] * ell.radii[1] * ell.radii[2];
  const double iso_v =
      ell.radii[0] > 1e-9 ? std::clamp(ell.radii[2] / ell.radii[0], 0.0, 1.0) : 0.0;

  // For >= 6-DOF arms, also evaluate the full 6-DOF dimensionless Jacobian J_scaled = [Jv; L_c * Jw]
  // so wrist singularities (e.g. A6 -> 0 on KUKA / J5 -> 0 on 6-DOF) and overhead shoulder
  // singularities are captured alongside translational elbow/boundary singularities.
  double iso_full = iso_v;
  if (fk.jacobian_world.cols() >= 6) {
    const double Lc = std::clamp(meta_.max_reach_m * 0.35, 0.14, 0.35);
    Eigen::Matrix<double, 6, Eigen::Dynamic> J_scaled = fk.jacobian_world;
    J_scaled.bottomRows<3>() *= Lc;
    const Eigen::Matrix<double, 6, 6> M6 = J_scaled * J_scaled.transpose();
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> es6(M6);
    const double lmin = std::max(0.0, es6.eigenvalues()[0]);
    const double lmax = std::max(1e-12, es6.eigenvalues()[5]);
    const double iso_6 = std::clamp(std::sqrt(lmin / lmax), 0.0, 1.0);
    // Weight full 6-DOF inverse condition number so true wrist singularities (kappa_6 > 18)
    // and translational elbow/shoulder singularities (kappa_v > 12) both surface clearly.
    iso_full = std::min(iso_v, iso_6 * 1.45);
  }
  ell.isotropy = std::clamp(iso_full, 0.0, 1.0);
  return ell;
}

std::pair<Eigen::VectorXd, double> PinocchioModel::computeStaticTorques(
    const Eigen::VectorXd& q, const ForwardKinematicsState& fk,
    const MountConfig& mount, double payload_kg) const {
  const int n = dof();
  Eigen::VectorXd torques = Eigen::VectorXd::Zero(n);
  if (n == 0) return {torques, 0.0};

  const Eigen::VectorXd q_pin = toPinocchioQ(q);
  const Vec3 g_world(0.0, 0.0, -9.81);
  const Mat3 R_wb = mount.worldToBase().linear();

  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    // Rotate world gravity vector into robot base frame for ceiling/wall/tilted mounts
    pinocchio::Model& mutable_model = const_cast<pinocchio::Model&>(model_);
    mutable_model.gravity.linear(R_wb.transpose() * g_world);
    const Eigen::VectorXd g_pin = pinocchio::computeGeneralizedGravity(mutable_model, data_, q_pin);
    for (int i = 0; i < n; ++i) {
      torques[i] = g_pin[active_to_pin_idx_v_[static_cast<size_t>(i)]];
    }
  }

  // Add static holding torque from TCP payload mass: tau_hold = -Jv^T * (m_payload * g_world)
  if (payload_kg > 0.0) {
    const Vec3 f_payload = payload_kg * g_world;
    torques -= fk.jacobian_world.topRows<3>().transpose() * f_payload;
  }

  double max_ratio = 0.0;
  for (int i = 0; i < n; ++i) {
    const double lim = std::max(0.1, joints_[static_cast<size_t>(i)].effort);
    max_ratio = std::max(max_ratio, std::abs(torques[i]) / lim);
  }
  // Enforce manufacturer rated maximum payload (structural/gearbox/brake/controller rating)
  // across all solvers, IK probes, target grids, and mount/arm comparisons.
  if (meta_.payload_kg > 0.0 && payload_kg > meta_.payload_kg + 1e-6) {
    max_ratio = std::max(max_ratio, payload_kg / meta_.payload_kg);
  }
  return {torques, max_ratio};
}

std::vector<std::pair<std::string, Isometry3>> PinocchioModel::computeAllBodyPosesWorld(
    const Eigen::VectorXd& q, const MountConfig& mount) const {
  const Eigen::VectorXd q_pin = toPinocchioQ(q);
  const Isometry3 T_wb = mount.worldToBase();
  std::vector<std::pair<std::string, Isometry3>> out;

  std::lock_guard<std::mutex> lock(data_mutex_);
  pinocchio::forwardKinematics(model_, data_, q_pin);
  pinocchio::updateFramePlacements(model_, data_);

  out.reserve(model_.frames.size());
  for (pinocchio::FrameIndex f = 0; f < model_.frames.size(); ++f) {
    if (model_.frames[f].type != pinocchio::BODY) continue;
    Isometry3 T_bf = Isometry3::Identity();
    T_bf.linear() = data_.oMf[f].rotation();
    T_bf.translation() = data_.oMf[f].translation();
    out.emplace_back(model_.frames[f].name, T_wb * T_bf);
  }
  return out;
}

}  // namespace magicreach
