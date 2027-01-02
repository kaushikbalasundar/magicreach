#include "magicreach/backends/trac_ik_solver.hpp"
#include "magicreach/core/velocity_polytope.hpp"

#include <kdl/tree.hpp>
#include <kdl_parser/kdl_parser.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace magicreach {

namespace {

KDL::Frame toKdlFrame(const Isometry3& T) {
  const Mat3& R = T.linear();
  const Vec3& p = T.translation();
  return KDL::Frame(
      KDL::Rotation(R(0, 0), R(0, 1), R(0, 2),
                    R(1, 0), R(1, 1), R(1, 2),
                    R(2, 0), R(2, 1), R(2, 2)),
      KDL::Vector(p.x(), p.y(), p.z()));
}

Mat3 frameFromZAxis(const Vec3& z_in) {
  const Vec3 z = z_in.normalized();
  const Vec3 ref = (std::abs(z.x()) < 0.85) ? Vec3::UnitX() : Vec3::UnitY();
  const Vec3 x = ref.cross(z).normalized();
  const Vec3 y = z.cross(x).normalized();
  Mat3 R;
  R.col(0) = x;
  R.col(1) = y;
  R.col(2) = z;
  return R;
}

TRAC_IK::SolveType toTracSolveType(IkSolveStrategy s) {
  switch (s) {
    case IkSolveStrategy::Speed: return TRAC_IK::Speed;
    case IkSolveStrategy::Distance: return TRAC_IK::Distance;
    case IkSolveStrategy::Manipulability: return TRAC_IK::Manip1;
  }
  return TRAC_IK::Speed;
}

}  // namespace

TracIkSolver::TracIkSolver(
    std::shared_ptr<const IKinematicsModel> model,
    std::shared_ptr<const ICollisionChecker> collision_checker)
    : model_(std::move(model)), collision_(std::move(collision_checker)) {
  const auto& meta = model_->metadata();
  KDL::Tree tree;
  if (!kdl_parser::treeFromString(meta.urdf_xml, tree)) {
    throw std::runtime_error("kdl_parser failed to parse URDF for " + meta.id);
  }
  if (!tree.getChain(meta.base_link, meta.tip_link, base_to_tip_chain_)) {
    throw std::runtime_error("Failed to extract KDL chain from " + meta.base_link +
                             " to " + meta.tip_link);
  }

  const auto joints = model_->joints();
  const unsigned int nj = base_to_tip_chain_.getNrOfJoints();
  q_min_.resize(nj);
  q_max_.resize(nj);
  for (unsigned int i = 0; i < nj; ++i) {
    if (i < joints.size()) {
      q_min_(i) = (joints[i].type == JointType::Continuous) ? -2.0 * kPi : joints[i].lower;
      q_max_(i) = (joints[i].type == JointType::Continuous) ? 2.0 * kPi : joints[i].upper;
    } else {
      q_min_(i) = -kPi;
      q_max_(i) = kPi;
    }
  }
}

TracIkSolver::TracIkSolver(
    std::shared_ptr<const IKinematicsModel> model,
    std::shared_ptr<const ICollisionChecker> collision_checker,
    KDL::Chain chain,
    KDL::JntArray q_min,
    KDL::JntArray q_max)
    : model_(std::move(model)),
      collision_(std::move(collision_checker)),
      base_to_tip_chain_(std::move(chain)),
      q_min_(std::move(q_min)),
      q_max_(std::move(q_max)) {}

std::unique_ptr<IIkSolver> TracIkSolver::createWorkerClone() const {
  return std::unique_ptr<IIkSolver>(
      new TracIkSolver(model_, collision_, base_to_tip_chain_, q_min_, q_max_));
}

TRAC_IK::TRAC_IK& TracIkSolver::getOrBuildTracIk(const MountConfig& mount, bool fast_mode) const {
  const bool tcp_changed =
      (mount.tcp_offset - cached_tcp_offset_).norm() > 1e-6 ||
      (mount.tcp_rpy - cached_tcp_rpy_).norm() > 1e-6;
  if (tcp_changed) {
    trac_ik_.reset();
    trac_ik_fast_.reset();
    cached_tcp_offset_ = mount.tcp_offset;
    cached_tcp_rpy_ = mount.tcp_rpy;
  }

  auto& slot = fast_mode ? trac_ik_fast_ : trac_ik_;
  if (!slot) {
    KDL::Chain chain_with_tcp = base_to_tip_chain_;
    chain_with_tcp.addSegment(
        KDL::Segment("magicreach_tcp", KDL::Joint(KDL::Joint::None), toKdlFrame(mount.tipToTcp())));
    const double max_time = fast_mode ? 0.0012 : 0.005;
    const double eps = fast_mode ? 5e-4 : 1e-4;
    slot = std::make_unique<TRAC_IK::TRAC_IK>(
        chain_with_tcp, q_min_, q_max_, max_time, eps, TRAC_IK::Speed);
  }
  return *slot;
}

bool TracIkSolver::solveSingleSeed(
    TRAC_IK::TRAC_IK& solver,
    const Eigen::VectorXd& seed,
    const KDL::Frame& target_base_tcp,
    const KDL::Twist& bounds,
    IkSolveStrategy strategy,
    Eigen::VectorXd& out_q) const {
  const unsigned int nj = base_to_tip_chain_.getNrOfJoints();
  KDL::JntArray q_init(nj);
  KDL::JntArray q_out(nj);
  for (unsigned int i = 0; i < nj; ++i) {
    q_init(i) = (i < static_cast<unsigned int>(seed.size()))
                    ? std::clamp(seed[static_cast<Eigen::Index>(i)], q_min_(i), q_max_(i))
                    : 0.0;
  }

  solver.SetSolveType(toTracSolveType(strategy));
  const int rc = solver.CartToJnt(q_init, target_base_tcp, q_out, bounds);

  out_q.resize(nj);
  for (unsigned int i = 0; i < nj; ++i) {
    out_q[static_cast<Eigen::Index>(i)] = std::clamp(q_out(i), q_min_(i), q_max_(i));
  }
  return rc >= 0;
}

IkSolution TracIkSolver::solve(const IkRequest& req) const {
  const int n = model_->dof();
  const auto joints = model_->joints();
  const Isometry3 T_world_base = req.mount.worldToBase();

  // Construct desired world TCP frame and KDL::Twist tolerances directly at TCP origin!
  Isometry3 T_world_tcp = Isometry3::Identity();
  T_world_tcp.translation() = req.target_position;

  std::optional<Vec3> approach_axis;
  double max_tilt_deg = 180.0;
  KDL::Twist bounds = KDL::Twist::Zero();
  const double ptol = std::max(0.002, req.position_tolerance_m);

  if (req.target_orientation.has_value()) {
    T_world_tcp.linear() = *req.target_orientation;
    const double rtol = std::max(0.01, req.orientation_tolerance_rad);
    bounds = KDL::Twist(KDL::Vector(ptol, ptol, ptol), KDL::Vector(rtol, rtol, rtol));
  } else if (req.approach.has_value() && req.approach->mode != ApproachMode::Any) {
    approach_axis = req.approach->targetAxis();
    max_tilt_deg = req.approach->max_tilt_deg;
    T_world_tcp.linear() = frameFromZAxis(*approach_axis);
    const double tilt_rad = std::clamp(max_tilt_deg * kDeg2Rad, 0.02, kPi);
    // Free axial rotation around tool0 +Z (M_PI), constrained tilt around local X/Y
    bounds = KDL::Twist(KDL::Vector(ptol, ptol, ptol), KDL::Vector(tilt_rad, tilt_rad, kPi));
  } else {
    // Unconstrained orientation: allow any SO(3) orientation while matching TCP position
    bounds = KDL::Twist(KDL::Vector(ptol, ptol, ptol), KDL::Vector(kPi, kPi, kPi));
  }

  // Transform world TCP target into robot base frame (chain already includes tip->tcp!)
  const Isometry3 T_base_tcp = T_world_base.inverse() * T_world_tcp;
  const KDL::Frame kdl_target = toKdlFrame(T_base_tcp);

  // Build candidate seeds
  std::vector<Eigen::VectorXd> seeds;
  if (req.seed.has_value() && req.seed->size() == n) {
    seeds.push_back(model_->clampToLimits(*req.seed));
  }
  const Vec3 rel = req.target_position - req.mount.base_position;
  const double yaw = std::atan2(rel.y(), rel.x()) - req.mount.base_rpy.z();

  Eigen::VectorXd home = model_->homeAngles();
  if (seeds.empty() || req.multi_start) {
    Eigen::VectorXd yaw_seed = home;
    if (n > 0) yaw_seed[0] = yaw;
    seeds.push_back(model_->clampToLimits(yaw_seed));
  }

  if (req.multi_start) {
    seeds.push_back(home);
    Eigen::VectorXd yaw_flip = home;
    if (n > 0) {
      yaw_flip[0] = (yaw > 0.0) ? (yaw - kPi) : (yaw + kPi);
    }
    seeds.push_back(model_->clampToLimits(yaw_flip));

    Eigen::VectorXd mid = Eigen::VectorXd::Zero(n);
    for (int i = 0; i < n; ++i) {
      mid[i] = (joints[i].type == JointType::Continuous)
                   ? 0.0
                   : 0.5 * (joints[i].lower + joints[i].upper);
    }
    if (n > 0) mid[0] = yaw;
    seeds.push_back(model_->clampToLimits(mid));
  }

  // For constrained approach cone, also try 2 axial roll orientations (0° and 180°)
  std::vector<KDL::Frame> target_variants = {kdl_target};
  if (!req.target_orientation.has_value() && approach_axis.has_value() && req.multi_start) {
    Isometry3 T_rot180 = T_world_tcp;
    T_rot180.linear() = T_world_tcp.linear() * Eigen::AngleAxisd(kPi, Vec3::UnitZ()).toRotationMatrix();
    target_variants.push_back(toKdlFrame(T_world_base.inverse() * T_rot180));
  }

  IkSolution best;
  best.joint_angles = home;
  double best_cost = std::numeric_limits<double>::infinity();

  {
    std::lock_guard<std::mutex> lock(solver_mutex_);
    const bool fast_mode = req.timeout_sec <= 0.0025;
    TRAC_IK::TRAC_IK& solver = getOrBuildTracIk(req.mount, fast_mode);

    for (const auto& kdl_var : target_variants) {
      for (const auto& seed : seeds) {
        Eigen::VectorXd q_cand;
        static_cast<void>(solveSingleSeed(solver, seed, kdl_var, bounds, req.strategy, q_cand));
        q_cand = model_->clampToLimits(q_cand);

        const auto fk = model_->computeForwardKinematics(q_cand, req.mount);
        const double pos_err = (fk.tcp_position - req.target_position).norm();

        double orient_err_deg = 0.0;
        if (req.target_orientation.has_value()) {
          const double tr = std::clamp((fk.tcp_pose.linear().transpose() * (*req.target_orientation)).trace(), -1.0, 3.0);
          orient_err_deg = std::acos(std::clamp(0.5 * (tr - 1.0), -1.0, 1.0)) * kRad2Deg;
        } else if (req.approach.has_value()) {
          orient_err_deg = req.approach->errorDeg(fk.tool_axis);
        }

        const bool pos_ok = pos_err <= ptol * 1.6;
        const bool orient_ok = req.target_orientation.has_value()
                                   ? (orient_err_deg <= req.orientation_tolerance_rad * kRad2Deg * 1.2)
                                   : (!approach_axis.has_value() || orient_err_deg <= max_tilt_deg + 1.5);
        const bool converged = pos_ok && orient_ok;

        CollisionResult col;
        if (converged && collision_) {
          col = collision_->checkAllCollisions(fk, req.obstacles, 0.025, req.min_clearance_m);
        }

        const double orient_pen =
            (!orient_ok) ? (orient_err_deg * kDeg2Rad * 0.3) : (orient_err_deg * kDeg2Rad * 0.005);
        const double col_pen = (converged && !col.collision_free) ? 0.5 : 0.0;
        const double cost = pos_err + orient_pen + col_pen;

        if (cost < best_cost) {
          best_cost = cost;
          best.success = converged;
          best.joint_angles = q_cand;
          best.position_error_m = pos_err;
          best.orientation_error_deg = orient_err_deg;
          best.fk = fk;
          best.collision = col;
        }

        // Early exit only when cleanly converged AND collision/self-collision free
        if (converged && col.collision_free) {
          goto done_search;
        }
      }
    }
  }

done_search:
  if (best.fk.chain_positions.empty()) {
    best.fk = model_->computeForwardKinematics(best.joint_angles, req.mount);
  }
  if (collision_) {
    best.collision = collision_->checkAllCollisions(best.fk, req.obstacles, 0.025, req.min_clearance_m);
  }
  best.ellipsoid = model_->computeManipulability(best.fk);
  auto [taus, max_tau] = model_->computeStaticTorques(
      best.joint_angles, best.fk, req.mount, req.payload_kg);
  best.torques_nm = std::move(taus);
  best.max_torque_ratio = max_tau;
  best.velocity = computeVelocityCapabilities(*model_, best.fk);
  return best;
}

}  // namespace magicreach
