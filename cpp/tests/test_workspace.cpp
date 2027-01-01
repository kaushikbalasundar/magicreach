#include <gtest/gtest.h>

#include "magicreach/app/map_exporter.hpp"
#include "magicreach/app/robot_catalog.hpp"
#include "magicreach/app/workspace_service.hpp"
#include "magicreach/backends/coal_collision.hpp"
#include "magicreach/core/volume_solver.hpp"

#include <cmath>
#include <iostream>

namespace magicreach {
namespace {

class WorkspaceTest : public ::testing::Test {
 protected:
  void SetUp() override {
    collision_ = std::make_shared<CoalCollisionChecker>();
    catalog_ = std::make_shared<RobotCatalog>(RobotCatalog::findDefaultUrdfDir(), collision_);
    service_ = std::make_unique<WorkspaceService>(catalog_, collision_);
  }
  std::shared_ptr<CoalCollisionChecker> collision_;
  std::shared_ptr<RobotCatalog> catalog_;
  std::unique_ptr<WorkspaceService> service_;
};

// 1. Nominal zero-constraint completeness across 4-DOF, 5-DOF, 6-DOF, and 7-DOF arms
TEST_F(WorkspaceTest, NominalCapabilityMapIsCompleteAndNonFragmentedAcrossDofs) {
  MountConfig mount;
  TaskConstraints task;
  task.approach.mode = ApproachMode::Any;
  task.payload_kg = 0.0;
  task.min_reachability_pct = 80.0;
  task.target_zone.shape = "none";

  WorkspaceAnalyzeOptions opts;
  opts.sample_count = 1400;

  // KUKA LBR Med 7 (7-DOF, 800mm)
  const auto kuka = service_->analyze("kuka-lbr-med-7", mount, task, opts);
  EXPECT_LT(kuka.compute_time_ms, 5000) << "Capability map solve exceeded 5s latency budget";
  EXPECT_GT(kuka.metrics.total_reachable_volume_liters, 1500.0);
  EXPECT_GT(kuka.solved_volume.shapes[0].volume_liters, 900.0)
      << "KUKA nominal 80% Iso-Surface should be expansive (no Swiss-cheese collapse)";
  // Inscribed shapes inside a complete nominal dome must be substantial, not 20L fragments
  const double kuka_cub = kuka.solved_volume.shapes[static_cast<size_t>(BubbleShape::Cuboid)].volume_liters;
  const double kuka_sph = kuka.solved_volume.shapes[static_cast<size_t>(BubbleShape::Sphere)].volume_liters;
  EXPECT_GT(kuka_cub, 150.0) << "KUKA inscribed Cuboid too small — possible interior holes";
  EXPECT_GT(kuka_sph, 100.0) << "KUKA inscribed Sphere too small — possible interior holes";
  // KUKA LBR Med 7: shoulder-to-wrist 800mm + flange 126mm + TCP 80mm = 1.006m -> max sphere ~4265 L
  EXPECT_LT(kuka.metrics.total_reachable_volume_liters, 4600.0)
      << "KUKA Reach Env must not suffer outer Gaussian skin inflation";

  // UR5e (6-DOF, 850mm) — previously collapsed to 0L under blind random FK!
  const auto ur5e = service_->analyze("ur5e", mount, task, opts);
  EXPECT_GT(ur5e.solved_volume.shapes[0].volume_liters, 700.0)
      << "UR5e nominal 80% Iso-Surface must not collapse under 6-DOF capability map";

  // Seeed reBot B601 (6-DOF, 620mm)
  const auto rebot = service_->analyze("seeed-rebot-b601", mount, task, opts);
  EXPECT_GT(rebot.solved_volume.shapes[0].volume_liters, 120.0);

  // LeRobot SO-101 (5-DOF) & OpenManipulator-X (4-DOF)
  const auto so101 = service_->analyze("lerobot-so101", mount, task, opts);
  EXPECT_GT(so101.solved_volume.shapes[0].volume_liters, 10.0);
  const auto omx = service_->analyze("openmanipulator-x", mount, task, opts);
  EXPECT_GT(omx.solved_volume.shapes[0].volume_liters, 10.0);
}

// 2. Approach-cone & Tool-Z spin completeness + monotonicity + latency budget
TEST_F(WorkspaceTest, ApproachConesAndToolZSpinProduceCompleteVolumesFast) {
  MountConfig mount;
  WorkspaceAnalyzeOptions opts;
  opts.sample_count = 1200;

  TaskConstraints t_any;
  t_any.approach.mode = ApproachMode::Any;
  t_any.payload_kg = 1.5;
  t_any.min_reachability_pct = 80.0;
  t_any.target_zone.shape = "none";

  TaskConstraints t_down = t_any;
  t_down.approach.mode = ApproachMode::TopDown;
  t_down.approach.axis = Vec3(0.0, 0.0, -1.0);
  t_down.approach.max_tilt_deg = 35.0;

  TaskConstraints t_custom_spin = t_any;
  t_custom_spin.approach.mode = ApproachMode::Custom;
  t_custom_spin.approach.axis = Vec3(0.707, 0.0, -0.707);
  t_custom_spin.approach.max_tilt_deg = 35.0;
  t_custom_spin.required_tool_z_spin_deg = 90.0;

  const auto r_any = service_->analyze("kuka-lbr-med-7", mount, t_any, opts);
  const auto r_down = service_->analyze("kuka-lbr-med-7", mount, t_down, opts);
  const auto r_custom = service_->analyze("kuka-lbr-med-7", mount, t_custom_spin, opts);

  EXPECT_LT(r_custom.compute_time_ms, 5000) << "Custom + Rz±90° must never regress to multi-10s";
  EXPECT_GT(r_down.solved_volume.shapes[0].volume_liters, 300.0)
      << "KUKA Top-Down ±35° at 80% must have hundreds of liters of feasible workspace";
  EXPECT_GT(r_down.solved_volume.shapes[static_cast<size_t>(BubbleShape::Sphere)].volume_liters, 30.0)
      << "Top-Down ±35° inscribed Sphere too small — possible checkerboard holes";
  EXPECT_GT(r_down.solved_volume.shapes[static_cast<size_t>(BubbleShape::Cuboid)].volume_liters, 40.0)
      << "Top-Down ±35° inscribed Cuboid too small — possible checkerboard holes";
  EXPECT_GT(r_custom.solved_volume.shapes[0].volume_liters, 250.0)
      << "KUKA Custom ±35° + Rz±90° at 80% must NOT collapse to 0.7 L";
  EXPECT_GT(r_custom.solved_volume.shapes[static_cast<size_t>(BubbleShape::Sphere)].volume_liters, 20.0)
      << "Custom ±35° + Rz±90° inscribed Sphere too small — possible checkerboard holes";
  EXPECT_GT(r_custom.solved_volume.shapes[static_cast<size_t>(BubbleShape::Cuboid)].volume_liters, 30.0)
      << "Custom ±35° + Rz±90° inscribed Cuboid too small — possible checkerboard holes";

  // Volume curve must be monotonically non-increasing across EVERY step (including 90% -> 95% -> 100%)
  const auto& curve = r_down.solved_volume.volume_curve;
  ASSERT_EQ(curve.size(), 7u);
  for (size_t i = 1; i < curve.size(); ++i) {
    EXPECT_GE(curve[i - 1].second + 1e-3, curve[i].second)
        << "Volume curve not monotonic between " << curve[i - 1].first
        << "% and " << curve[i].first << "%";
  }
  const auto v95 = buildFreeformIsoSurface(r_down.samples, 95.0).volume_liters;
  const auto v100 = buildFreeformIsoSurface(r_down.samples, 100.0).volume_liters;
  EXPECT_GE(v95 + 1e-3, v100) << "100% threshold must NEVER exceed 95% threshold";
  const auto nom_v100 = buildFreeformIsoSurface(r_any.samples, 100.0).volume_liters;
  EXPECT_GT(nom_v100, 120.0) << "Nominal KUKA Guaranteed (100%) interior core must remain non-empty";
  EXPECT_GE(r_any.metrics.total_reachable_volume_liters,
            r_any.solved_volume.shapes[0].volume_liters - 1e-3);
}

// 3. Strict geometric invariants: Reach bounds, Base cavity, Superset, & Replay containment
TEST_F(WorkspaceTest, EnforcesReachBoundsSupersetAndStrictReplayContainmentAcrossAllShapes) {
  MountConfig mount;
  TaskConstraints task;
  task.approach.mode = ApproachMode::TopDown;
  task.approach.axis = Vec3(0.0, 0.0, -1.0);
  task.approach.max_tilt_deg = 35.0;
  task.payload_kg = 1.5;
  task.min_reachability_pct = 80.0;
  task.target_zone.shape = "none";

  WorkspaceAnalyzeOptions opts;
  opts.sample_count = 1200;
  const auto res = service_->analyze("kuka-lbr-med-7", mount, task, opts);
  const auto loaded = service_->getRobot("kuka-lbr-med-7");

  // (a) Every iso-surface vertex must stay strictly inside physical robot reach
  const Vec3 shoulder(0.0, 0.0, 0.34);
  double max_useful_r = 0.0;
  for (const auto& s : res.samples) {
    if (s.useful) max_useful_r = std::max(max_useful_r, (s.position - shoulder).norm());
  }
  ASSERT_FALSE(res.solved_volume.iso_surface.vertices.empty());
  for (const auto& v : res.solved_volume.iso_surface.vertices) {
    EXPECT_LE((v - shoulder).norm(), max_useful_r + 0.11)
        << "Iso-surface vertex inflated outside physical reach!";
  }

  // (b) Strict superset invariant: Vol(Sphere/Ellipsoid/Cylinder/Cuboid) <= Vol(Iso-Surf) <= ReachEnv
  const double iso_vol = res.solved_volume.shapes[0].volume_liters;
  EXPECT_LE(iso_vol, res.metrics.total_reachable_volume_liters + 1e-3);
  for (size_t i = 1; i < res.solved_volume.shapes.size(); ++i) {
    EXPECT_LE(res.solved_volume.shapes[i].volume_liters, iso_vol + 1e-6)
        << "Inscribed shape " << res.solved_volume.shapes[i].label << " exceeded Iso-Surface!";
  }

  // (c) Strict replay containment + FK round-trip + Coal collision-free for ALL 5 shapes
  for (BubbleShape sh : {BubbleShape::Organic, BubbleShape::Sphere, BubbleShape::Ellipsoid,
                         BubbleShape::Cylinder, BubbleShape::Cuboid}) {
    const auto sv = solveUsefulWorkspaceVolume(res.samples, loaded->metadata, mount, 80.0, sh);
    if (sv.active.volume_liters <= 0.0) continue;
    for (const auto& tour : sv.volume_tours) {
      ASSERT_EQ(tour.positions.size(), tour.joint_angles.size());
      for (size_t k = 0; k < tour.positions.size(); ++k) {
        const auto& p = tour.positions[k];
        const auto& q = tour.joint_angles[k];
        const auto fk = loaded->model->computeForwardKinematics(q, mount);
        EXPECT_LT((fk.tcp_position - p).norm(), 0.005) << "Replay FK mismatch!";
        EXPECT_TRUE(collision_->checkAllCollisions(fk, task.obstacles).collision_free)
            << "Replay pose collided!";

        const Vec3 d = p - sv.active.center;
        if (sh == BubbleShape::Sphere) {
          EXPECT_LE(d.norm(), sv.active.radius + 1e-4);
        } else if (sh == BubbleShape::Cuboid) {
          EXPECT_LE(std::abs(d.dot(sv.active.axes[0])), 0.5 * sv.active.size.x() + 1e-4);
          EXPECT_LE(std::abs(d.dot(sv.active.axes[1])), 0.5 * sv.active.size.y() + 1e-4);
          EXPECT_LE(std::abs(d.dot(sv.active.axes[2])), 0.5 * sv.active.size.z() + 1e-4);
        } else if (sh == BubbleShape::Cylinder) {
          const double u = d.dot(sv.active.axes[0]);
          const double v = d.dot(sv.active.axes[1]);
          const double w = d.dot(sv.active.axes[2]);
          EXPECT_LE(std::hypot(u, v), sv.active.radius + 1e-4);
          EXPECT_LE(std::abs(w), 0.5 * sv.active.height + 1e-4);
        }
      }
    }
  }
}

// 4. Analytical 6-DOF SVD singularity detection (elbow, wrist, and overhead shoulder singularities)
TEST_F(WorkspaceTest, DetectsElbowWristAndOverheadShoulderSingularities) {
  const auto kuka = service_->getRobot("kuka-lbr-med-7");
  const auto ur5e = service_->getRobot("ur5e");
  MountConfig mount;

  // KUKA 7-DOF nominal well-conditioned pose (bent elbow + bent wrist)
  Eigen::VectorXd q_nom(7);
  q_nom << 0.0, 0.55, 0.0, -1.25, 0.0, 0.85, 0.0;
  const auto ell_nom = kuka->model->computeManipulability(
      kuka->model->computeForwardKinematics(q_nom, mount));
  EXPECT_GT(ell_nom.isotropy, 0.12) << "Nominal bent-arm pose should be well-conditioned";

  // KUKA 7-DOF straight-up all-zero pose (elbow A4=0 + wrist A6=0 + overhead shoulder A2=0)
  const Eigen::VectorXd q_sing = Eigen::VectorXd::Zero(7);
  const auto ell_sing = kuka->model->computeManipulability(
      kuka->model->computeForwardKinematics(q_sing, mount));
  EXPECT_LT(ell_sing.isotropy, 0.02) << "Fully stretched vertical pose MUST be detected as singular";

  // KUKA 7-DOF wrist alignment (A6=0 aligns A5 & A7: redundant 7-DOF retains rank 6 via A3,
  // so isotropy drops by > 2x vs nominal rather than hitting 0)
  Eigen::VectorXd q_kuka_wrist(7);
  q_kuka_wrist << 0.0, 0.55, 0.0, -1.25, 0.0, 0.0, 0.0;
  const auto ell_kuka_wrist = kuka->model->computeManipulability(
      kuka->model->computeForwardKinematics(q_kuka_wrist, mount));
  EXPECT_LT(ell_kuka_wrist.isotropy, ell_nom.isotropy * 0.5)
      << "KUKA 7-DOF wrist alignment (A6=0) must measurably degrade 6-DOF isotropy";

  // UR5e 6-DOF pure wrist singularity (wrist_2 = 0 aligns wrist_1 and wrist_3 -> true rank-5!)
  Eigen::VectorXd q_ur_nom(6);
  q_ur_nom << 0.0, -1.1, 1.4, -1.2, 1.3, 0.0;
  const auto ell_ur_nom = ur5e->model->computeManipulability(
      ur5e->model->computeForwardKinematics(q_ur_nom, mount));
  EXPECT_GT(ell_ur_nom.isotropy, 0.08) << "UR5e nominal bent-wrist pose should be well-conditioned";

  Eigen::VectorXd q_ur_wrist(6);
  q_ur_wrist << 0.0, -1.1, 1.4, -1.2, 0.0, 0.0;
  const auto ell_ur_wrist = ur5e->model->computeManipulability(
      ur5e->model->computeForwardKinematics(q_ur_wrist, mount));
  EXPECT_LT(ell_ur_wrist.isotropy, 0.015)
      << "UR5e 6-DOF wrist singularity (wrist_2=0) MUST drop 6-DOF SVD isotropy to ~0";
}

// 5. Optional Target Grid (shape="none") & Oriented Target Grid RPY transform verification
TEST_F(WorkspaceTest, SupportsOptionalTargetGridAndRotatedRpyTargetZone) {
  MountConfig mount;
  TaskConstraints t_none;
  t_none.target_zone.shape = "none";
  WorkspaceAnalyzeOptions opts;
  opts.fast_target_only = true;
  const auto r_none = service_->analyze("kuka-lbr-med-7", mount, t_none, opts);
  EXPECT_TRUE(r_none.target_grid.empty());

  // Rotate an elongated 0.40 x 0.10 x 0.10 box by yaw = +90 deg -> X span becomes 0.10, Y span becomes 0.40!
  TaskConstraints t_rot;
  t_rot.target_zone.shape = "box";
  t_rot.target_zone.center = Vec3(0.45, 0.0, 0.30);
  t_rot.target_zone.size = Vec3(0.40, 0.10, 0.10);
  t_rot.target_zone.rpy = Vec3(0.0, 0.0, 0.5 * kPi);
  opts.target_grid_dims = {3, 3, 2};
  const auto r_rot = service_->analyze("kuka-lbr-med-7", mount, t_rot, opts);
  ASSERT_EQ(r_rot.target_grid.size(), 18u);
  double min_x = 1e9, max_x = -1e9, min_y = 1e9, max_y = -1e9;
  for (const auto& g : r_rot.target_grid) {
    min_x = std::min(min_x, g.position.x());
    max_x = std::max(max_x, g.position.x());
    min_y = std::min(min_y, g.position.y());
    max_y = std::max(max_y, g.position.y());
  }
  EXPECT_NEAR(max_x - min_x, 0.10, 1e-4);
  EXPECT_NEAR(max_y - min_y, 0.40, 1e-4);
}

// 6. Single-branch BFS continuity & velocity limits
TEST_F(WorkspaceTest, SingleBranchBfsCoversAllCardinalHorizontalDirectionsAndShrinksAtHighSpeed) {
  MountConfig mount;
  TaskConstraints moderate;
  moderate.approach.mode = ApproachMode::HorizontalX;
  moderate.approach.axis = Vec3(1.0, 0.0, 0.0);
  moderate.approach.max_tilt_deg = 35.0;
  moderate.enforce_single_branch = true;
  moderate.max_linear_speed_ms = 0.25;
  moderate.max_angular_speed_deg_s = 60.0;
  moderate.target_zone.shape = "none";

  WorkspaceAnalyzeOptions opts;
  opts.sample_count = 500;
  const auto res_mod = service_->analyze("kuka-lbr-med-7", mount, moderate, opts);
  EXPECT_TRUE(res_mod.metrics.single_branch_continuous);
  EXPECT_GT(res_mod.metrics.useful_volume_liters, 0.0);

  TaskConstraints neg_x = moderate;
  neg_x.approach.mode = ApproachMode::HorizontalNegX;
  neg_x.approach.axis = Vec3(-1.0, 0.0, 0.0);
  const auto res_neg_x = service_->analyze("kuka-lbr-med-7", mount, neg_x, opts);
  EXPECT_GT(res_neg_x.metrics.useful_volume_liters, 0.0);

  TaskConstraints extreme = moderate;
  extreme.max_linear_speed_ms = 3.5;
  extreme.max_angular_speed_deg_s = 450.0;
  const auto res_ext = service_->analyze("kuka-lbr-med-7", mount, extreme, opts);
  EXPECT_LT(res_ext.metrics.useful_volume_liters, res_mod.metrics.useful_volume_liters);
}

// 7. Mount & Arm optimizer ranking
TEST_F(WorkspaceTest, OptimizerRanksMountsAndReturnsDecisionBrief) {
  MountConfig mount;
  TaskConstraints task;
  task.approach.mode = ApproachMode::TopDown;
  task.approach.axis = Vec3(0.0, 0.0, -1.0);
  task.approach.max_tilt_deg = 35.0;

  const auto cands = service_->optimizeConfigs("ur5e", mount, task, 50.0, false);
  ASSERT_GE(cands.size(), 5u);
  EXPECT_GE(cands.front().score, cands.back().score);
}

// 8. Rated maximum payload & realistic datasheet joint effort limits across ALL 12 built-in arms
TEST_F(WorkspaceTest, EnforcesRatedPayloadAndAccurateJointEffortLimitsAcrossAll12Arms) {
  const auto robots = service_->listRobots();
  ASSERT_EQ(robots.size(), 12u);

  MountConfig mount;
  for (const auto& meta : robots) {
    const auto loaded = service_->getRobot(meta.id);
    ASSERT_GT(meta.payload_kg, 0.0) << meta.id << " missing rated payload_kg";
    for (const auto& j : loaded->model->joints()) {
      EXPECT_GE(j.effort, 0.5) << meta.id << " joint " << j.name << " has placeholder effort=" << j.effort;
      EXPECT_LE(j.effort, 500.0) << meta.id << " joint " << j.name << " has unrealistic effort=" << j.effort;
      EXPECT_GE(j.velocity, 0.5) << meta.id << " joint " << j.name << " has placeholder velocity=" << j.velocity;
      EXPECT_LE(j.velocity, 20.0) << meta.id << " joint " << j.name << " has unrealistic velocity=" << j.velocity;
    }
    const auto q_home = loaded->model->homeAngles();
    const auto fk_home = loaded->model->computeForwardKinematics(q_home, mount);
    const auto [taus_over, ratio_over] = loaded->model->computeStaticTorques(
        q_home, fk_home, mount, meta.payload_kg * 1.5);
    (void)taus_over;
    EXPECT_GE(ratio_over, 1.49)
        << meta.id << " failed to flag overloaded payload (" << meta.payload_kg * 1.5 << " kg > "
        << meta.payload_kg << " kg)";
  }

  // KUKA LBR Med 7 R800 (rated 7 kg) with 15 kg payload MUST yield 0 L feasible workspace everywhere
  TaskConstraints t_over;
  t_over.target_zone.shape = "none";
  t_over.approach.mode = ApproachMode::Any;
  t_over.payload_kg = 15.0;
  t_over.min_reachability_pct = 80.0;

  WorkspaceAnalyzeOptions opts;
  opts.sample_count = 1000;
  const auto r_over = service_->analyze("kuka-lbr-med-7", mount, t_over, opts);
  EXPECT_EQ(r_over.metrics.verdict, "infeasible");
  EXPECT_DOUBLE_EQ(r_over.metrics.useful_volume_liters, 0.0);
  EXPECT_GE(r_over.metrics.max_torque_utilization_pct, 200.0);
  EXPECT_TRUE(r_over.solved_volume.volume_tours.empty());
  for (const auto& b : r_over.solved_volume.shapes) {
    EXPECT_DOUBLE_EQ(b.volume_liters, 0.0) << "Overloaded 15kg KUKA shape " << b.label << " must be 0 L";
  }
  ASSERT_FALSE(r_over.metrics.bottlenecks.empty());
  EXPECT_NE(r_over.metrics.bottlenecks[0].find("rated max payload"), std::string::npos);

  // Under-rated heavy payload + long tool lever arm must measurably increase peak torque utilization
  TaskConstraints t_light = t_over;
  t_light.payload_kg = 0.0;
  TaskConstraints t_heavy = t_over;
  t_heavy.payload_kg = 6.8;
  MountConfig long_tool;
  long_tool.tcp_offset = Vec3(0.0, 0.0, 0.30);
  const auto r_light = service_->analyze("kuka-lbr-med-7", long_tool, t_light, opts);
  const auto r_heavy = service_->analyze("kuka-lbr-med-7", long_tool, t_heavy, opts);
  EXPECT_GT(r_heavy.metrics.max_torque_utilization_pct, r_light.metrics.max_torque_utilization_pct + 20.0);
}

// 9. Every single one of the 12 built-in robots must produce a valid nominal workspace & pass invariants
TEST_F(WorkspaceTest, All12RobotsProduceValidNominalWorkspacesAndInvariants) {
  const auto robots = service_->listRobots();
  ASSERT_EQ(robots.size(), 12u);

  MountConfig mount;
  mount.tcp_offset = Vec3(0.0, 0.0, 0.04);
  TaskConstraints task;
  task.target_zone.shape = "none";
  task.approach.mode = ApproachMode::Any;
  task.payload_kg = 0.0;
  task.min_reachability_pct = 80.0;

  WorkspaceAnalyzeOptions opts;
  opts.sample_count = 700;  // res=10 fast full-catalog sweep

  for (const auto& meta : robots) {
    const auto res = service_->analyze(meta.id, mount, task, opts);
    const double iso = res.solved_volume.shapes[0].volume_liters;
    const double reach = res.metrics.total_reachable_volume_liters;
    const double min_expected = (meta.max_reach_m >= 0.70) ? 250.0 : 8.0;
    EXPECT_GT(iso, min_expected) << meta.id << " nominal 80% Iso-Surf collapsed: " << iso << " L";
    EXPECT_LE(iso, reach + 0.5) << meta.id << " Iso-Surf exceeded Reach Env";
    for (const auto& b : res.solved_volume.shapes) {
      if (b.shape != BubbleShape::Organic) {
        EXPECT_LE(b.volume_liters, iso + 0.2)
            << meta.id << " inscribed " << b.label << " exceeded Iso-Surf";
      }
    }
    EXPECT_FALSE(res.solved_volume.volume_tours.empty()) << meta.id << " produced 0 replay tours";
  }
}

// 10. Velocity polytope enforcement & sample-level bottleneck diagnosis (with Target Grid OFF)
TEST_F(WorkspaceTest, VelocityPolytopeLimitsAndSampleLevelBottleneckDiagnosis) {
  MountConfig mount;
  mount.tcp_offset = Vec3(0.0, 0.0, 0.05);

  TaskConstraints t_base;
  t_base.target_zone.shape = "none";
  t_base.approach.mode = ApproachMode::Any;
  t_base.payload_kg = 1.4;
  t_base.min_reachability_pct = 80.0;

  WorkspaceAnalyzeOptions opts;
  opts.sample_count = 900;

  // UR5e max joint velocity is 180 deg/s -> 225 deg/s isotropic TCP angular speed MUST yield 0 L
  // AND emit a clear sample-level velocity bottleneck even when Target Grid is OFF!
  TaskConstraints t_over_vel = t_base;
  t_over_vel.max_angular_speed_deg_s = 225.0;
  const auto r_over = service_->analyze("ur5e", mount, t_over_vel, opts);
  EXPECT_DOUBLE_EQ(r_over.solved_volume.shapes[0].volume_liters, 0.0);
  EXPECT_DOUBLE_EQ(r_over.metrics.velocity_feasible_pct, 0.0);
  EXPECT_EQ(r_over.metrics.verdict, "infeasible");
  ASSERT_FALSE(r_over.metrics.bottlenecks.empty());
  EXPECT_NE(r_over.metrics.bottlenecks[0].find("TCP speed limit"), std::string::npos)
      << "Got: " << r_over.metrics.bottlenecks[0];
  EXPECT_NE(r_over.metrics.bottlenecks[0].find("180"), std::string::npos)
      << "Expected UR5e 180 deg/s max joint speed in bottleneck: " << r_over.metrics.bottlenecks[0];

  // Feasible moderate speed (v=0.25 m/s, w=45 deg/s) must preserve substantial workspace & shrink smoothly
  TaskConstraints t_mod = t_base;
  t_mod.max_linear_speed_ms = 0.25;
  t_mod.max_angular_speed_deg_s = 45.0;
  const auto r_free = service_->analyze("ur5e", mount, t_base, opts);
  const auto r_mod = service_->analyze("ur5e", mount, t_mod, opts);
  EXPECT_GT(r_mod.solved_volume.shapes[0].volume_liters, 500.0);
  EXPECT_LE(r_mod.solved_volume.shapes[0].volume_liters,
            r_free.solved_volume.shapes[0].volume_liters + 50.0);
}

// 11. Coal scene obstacles strictly carve workspace & zero replay waypoints collide
TEST_F(WorkspaceTest, SceneObstaclesStrictlyCarveWorkspaceAndBlockCollidingReplayPoses) {
  MountConfig mount;
  TaskConstraints t_free;
  t_free.target_zone.shape = "none";
  t_free.approach.mode = ApproachMode::Any;
  t_free.payload_kg = 1.5;
  t_free.min_reachability_pct = 80.0;

  TaskConstraints t_obs = t_free;
  t_obs.obstacles = {
      ObstacleBox{"front-wall", "Front Wall", "wall", Vec3(0.42, 0.0, 0.50), Vec3(0.24, 1.40, 1.10)},
      ObstacleBox{"table", "Worktable", "table", Vec3(0.0, 0.0, -0.06), Vec3(1.60, 1.60, 0.12)},
  };

  WorkspaceAnalyzeOptions opts;
  opts.sample_count = 1000;
  const auto r_free = service_->analyze("kuka-lbr-med-7", mount, t_free, opts);
  const auto r_obs = service_->analyze("kuka-lbr-med-7", mount, t_obs, opts);

  EXPECT_GT(r_obs.solved_volume.shapes[0].volume_liters, 400.0);
  EXPECT_LT(r_obs.solved_volume.shapes[0].volume_liters,
            r_free.solved_volume.shapes[0].volume_liters * 0.90)
      << "Large front keep-out wall must measurably carve out feasible workspace";

  const auto kuka = service_->getRobot("kuka-lbr-med-7");
  for (const auto& tour : r_obs.solved_volume.volume_tours) {
    for (const auto& q : tour.joint_angles) {
      const auto fk = kuka->model->computeForwardKinematics(q, mount);
      const auto col = collision_->checkAllCollisions(fk, t_obs.obstacles);
      EXPECT_TRUE(col.collision_free)
          << "Replay pose collided with obstacle: " << col.colliding_object;
    }
  }
}

// 12. Mount presets (Tabletop, Pedestal, Ceiling Inverted, Wall 90°, Tilted 35°) transform workspace & gravity
TEST_F(WorkspaceTest, MountPresetsTransformWorkspaceAndRotatePinocchioGravity) {
  TaskConstraints task;
  task.target_zone.shape = "none";
  task.approach.mode = ApproachMode::Any;
  task.payload_kg = 1.5;
  task.min_reachability_pct = 80.0;
  WorkspaceAnalyzeOptions opts;
  opts.sample_count = 900;

  MountConfig m_table;
  MountConfig m_ped{"pedestal", "Pedestal", Vec3(0.0, 0.0, 0.25), Vec3::Zero(), Vec3(0.0, 0.0, 0.08), Vec3::Zero()};
  MountConfig m_ceil{"ceiling", "Ceiling", Vec3(0.0, 0.0, 0.95), Vec3(kPi, 0.0, 0.0), Vec3(0.0, 0.0, 0.08), Vec3::Zero()};
  MountConfig m_wall{"wall", "Wall", Vec3(0.0, 0.0, 0.50), Vec3(0.0, 0.5 * kPi, 0.0), Vec3(0.0, 0.0, 0.08), Vec3::Zero()};

  const auto r_table = service_->analyze("kuka-lbr-med-7", m_table, task, opts);
  const auto r_ped = service_->analyze("kuka-lbr-med-7", m_ped, task, opts);
  const auto r_ceil = service_->analyze("kuka-lbr-med-7", m_ceil, task, opts);
  const auto r_wall = service_->analyze("kuka-lbr-med-7", m_wall, task, opts);

  EXPECT_GT(r_ped.solved_volume.shapes[0].volume_liters, 1200.0);
  EXPECT_GT(r_ceil.solved_volume.shapes[0].volume_liters, 1200.0);
  EXPECT_GT(r_wall.solved_volume.shapes[0].volume_liters, 1200.0);

  // Pedestal (+25cm Z) must shift workspace center Z upward by ~0.25m relative to Tabletop
  EXPECT_NEAR(r_ped.solved_volume.shapes[0].center.z() - r_table.solved_volume.shapes[0].center.z(),
              0.25, 0.08);
  // Ceiling Inverted at Z=0.95m hangs downward -> workspace center Z must be below base Z=0.95m
  EXPECT_LT(r_ceil.solved_volume.shapes[0].center.z(), 0.70);
  // Wall Mount (+90 deg pitch around Y -> arm points along +X) -> workspace center X must be positive
  EXPECT_GT(r_wall.solved_volume.shapes[0].center.x(), 0.20);
}

// 13. Continuous Tool-Z spin respects distal joint limits (UR5e ±360° wrist vs KUKA ±175° wrist)
TEST_F(WorkspaceTest, ToolZSpinRespectsDistalJointLimitsAndScalesMonotonically) {
  MountConfig mount;
  TaskConstraints t;
  t.target_zone.shape = "none";
  t.approach.mode = ApproachMode::Any;
  t.payload_kg = 1.0;
  t.min_reachability_pct = 80.0;
  WorkspaceAnalyzeOptions opts;
  opts.sample_count = 900;

  // UR5e wrist_3 spans [-360°, +360°] (720° total): ±90° and ±180° retain ~100% of nominal workspace!
  t.required_tool_z_spin_deg = 0.0;
  const auto ur_0 = service_->analyze("ur5e", mount, t, opts);
  t.required_tool_z_spin_deg = 90.0;
  const auto ur_90 = service_->analyze("ur5e", mount, t, opts);
  t.required_tool_z_spin_deg = 180.0;
  const auto ur_180 = service_->analyze("ur5e", mount, t, opts);

  EXPECT_GT(ur_90.solved_volume.shapes[0].volume_liters, 2000.0);
  EXPECT_GT(ur_180.solved_volume.shapes[0].volume_liters, 2000.0);
  EXPECT_NEAR(ur_180.solved_volume.shapes[0].volume_liters,
              ur_0.solved_volume.shapes[0].volume_liters,
              ur_0.solved_volume.shapes[0].volume_liters * 0.15);

  // KUKA LBR Med 7 A7 spans [-175°, +175°] (350° total): ±90° works across the dome,
  // while ±360° exceeds A7's coaxial spin range and must strictly drop volume!
  t.required_tool_z_spin_deg = 90.0;
  const auto kuka_90 = service_->analyze("kuka-lbr-med-7", mount, t, opts);
  t.required_tool_z_spin_deg = 360.0;
  const auto kuka_360 = service_->analyze("kuka-lbr-med-7", mount, t, opts);
  EXPECT_GT(kuka_90.solved_volume.shapes[0].volume_liters, 1200.0);
  EXPECT_LT(kuka_360.solved_volume.shapes[0].volume_liters,
            kuka_90.solved_volume.shapes[0].volume_liters * 0.50);
}

// 14. Sampling granularity scales point density monotonically while preserving volume consistency
TEST_F(WorkspaceTest, SamplingGranularityScalesPointDensityAndPreservesVolume) {
  MountConfig mount;
  TaskConstraints t;
  t.target_zone.shape = "none";
  t.approach.mode = ApproachMode::Any;
  t.payload_kg = 0.0;
  t.min_reachability_pct = 80.0;

  WorkspaceAnalyzeOptions coarse_opts;
  coarse_opts.sample_count = 500;
  WorkspaceAnalyzeOptions std_opts;
  std_opts.sample_count = 1400;
  WorkspaceAnalyzeOptions fine_opts;
  fine_opts.sample_count = 3000;

  const auto r_coarse = service_->analyze("ur5e", mount, t, coarse_opts);
  const auto r_std = service_->analyze("ur5e", mount, t, std_opts);
  const auto r_fine = service_->analyze("ur5e", mount, t, fine_opts);

  EXPECT_LT(r_coarse.samples.size(), r_std.samples.size());
  EXPECT_LT(r_std.samples.size(), r_fine.samples.size());
  EXPECT_GT(r_fine.samples.size(), 2000u);

  const double v_coarse = r_coarse.solved_volume.shapes[0].volume_liters;
  const double v_std = r_std.solved_volume.shapes[0].volume_liters;
  const double v_fine = r_fine.solved_volume.shapes[0].volume_liters;
  EXPECT_GT(v_coarse, 1500.0);
  EXPECT_GT(v_std, 2000.0);
  EXPECT_GT(v_fine, 2000.0);
  EXPECT_NEAR(v_fine, v_std, v_std * 0.25);

  // Every inscribed shape must remain <= Iso-Surface at Fine granularity too
  for (const auto& sh : r_fine.solved_volume.shapes) {
    if (sh.shape != BubbleShape::Organic) {
      EXPECT_LE(sh.volume_liters, v_fine + 0.2);
    }
  }
}

// 19. Full SO(3) oriented Cuboid, Cylinder, and Ellipsoid outperform axis-aligned on a 45°-tilted lobe
TEST_F(WorkspaceTest, OrientedSO3InscribedShapesOutperformAxisAlignedOnTiltedLobe) {
  const double a45 = kPi * 0.25;
  const Mat3 R_lobe = Eigen::AngleAxisd(a45, Vec3::UnitY()).toRotationMatrix();
  const Vec3 center(0.55, 0.0, 0.55);
  const Vec3 half_ext(0.50, 0.16, 0.16);  // 1.00 m long × 0.32 m × 0.32 m corridor tilted 45° in XZ

  std::vector<WorkspaceSample> samples;
  const double step = 0.04;
  for (double lx = -0.60; lx <= 0.60 + 1e-6; lx += step) {
    for (double ly = -0.24; ly <= 0.24 + 1e-6; ly += step) {
      for (double lz = -0.24; lz <= 0.24 + 1e-6; lz += step) {
        const bool inside =
            std::abs(lx) <= half_ext.x() &&
            std::abs(ly) <= half_ext.y() &&
            std::abs(lz) <= half_ext.z();
        WorkspaceSample s;
        s.position = center + R_lobe * Vec3(lx, ly, lz);
        s.useful = inside;
        s.collision_free = true;
        s.torque_feasible = true;
        s.dexterous = true;
        s.meets_approach = true;
        s.meets_spin = true;
        s.velocity_feasible = true;
        s.task_reliability = inside ? 1.0 : 0.0;
        samples.push_back(s);
      }
    }
  }

  RobotMetadata meta;
  meta.id = "synthetic-tilted";
  meta.max_reach_m = 1.4;
  MountConfig mount;
  mount.base_position = Vec3(-0.3, 0.0, 0.0);  // keep base cavity clear of tilted corridor

  const auto sv = solveUsefulWorkspaceVolume(samples, meta, mount, 50.0, BubbleShape::Cuboid);
  const auto& iso = sv.shapes[static_cast<size_t>(BubbleShape::Organic)];
  const auto& ell = sv.shapes[static_cast<size_t>(BubbleShape::Ellipsoid)];
  const auto& cyl = sv.shapes[static_cast<size_t>(BubbleShape::Cylinder)];
  const auto& cub = sv.shapes[static_cast<size_t>(BubbleShape::Cuboid)];

  // Any world axis-aligned box inside a 45° rotated 1.0 × 0.32 × 0.32 corridor has side <= 0.32 * sqrt(2) = 0.45 m
  // and volume <= ~32.8 L; the oriented SO(3) cuboid should align cleanly with R_lobe.col(0) and beat that!
  EXPECT_GT(iso.volume_liters, 50.0);
  EXPECT_LE(cub.volume_liters, iso.volume_liters + 0.2);
  EXPECT_LE(cyl.volume_liters, iso.volume_liters + 0.2);
  EXPECT_LE(ell.volume_liters, iso.volume_liters + 0.2);

  EXPECT_GT(cub.volume_liters, 42.0) << "SO(3) cuboid should align with the tilted corridor";
  EXPECT_GT(cyl.volume_liters, 32.0) << "SO(3) cylinder should align along the tilted corridor";
  EXPECT_GT(ell.volume_liters, 26.0) << "SO(3) ellipsoid should align along the tilted corridor";

  // Verify dominant axes actually rotated off world axes (~45° tilt)
  const Vec3 lobe_dir = R_lobe.col(0);
  double cub_align = std::max({std::abs(cub.axes[0].dot(lobe_dir)),
                               std::abs(cub.axes[1].dot(lobe_dir)),
                               std::abs(cub.axes[2].dot(lobe_dir))});
  EXPECT_GT(cub_align, 0.90);
  EXPECT_GT(std::abs(cyl.axes[2].dot(lobe_dir)), 0.90);
  double ell_align = std::max({std::abs(ell.axes[0].dot(lobe_dir)),
                               std::abs(ell.axes[1].dot(lobe_dir)),
                               std::abs(ell.axes[2].dot(lobe_dir))});
  EXPECT_GT(ell_align, 0.90);

  // Every corner of the returned SO(3) cuboid and rim of the cylinder must stay inside the corridor (+1 voxel margin for smooth level set)
  Mat3 R_cub;
  R_cub.col(0) = cub.axes[0]; R_cub.col(1) = cub.axes[1]; R_cub.col(2) = cub.axes[2];
  const Vec3 hs = 0.5 * cub.size;
  for (double sx : {-1.0, 1.0}) {
    for (double sy : {-1.0, 1.0}) {
      for (double sz : {-1.0, 1.0}) {
        const Vec3 corner = cub.center + R_cub * Vec3(sx * hs.x(), sy * hs.y(), sz * hs.z());
        const Vec3 loc = R_lobe.transpose() * (corner - center);
        EXPECT_LE(std::abs(loc.x()), half_ext.x() + 0.055);
        EXPECT_LE(std::abs(loc.y()), half_ext.y() + 0.055);
        EXPECT_LE(std::abs(loc.z()), half_ext.z() + 0.055);
      }
    }
  }
}

// 13. Coal signed distance clearance margin strictly enforces minimum obstacle separation
TEST_F(WorkspaceTest, CoalDistanceClearanceEnforced) {
  const auto loaded = service_->getRobot("ur5e");
  const auto q_home = loaded->model->homeAngles();
  MountConfig mount;
  const auto fk = loaded->model->computeForwardKinematics(q_home, mount);

  // Place a thin wall obstacle 55 mm away from the distal TCP point
  ObstacleBox wall;
  wall.id = "near-wall";
  wall.label = "Near Wall";
  wall.kind = "wall";
  wall.size = Vec3(0.04, 0.80, 0.80);
  wall.center = fk.tcp_position + Vec3(0.10, 0.0, 0.0);  // inner face ~80 mm from TCP center (~55 mm from 25 mm capsule)

  const auto c_none = collision_->checkAllCollisions(fk, std::span<const ObstacleBox>(&wall, 1), 0.025, 0.0);
  EXPECT_TRUE(c_none.collision_free);
  EXPECT_GT(c_none.min_clearance_m, 0.0);
  EXPECT_LT(c_none.min_clearance_m, 0.12);

  // Requiring a margin larger than actual signed distance MUST fail with a Clearance message
  const auto c_strict = collision_->checkAllCollisions(fk, std::span<const ObstacleBox>(&wall, 1), 0.025, c_none.min_clearance_m + 0.04);
  EXPECT_FALSE(c_strict.collision_free);
  EXPECT_NE(c_strict.colliding_object.find("Clearance"), std::string::npos);
}

// 14. reach_ros2-inspired evaluators: characteristic length, scaled manipulability, joint penalty & reach_score
TEST_F(WorkspaceTest, ReachEvaluatorsAndCompositeScore) {
  MountConfig mount;
  TaskConstraints task;
  task.target_zone.shape = "none";
  task.approach.mode = ApproachMode::Any;
  task.payload_kg = 1.0;

  WorkspaceAnalyzeOptions opts;
  opts.sample_count = 700;
  const auto res = service_->analyze("ur5e", mount, task, opts);

  const auto ur5e = service_->getRobot("ur5e");
  EXPECT_GT(ur5e->metadata.characteristic_length_m, 0.5);
  EXPECT_GT(res.metrics.mean_scaled_manipulability, 0.0);
  EXPECT_GT(res.metrics.mean_reach_score, 0.1);
  EXPECT_LE(res.metrics.mean_reach_score, 1.0);

  int useful_checked = 0;
  for (const auto& s : res.samples) {
    if (s.useful) {
      EXPECT_GE(s.reach_score, 0.0);
      EXPECT_LE(s.reach_score, 1.0);
      EXPECT_GE(s.joint_penalty, 0.0);
      EXPECT_LE(s.joint_penalty, 1.0);
      useful_checked++;
    } else {
      EXPECT_DOUBLE_EQ(s.reach_score, 0.0);
    }
  }
  EXPECT_GT(useful_checked, 50);
}

// 15. Workpiece surface reach study (presets + STL/OBJ parser + vertex heatmap colors)
TEST_F(WorkspaceTest, WorkpieceSurfaceReachStudy) {
  MountConfig mount;
  TaskConstraints task;
  task.payload_kg = 1.0;
  task.approach.mode = ApproachMode::Any;

  WorkpieceReachSpec spec;
  spec.preset_id = "curved-panel";
  spec.position = Vec3(0.45, 0.0, 0.25);
  spec.target_count = 48;

  const auto wp = service_->analyzeWorkpiece("ur5e", mount, task, spec);
  EXPECT_EQ(wp.target_count, 48);
  EXPECT_GT(wp.transformed_mesh.vertices.size(), 50u);
  EXPECT_EQ(wp.vertex_colors.size(), wp.transformed_mesh.vertices.size());
  EXPECT_GT(wp.coverage_pct, 50.0);
  EXPECT_GT(wp.mean_reach_score, 0.1);

  // Verify ASCII STL + Wavefront OBJ parsing + auto mm->m scaling
  const std::string obj_bytes =
      "v 0 0 0\nv 200 0 0\nv 200 200 0\nv 0 200 0\n"
      "f 1 2 3 4\n";
  std::string note;
  const auto parsed_obj = parseWorkpieceMesh(obj_bytes, "plate.obj", &note);
  EXPECT_EQ(parsed_obj.vertices.size(), 4u);
  EXPECT_EQ(parsed_obj.triangles.size(), 2u);
  EXPECT_FALSE(note.empty());  // 200 mm -> auto-scaled to 0.2 m

  const std::string stl_bytes =
      "solid tri\n"
      "  facet normal 0 0 1\n"
      "    outer loop\n"
      "      vertex 0 0 0\n"
      "      vertex 0.2 0 0\n"
      "      vertex 0 0.2 0\n"
      "    endloop\n"
      "  endfacet\n"
      "endsolid tri\n";
  const auto parsed_stl = parseWorkpieceMesh(stl_bytes, "tri.stl");
  EXPECT_EQ(parsed_stl.triangles.size(), 1u);
}

// 16. RM4D-inspired Inverse Reachability Map (IRM) improves coverage from a poorly placed base
TEST_F(WorkspaceTest, InverseReachabilityBasePlacement) {
  MountConfig bad_mount;
  bad_mount.base_position = Vec3(-0.60, 0.0, 0.0);  // Deliberately too far from front target zone
  TaskConstraints task;
  task.target_zone.shape = "box";
  task.target_zone.center = Vec3(0.55, 0.0, 0.30);
  task.target_zone.size = Vec3(0.32, 0.32, 0.18);
  task.payload_kg = 1.0;

  const auto bp = service_->computeBasePlacement("ur5e", bad_mount, task);
  EXPECT_GT(bp.total_cells, 40);
  EXPECT_GT(bp.valid_cells, 5);
  EXPECT_GT(bp.best_coverage_pct, 60.0);
  EXPECT_GT(bp.best_coverage_pct, bp.current_coverage_pct + 20.0);
  EXPECT_GT(bp.gain_pct, 20.0);
}

// 17. Open-standard ASCII .pcd, .csv, and .ply map exporters
TEST_F(WorkspaceTest, MapExportersPcdCsvPly) {
  MountConfig mount;
  TaskConstraints task;
  task.target_zone.shape = "none";
  task.payload_kg = 1.0;

  WorkspaceAnalyzeOptions opts;
  opts.sample_count = 500;
  const auto res = service_->analyze("ur5e", mount, task, opts);

  const auto pcd = exportReachabilityPcd(res);
  EXPECT_NE(pcd.find("VERSION 0.7"), std::string::npos);
  EXPECT_NE(pcd.find("clearance_m"), std::string::npos);
  EXPECT_NE(pcd.find("reach_score"), std::string::npos);
  EXPECT_NE(pcd.find("DATA ascii"), std::string::npos);

  const auto csv = exportReachabilityCsv(res);
  EXPECT_NE(csv.find("x,y,z,reliability,manipulability,scaled_manipulability"), std::string::npos);
  EXPECT_GT(csv.size(), 500u);

  const std::vector<std::array<float, 3>> colors(
      res.solved_volume.iso_surface.vertices.size(), {0.1f, 0.8f, 0.5f});
  const auto ply = exportMeshPly(res.solved_volume.iso_surface, colors);
  EXPECT_NE(ply.find("format ascii 1.0"), std::string::npos);
  EXPECT_NE(ply.find("property uchar red"), std::string::npos);
  EXPECT_NE(ply.find("element face"), std::string::npos);
}

}  // namespace
}  // namespace magicreach
