#include <gtest/gtest.h>

#include "magicreach/app/robot_catalog.hpp"
#include "magicreach/backends/coal_collision.hpp"
#include "magicreach/core/velocity_polytope.hpp"

namespace magicreach {
namespace {

class BackendsTest : public ::testing::Test {
 protected:
  void SetUp() override {
    collision_ = std::make_shared<CoalCollisionChecker>();
    catalog_ = std::make_shared<RobotCatalog>(RobotCatalog::findDefaultUrdfDir(), collision_);
  }
  std::shared_ptr<CoalCollisionChecker> collision_;
  std::shared_ptr<RobotCatalog> catalog_;
};

TEST_F(BackendsTest, LoadsAll12OfficialUrdfsAndPassesCoalSelfCollisionAtHome) {
  const auto robots = catalog_->listRobots();
  ASSERT_EQ(robots.size(), 12u);

  const MountConfig mount;
  for (const auto& meta : robots) {
    const auto loaded = catalog_->getRobot(meta.id);
    ASSERT_NE(loaded, nullptr);
    EXPECT_EQ(loaded->model->dof(), meta.dof) << "DOF mismatch for " << meta.id;

    const auto q_home = loaded->model->homeAngles();
    const auto fk = loaded->model->computeForwardKinematics(q_home, mount);
    EXPECT_EQ(fk.jacobian_world.rows(), 6);
    EXPECT_EQ(fk.jacobian_world.cols(), meta.dof);
    EXPECT_TRUE(fk.tcp_position.allFinite());

    const auto self_col = collision_->checkSelfCollision(fk);
    EXPECT_TRUE(self_col.collision_free)
        << meta.id << " home pose falsely flagged: " << self_col.colliding_object;
  }
}

TEST_F(BackendsTest, CoalDetectsFoldedSelfCollisionAndSceneObstacleCollision) {
  const auto rebot = catalog_->getRobot("seeed-rebot-b601");
  const MountConfig mount;

  Eigen::VectorXd q_folded(6);
  q_folded << 0.0, -0.7854, 0.0, 0.0, 0.6109, 0.0;
  const auto fk_folded = rebot->model->computeForwardKinematics(q_folded, mount);
  const auto self_res = collision_->checkSelfCollision(fk_folded);
  EXPECT_FALSE(self_res.collision_free);
  EXPECT_NE(self_res.colliding_object.find("Self-collision"), std::string::npos);

  const auto fk_home = rebot->model->computeForwardKinematics(rebot->model->homeAngles(), mount);
  ObstacleBox wall{"w1", "Safety Wall", "wall", fk_home.tcp_position, Vec3(0.1, 0.5, 0.5)};
  std::vector<ObstacleBox> obs = {wall};
  const auto obs_res = collision_->checkAllCollisions(fk_home, obs);
  EXPECT_FALSE(obs_res.collision_free);
  EXPECT_EQ(obs_res.colliding_object, "Safety Wall");
}

TEST_F(BackendsTest, TracIkRoundTripsFkAcross4To7DofArms) {
  const MountConfig mount;
  const std::vector<std::string> arm_ids = {
      "openmanipulator-x",
      "lerobot-so101",
      "ur5e",
      "seeed-rebot-b601",
      "kuka-lbr-med-7",
      "franka-panda",
  };

  for (const auto& id : arm_ids) {
    const auto loaded = catalog_->getRobot(id);
    const auto q_true = loaded->model->homeAngles();
    const auto fk_true = loaded->model->computeForwardKinematics(q_true, mount);

    IkRequest req;
    req.target_position = fk_true.tcp_position;
    req.mount = mount;
    req.position_tolerance_m = 0.012;
    req.multi_start = true;
    const auto sol = loaded->ik_solver->solve(req);

    EXPECT_TRUE(sol.success) << "IK failed for " << id;
    EXPECT_LT(sol.position_error_m, 0.018) << "Pos error too large for " << id;
    EXPECT_TRUE(sol.collision.collision_free) << "IK returned colliding pose for " << id;
  }
}

TEST_F(BackendsTest, PinocchioGravityAndVelocityPolytopeBehavePhysically) {
  const auto kuka = catalog_->getRobot("kuka-lbr-med-7");
  const MountConfig mount;
  const auto q = kuka->model->homeAngles();
  const auto fk = kuka->model->computeForwardKinematics(q, mount);

  const auto [tau0, ratio0] = kuka->model->computeStaticTorques(q, fk, mount, 0.0);
  const auto [tau5, ratio5] = kuka->model->computeStaticTorques(q, fk, mount, 5.0);
  EXPECT_GT(tau5.norm(), tau0.norm());
  EXPECT_GT(ratio5, ratio0);

  const auto vel_ok = computeVelocityCapabilities(*kuka->model, fk, 0.15, 30.0);
  EXPECT_TRUE(vel_ok.feasible);
  EXPECT_GT(vel_ok.max_linear_speed_ms, 0.15);
  EXPECT_GT(vel_ok.max_angular_speed_deg_s, 30.0);

  const auto vel_fail = computeVelocityCapabilities(*kuka->model, fk, 8.0, 900.0);
  EXPECT_FALSE(vel_fail.feasible);
}

}  // namespace
}  // namespace magicreach
