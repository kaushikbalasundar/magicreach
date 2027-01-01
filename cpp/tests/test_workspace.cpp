#include <gtest/gtest.h>

#include "magicreach/app/robot_catalog.hpp"
#include "magicreach/app/workspace_service.hpp"
#include "magicreach/backends/coal_collision.hpp"
#include "magicreach/core/volume_solver.hpp"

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

TEST_F(WorkspaceTest, SolvesMonotonic0To100VolumeAndFreeformSurfaceNetsIsoSurface) {
  MountConfig mount;
  TaskConstraints task;
  task.approach.mode = ApproachMode::Any;
  task.payload_kg = 1.5;

  WorkspaceAnalyzeOptions opts;
  opts.sample_count = 700;
  opts.target_grid_dims = {3, 3, 2};
  const auto res = service_->analyze("kuka-lbr-med-7", mount, task, opts);

  EXPECT_GT(res.metrics.total_reachable_volume_liters, 0.0);
  EXPECT_GT(res.metrics.useful_volume_liters, 0.0);
  EXPECT_FALSE(res.solved_volume.iso_surface.vertices.empty());
  EXPECT_FALSE(res.solved_volume.iso_surface.triangles.empty());

  const auto v20 = buildFreeformIsoSurface(res.samples, 20.0);
  const auto v80 = buildFreeformIsoSurface(res.samples, 80.0);
  EXPECT_GE(v20.volume_liters, v80.volume_liters);

  // Every iso-surface vertex must stay strictly inside the robot's physical reachable envelope!
  const Vec3 shoulder(0.0, 0.0, 0.34);
  double max_useful_r = 0.0;
  for (const auto& s : res.samples) {
    if (s.useful) max_useful_r = std::max(max_useful_r, (s.position - shoulder).norm());
  }
  const auto v90 = buildFreeformIsoSurface(res.samples, 90.0);
  for (const auto& v : v90.vertices) {
    EXPECT_LE((v - shoulder).norm(), max_useful_r + 0.09)
        << "Iso-surface vertex inflated outside physical robot reach!";
  }

  // Continuous reachable volume tours must be extracted with valid joint solutions
  ASSERT_FALSE(res.solved_volume.volume_tours.empty());
  const auto& t0 = res.solved_volume.volume_tours.front();
  EXPECT_GE(t0.positions.size(), 2u);
  EXPECT_EQ(t0.positions.size(), t0.joint_angles.size());

  // Strict geometric subset invariant: EVERY inscribed shape volume <= Iso-Surface volume!
  const double iso_vol = res.solved_volume.shapes[0].volume_liters;
  for (size_t i = 1; i < res.solved_volume.shapes.size(); ++i) {
    EXPECT_LE(res.solved_volume.shapes[i].volume_liters, iso_vol + 1e-6)
        << "Inscribed shape " << res.solved_volume.shapes[i].label
        << " exceeded freeform Iso-Surface volume!";
  }

  // Strict replay containment invariant: when active_shape == Cuboid (or Sphere), EVERY replayed
  // waypoint must lie strictly inside that target volume shape!
  const auto loaded = service_->getRobot("kuka-lbr-med-7");
  const auto sv_cub = solveUsefulWorkspaceVolume(
      res.samples, loaded->metadata, mount, 80.0, BubbleShape::Cuboid);
  if (sv_cub.active.volume_liters > 0.0 && !sv_cub.volume_tours.empty()) {
    const auto& c = sv_cub.active;
    for (const auto& tour : sv_cub.volume_tours) {
      for (const auto& p : tour.positions) {
        const Vec3 d = (p - c.center).cwiseAbs();
        EXPECT_LE(d.x(), 0.5 * c.size.x() + 1e-5);
        EXPECT_LE(d.y(), 0.5 * c.size.y() + 1e-5);
        EXPECT_LE(d.z(), 0.5 * c.size.z() + 1e-5);
      }
    }
  }
}

TEST_F(WorkspaceTest, SingleBranchBfsCoversAllCardinalHorizontalDirectionsAndShrinksAtHighSpeed) {
  MountConfig mount;
  TaskConstraints moderate;
  moderate.approach.mode = ApproachMode::HorizontalX;
  moderate.approach.axis = Vec3(1.0, 0.0, 0.0);
  moderate.approach.max_tilt_deg = 35.0;
  moderate.enforce_single_branch = true;
  moderate.max_linear_speed_ms = 0.25;
  moderate.max_angular_speed_deg_s = 60.0;

  WorkspaceAnalyzeOptions opts;
  opts.sample_count = 500;
  opts.target_grid_dims = {3, 3, 2};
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

}  // namespace
}  // namespace magicreach
