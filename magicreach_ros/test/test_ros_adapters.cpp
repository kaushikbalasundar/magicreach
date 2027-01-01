#include <gtest/gtest.h>

#include "magicreach/app/robot_catalog.hpp"
#include "magicreach/app/workspace_service.hpp"
#include "magicreach/backends/coal_collision.hpp"
#include "magicreach/backends/pinocchio_model.hpp"
#include "magicreach_ros/ros_conversions.hpp"
#include "magicreach_ros/visualization_builders.hpp"

namespace magicreach_ros {
namespace {

TEST(RosAdaptersTest, BuildsValidPointCloud2MarkerArrayJointStateAndTfMessages) {
  auto col = std::make_shared<magicreach::CoalCollisionChecker>();
  auto cat = std::make_shared<magicreach::RobotCatalog>(
      magicreach::RobotCatalog::findDefaultUrdfDir(), col);
  magicreach::WorkspaceService svc(cat, col);

  magicreach::MountConfig mount;
  magicreach::TaskConstraints task;
  task.approach.mode = magicreach::ApproachMode::TopDown;
  task.required_tool_z_spin_deg = 90.0;

  magicreach::WorkspaceAnalyzeOptions opts;
  opts.sample_count = 300;
  opts.target_grid_dims = {3, 3, 2};
  const auto res = svc.analyze("kuka-lbr-med-7", mount, task, opts);

  const auto loaded = svc.getRobot("kuka-lbr-med-7");
  const auto q = loaded->model->homeAngles();
  const auto fk = loaded->model->computeForwardKinematics(q, mount);
  const auto ell = loaded->model->computeManipulability(fk);
  const auto [taus, ratio] = loaded->model->computeStaticTorques(q, fk, mount, task.payload_kg);
  (void)ratio;

  const rclcpp::Time stamp(0, 0, RCL_ROS_TIME);
  const auto cloud = buildWorkspaceCloudMsg(res, "world", stamp);
  EXPECT_EQ(cloud.width, res.samples.size());
  EXPECT_EQ(cloud.fields.size(), 9u);
  EXPECT_EQ(cloud.point_step, 36u);

  const auto markers = buildWorkspaceMarkersMsg(res, fk, ell, "world", stamp);
  EXPECT_GE(markers.markers.size(), 2u);

  const auto gizmos = buildLiveGizmosMsg(task, fk, ell, "world", stamp);
  EXPECT_GE(gizmos.markers.size(), 3u);

  const auto js = buildJointStateMsg(*loaded->model, q, taus, stamp);
  EXPECT_EQ(js.name.size(), 7u);
  EXPECT_EQ(js.position.size(), 7u);
  EXPECT_EQ(js.effort.size(), 7u);

  auto* pin = dynamic_cast<const magicreach::PinocchioModel*>(loaded->model.get());
  ASSERT_NE(pin, nullptr);
  const auto tfs = buildAllLinkTransforms(*pin, q, mount, "world", stamp);
  EXPECT_GE(tfs.size(), 7u);

  const auto st = toStateMsg(res, loaded->metadata, loaded->model.get(), {}, true, stamp);
  EXPECT_EQ(st.active_robot.id, "kuka-lbr-med-7");
  EXPECT_EQ(st.shape_bubbles.size(), 5u);
  EXPECT_EQ(st.curve_thresholds.size(), 7u);
  EXPECT_TRUE(st.workspace_solved);

  if (!res.solved_volume.volume_tours.empty()) {
    const auto rm = buildReplayMarkersMsg(
        res.solved_volume.volume_tours, 0, 0, fk.tcp_position, "world", stamp);
    EXPECT_GT(rm.markers.size(), 2u);
  }
}

}  // namespace
}  // namespace magicreach_ros
