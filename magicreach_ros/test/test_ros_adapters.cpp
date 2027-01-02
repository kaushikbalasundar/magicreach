#include <gtest/gtest.h>

#include "magicreach/app/robot_catalog.hpp"
#include "magicreach/app/workspace_service.hpp"
#include "magicreach/backends/coal_collision.hpp"
#include "magicreach/backends/pinocchio_model.hpp"
#include "magicreach/core/volume_solver.hpp"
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
  opts.sample_count = 700;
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
  const auto cloud_sliced = buildWorkspaceCloudMsg(res, "world", stamp, SliceSpec{"xz", 0.0});
  magicreach::WorkspaceAnalysisResult empty_res;
  const auto cloud_empty = buildWorkspaceCloudMsg(empty_res, "world", stamp);
  // Constant fixed-width PointCloud2 prevents WebGL InterleavedBuffer byteLength shrink crashes
  EXPECT_EQ(cloud.width, 6000u);
  EXPECT_EQ(cloud_sliced.width, cloud.width);
  EXPECT_EQ(cloud_empty.width, cloud.width);
  EXPECT_EQ(cloud.data.size(), 6000u * 44u);
  EXPECT_EQ(cloud_sliced.data.size(), cloud.data.size());
  EXPECT_EQ(cloud_empty.data.size(), cloud.data.size());
  EXPECT_EQ(cloud.fields.size(), 11u);
  EXPECT_EQ(cloud.point_step, 44u);

  // Workpiece surface reach heatmap & base placement markers
  magicreach::WorkpieceReachSpec wp_spec;
  wp_spec.preset_id = "curved-panel";
  wp_spec.target_count = 36;
  const auto wp = svc.analyzeWorkpiece("ur5e", mount, task, wp_spec);
  const auto wp_markers = buildWorkpieceHeatmapMarkers(wp, "world", stamp);
  EXPECT_GE(wp_markers.markers.size(), 3u);

  // Interactive 3D Workpiece drag/rotate marker
  const auto wp_im = buildWorkpieceInteractiveMarker(
      "Curved Panel", magicreach::Vec3(0.48, 0.0, 0.26), magicreach::Vec3(0.0, 0.2, 0.5), "world");
  EXPECT_EQ(wp_im.name, "workpiece");
  const double qnorm = std::sqrt(
      wp_im.pose.orientation.x * wp_im.pose.orientation.x +
      wp_im.pose.orientation.y * wp_im.pose.orientation.y +
      wp_im.pose.orientation.z * wp_im.pose.orientation.z +
      wp_im.pose.orientation.w * wp_im.pose.orientation.w);
  EXPECT_NEAR(qnorm, 1.0, 1e-6);
  int move3d_cnt = 0, move_axis_cnt = 0, rot_axis_cnt = 0;
  for (const auto& c : wp_im.controls) {
    if (c.interaction_mode == visualization_msgs::msg::InteractiveMarkerControl::MOVE_3D) move3d_cnt++;
    if (c.interaction_mode == visualization_msgs::msg::InteractiveMarkerControl::MOVE_AXIS) move_axis_cnt++;
    if (c.interaction_mode == visualization_msgs::msg::InteractiveMarkerControl::ROTATE_AXIS) rot_axis_cnt++;
  }
  EXPECT_EQ(move3d_cnt, 1);
  EXPECT_EQ(move_axis_cnt, 3);
  EXPECT_EQ(rot_axis_cnt, 3);

  const auto bp = svc.computeBasePlacement("ur5e", mount, task, 0.0, 0.0, &wp);
  const auto bp_markers = buildBasePlacementMarkers(bp, "world", stamp);
  EXPECT_GE(bp_markers.markers.size(), 3u);

  // Static workspace markers + dynamic live gizmos cleanly separated
  const auto markers = buildWorkspaceMarkersMsg(res, fk, ell, "world", stamp, true);
  EXPECT_GE(markers.markers.size(), 2u);
  for (const auto& m : markers.markers) {
    EXPECT_NE(m.ns, "ellipsoid") << "Live ellipsoid must live on /magicreach/live_gizmos";
  }

  const auto gizmos = buildLiveGizmosMsg(task, fk, ell, "world", stamp);
  EXPECT_GE(gizmos.markers.size(), 3u);

  // Live Slice cutaway must reduce BOTH iso_surface and continuous reach_envelope triangle counts
  const auto sliced = buildWorkspaceMarkersMsg(res, fk, ell, "world", stamp, true, SliceSpec{"xz", 0.0});
  size_t full_pts = 0, sliced_pts = 0;
  size_t full_reach_pts = 0, sliced_reach_pts = 0;
  for (const auto& m : markers.markers) {
    if (m.ns == "iso_surface") full_pts += m.points.size();
    if (m.ns == "reach_envelope") full_reach_pts += m.points.size();
  }
  for (const auto& m : sliced.markers) {
    if (m.ns == "iso_surface") sliced_pts += m.points.size();
    if (m.ns == "reach_envelope") sliced_reach_pts += m.points.size();
  }
  EXPECT_GT(full_reach_pts, 0u) << "Continuous outer reach_envelope surface must be emitted";
  EXPECT_GT(sliced_reach_pts, 0u);
  EXPECT_LT(sliced_reach_pts, full_reach_pts);
  if (full_pts > 0) {
    EXPECT_GT(sliced_pts, 0u);
    EXPECT_LT(sliced_pts, full_pts);
  }

  // Inscribed shapes must emit consistent TRIANGLE_LIST + LINE_LIST wireframe + TEXT label
  auto res_cub = res;
  res_cub.solved_volume = magicreach::solveUsefulWorkspaceVolume(
      res.samples, loaded->metadata, mount, 80.0, magicreach::BubbleShape::Cuboid);
  if (res_cub.solved_volume.active.volume_liters > 0.0) {
    const auto cub_markers = buildWorkspaceMarkersMsg(res_cub, fk, ell, "world", stamp, true);
    bool has_tri = false, has_wire = false, has_lbl = false;
    for (const auto& m : cub_markers.markers) {
      if (m.ns == "inscribed_shape" && m.type == visualization_msgs::msg::Marker::TRIANGLE_LIST) has_tri = true;
      if (m.ns == "inscribed_shape" && m.type == visualization_msgs::msg::Marker::LINE_LIST) has_wire = true;
      if (m.ns == "inscribed_shape" && m.type == visualization_msgs::msg::Marker::TEXT_VIEW_FACING) has_lbl = true;
    }
    EXPECT_TRUE(has_tri);
    EXPECT_TRUE(has_wire);
    EXPECT_TRUE(has_lbl);
  }

  // Optional target_zone.shape == "none" must emit zero target_zone_box wireframe markers
  auto task_no_grid = task;
  task_no_grid.target_zone.shape = "none";
  const auto gizmos_no_grid = buildLiveGizmosMsg(task_no_grid, fk, ell, "world", stamp);
  for (const auto& m : gizmos_no_grid.markers) {
    EXPECT_NE(m.ns, "target_zone_box");
  }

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

TEST(RosAdaptersTest, TargetZoneGizmosReflectBoxSurfaceCylinderAndNoneShapes) {
  auto col = std::make_shared<magicreach::CoalCollisionChecker>();
  auto cat = std::make_shared<magicreach::RobotCatalog>(
      magicreach::RobotCatalog::findDefaultUrdfDir(), col);
  const auto loaded = cat->getRobot("kuka-lbr-med-7");
  const magicreach::MountConfig mount;
  const auto fk = loaded->model->computeForwardKinematics(loaded->model->homeAngles(), mount);
  const auto ell = loaded->model->computeManipulability(fk);
  const rclcpp::Time stamp(0, 0, RCL_ROS_TIME);

  auto countZoneGeom = [&](const std::string& shape) {
    magicreach::TaskConstraints t;
    t.target_zone.shape = shape;
    t.target_zone.center = magicreach::Vec3(0.45, 0.0, 0.30);
    t.target_zone.size = magicreach::Vec3(0.40, 0.36, 0.24);
    const auto arr = buildLiveGizmosMsg(t, fk, ell, "world", stamp);
    size_t tris = 0, lines = 0;
    for (const auto& m : arr.markers) {
      if (m.ns != "target_zone_box") continue;
      if (m.type == visualization_msgs::msg::Marker::TRIANGLE_LIST) tris += m.points.size();
      if (m.type == visualization_msgs::msg::Marker::LINE_LIST && m.id == 50) lines += m.points.size();
    }
    return std::pair<size_t, size_t>{tris, lines};
  };

  const auto [none_t, none_l] = countZoneGeom("none");
  EXPECT_EQ(none_t, 0u);
  EXPECT_EQ(none_l, 0u);

  const auto [box_t, box_l] = countZoneGeom("box");
  const auto [surf_t, surf_l] = countZoneGeom("surface");
  const auto [cyl_t, cyl_l] = countZoneGeom("cylinder");

  // 3D Box: 6 faces * 4 double-sided tris * 3 verts = 72, 12 edges = 24 line verts
  EXPECT_EQ(box_t, 72u);
  EXPECT_EQ(box_l, 24u);
  // 2D Surface: 1 flat quad * 4 double-sided tris * 3 verts = 12, 4x4 grid = 10 lines * 2 = 20 verts
  EXPECT_EQ(surf_t, 12u);
  EXPECT_EQ(surf_l, 20u);
  // Cylinder: 32 segments barrel + caps > 300 verts, 2 rings + 8 ribs = 144 line verts
  EXPECT_GT(cyl_t, 300u);
  EXPECT_EQ(cyl_l, 144u);
}

TEST(RosAdaptersTest, InfeasibleZeroVolumeEmitsNoGreenEnvelopeAndObstaclesEmitCubes) {
  auto col = std::make_shared<magicreach::CoalCollisionChecker>();
  auto cat = std::make_shared<magicreach::RobotCatalog>(
      magicreach::RobotCatalog::findDefaultUrdfDir(), col);
  magicreach::WorkspaceService svc(cat, col);

  magicreach::MountConfig mount;
  magicreach::TaskConstraints task;
  task.target_zone.shape = "none";
  task.payload_kg = 15.0;  // Exceeds KUKA 7 kg rated payload -> 0 L infeasible
  task.obstacles = {
      magicreach::ObstacleBox{"obs1", "Wall", "wall", magicreach::Vec3(0.5, 0.0, 0.4), magicreach::Vec3(0.1, 1.0, 0.8)},
      magicreach::ObstacleBox{"obs2", "Table", "table", magicreach::Vec3(0.0, 0.0, -0.05), magicreach::Vec3(1.2, 1.2, 0.1)},
  };

  magicreach::WorkspaceAnalyzeOptions opts;
  opts.sample_count = 500;
  const auto res = svc.analyze("kuka-lbr-med-7", mount, task, opts);
  const auto loaded = svc.getRobot("kuka-lbr-med-7");
  const auto fk = loaded->model->computeForwardKinematics(loaded->model->homeAngles(), mount);
  const auto ell = loaded->model->computeManipulability(fk);
  const rclcpp::Time stamp(0, 0, RCL_ROS_TIME);

  const auto markers = buildWorkspaceMarkersMsg(res, fk, ell, "world", stamp, true);
  for (const auto& m : markers.markers) {
    EXPECT_NE(m.ns, "iso_surface") << "Infeasible 0 L solve must not emit green iso_surface";
    EXPECT_NE(m.ns, "inscribed_shape") << "Infeasible 0 L solve must not emit green inscribed_shape";
  }

  const auto gizmos = buildLiveGizmosMsg(task, fk, ell, "world", stamp);
  int obs_cubes = 0;
  for (const auto& m : gizmos.markers) {
    if (m.ns == "obstacles" && m.type == visualization_msgs::msg::Marker::CUBE) obs_cubes++;
  }
  EXPECT_EQ(obs_cubes, 2);

  const auto clear_msg = buildClearMarkersMsg("world", stamp);
  ASSERT_EQ(clear_msg.markers.size(), 1u);
  EXPECT_EQ(clear_msg.markers[0].action, visualization_msgs::msg::Marker::DELETEALL);
}

}  // namespace
}  // namespace magicreach_ros
