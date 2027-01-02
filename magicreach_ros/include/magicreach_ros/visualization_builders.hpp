#pragma once

#include "magicreach/backends/pinocchio_model.hpp"
#include "magicreach/core/base_placement.hpp"
#include "magicreach/core/ports.hpp"
#include "magicreach/core/workpiece_reach.hpp"

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/time.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/interactive_marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <string>
#include <vector>

namespace magicreach_ros {

/**
 * Builds a binary PointCloud2 with fields:
 *   x, y, z (FLOAT32), rgb (FLOAT32 packed), feasible, manipulability, torque, speed, spin (FLOAT32).
 * Compatible with zenoh-ros-web/viz point-cloud live GPU colorBy switching and RViz2.
 */
struct SliceSpec {
  std::string axis{"none"};  // none | xy | xz | yz
  double position{0.0};
};

sensor_msgs::msg::PointCloud2 buildWorkspaceCloudMsg(
    const magicreach::WorkspaceAnalysisResult& analysis,
    const std::string& frame_id,
    const rclcpp::Time& stamp,
    const SliceSpec& slice = {});

/**
 * Builds static workspace MarkerArray (/magicreach/workspace_markers — published only on solve/slice):
 *   - iso_surface (TRIANGLE_LIST freeform Surface Nets feasible bubble, supports live cutaway slice)
 *   - inscribed_shape (Sphere / Ellipsoid / Cylinder / Cuboid)
 *   - singularities (SPHERE_LIST crimson markers where 6-DOF SVD condition number exceeds limit)
 *   - slice_plane (cyan cross-section frame when XY/XZ/YZ slice is active)
 *   - target_grid (pass/fail probe spheres)
 */
visualization_msgs::msg::MarkerArray buildWorkspaceMarkersMsg(
    const magicreach::WorkspaceAnalysisResult& analysis,
    const magicreach::ForwardKinematicsState& live_fk,
    const magicreach::ManipulabilityEllipsoid& live_ell,
    const std::string& frame_id,
    const rclcpp::Time& stamp,
    bool include_workspace_envelope = true,
    const SliceSpec& slice = {});

/**
 * Builds lightweight dynamic gizmo MarkerArray (/magicreach/live_gizmos — < 1 KB, safe for 10 Hz updates):
 *   - ellipsoid (yellow Yoshikawa manipulability ellipsoid at TCP)
 *   - approach_cone (amber cone at TCP)
 *   - spin_spiral (cyan helical spiral around tool0 +Z)
 *   - obstacles (translucent keep-out boxes)
 */
visualization_msgs::msg::MarkerArray buildLiveGizmosMsg(
    const magicreach::TaskConstraints& task,
    const magicreach::ForwardKinematicsState& live_fk,
    const magicreach::ManipulabilityEllipsoid& live_ell,
    const std::string& frame_id,
    const rclcpp::Time& stamp);

visualization_msgs::msg::MarkerArray buildReplayMarkersMsg(
    const std::vector<magicreach::ContinuousVolumeTour>& tours,
    int active_volume_idx,
    int active_point_idx,
    const magicreach::Vec3& current_tcp,
    const std::string& frame_id,
    const rclcpp::Time& stamp);

visualization_msgs::msg::MarkerArray buildClearMarkersMsg(
    const std::string& frame_id,
    const rclcpp::Time& stamp);

sensor_msgs::msg::JointState buildJointStateMsg(
    const magicreach::IKinematicsModel& model,
    const Eigen::VectorXd& q,
    const Eigen::VectorXd& torques_nm,
    const rclcpp::Time& stamp);

/**
 * Publishes world -> base_link and all Pinocchio body link transforms so dynamic robot switching
 * works cleanly in zenoh-ros-web and RViz2 without restarting robot_state_publisher.
 */
std::vector<geometry_msgs::msg::TransformStamped> buildAllLinkTransforms(
    const magicreach::PinocchioModel& model,
    const Eigen::VectorXd& q,
    const magicreach::MountConfig& mount,
    const std::string& world_frame,
    const rclcpp::Time& stamp);

visualization_msgs::msg::InteractiveMarker buildObstacleInteractiveMarker(
    const magicreach::ObstacleBox& obs,
    const std::string& frame_id);

visualization_msgs::msg::InteractiveMarker buildWorkpieceInteractiveMarker(
    const std::string& label,
    const magicreach::Vec3& position,
    const magicreach::Vec3& rpy,
    const std::string& frame_id);

visualization_msgs::msg::MarkerArray buildWorkpieceHeatmapMarkers(
    const magicreach::WorkpieceReachResult& wp,
    const std::string& frame_id,
    const rclcpp::Time& stamp);

visualization_msgs::msg::MarkerArray buildBasePlacementMarkers(
    const magicreach::BasePlacementResult& bp,
    const std::string& frame_id,
    const rclcpp::Time& stamp);

}  // namespace magicreach_ros
