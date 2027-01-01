#include "magicreach_ros/ros_conversions.hpp"

#include <algorithm>

namespace magicreach_ros {

namespace {

std::array<double, 3> toArr(const magicreach::Vec3& v) {
  return {v.x(), v.y(), v.z()};
}

magicreach::Vec3 fromArr(const std::array<double, 3>& a) {
  return magicreach::Vec3(a[0], a[1], a[2]);
}

}  // namespace

magicreach_interfaces::msg::RobotInfo toMsg(
    const magicreach::RobotMetadata& meta,
    const magicreach::IKinematicsModel* model) {
  magicreach_interfaces::msg::RobotInfo msg;
  msg.id = meta.id;
  msg.name = meta.name;
  msg.manufacturer = meta.manufacturer;
  msg.category = meta.category;
  msg.dof = meta.dof;
  msg.max_reach_m = meta.max_reach_m;
  msg.payload_kg = meta.payload_kg;
  msg.weight_kg = meta.weight_kg;
  msg.repeatability_mm = meta.repeatability_mm;
  msg.description = meta.description;
  msg.accent_color = meta.accent_color;
  msg.base_link = meta.base_link;
  msg.tip_link = meta.tip_link;
  msg.home_angles_rad = meta.home_angles_rad;

  if (model != nullptr) {
    for (const auto& j : model->joints()) {
      msg.joint_names.push_back(j.name);
      msg.joint_lower_rad.push_back(j.lower);
      msg.joint_upper_rad.push_back(j.upper);
      msg.joint_velocity_rad_s.push_back(j.velocity);
      msg.joint_effort_nm.push_back(j.effort);
    }
  }
  return msg;
}

magicreach_interfaces::msg::MountConfig toMsg(const magicreach::MountConfig& m) {
  magicreach_interfaces::msg::MountConfig msg;
  msg.mount_type = m.type;
  msg.label = m.label;
  msg.base_position = toArr(m.base_position);
  msg.base_rpy = toArr(m.base_rpy);
  msg.tcp_offset = toArr(m.tcp_offset);
  msg.tcp_rpy = toArr(m.tcp_rpy);
  return msg;
}

magicreach_interfaces::msg::TaskConstraints toMsg(const magicreach::TaskConstraints& t) {
  magicreach_interfaces::msg::TaskConstraints msg;
  msg.approach_mode = magicreach::toString(t.approach.mode);
  msg.approach_axis = toArr(t.approach.axis);
  msg.max_tilt_deg = t.approach.max_tilt_deg;
  msg.required_tool_z_spin_deg = t.required_tool_z_spin_deg;
  msg.payload_kg = t.payload_kg;
  msg.min_manipulability = t.min_manipulability;
  msg.min_joint_margin = t.min_joint_margin;
  msg.torque_safety_factor = t.torque_safety_factor;
  msg.min_clearance_m = t.min_clearance_m;
  msg.min_reachability_pct = t.min_reachability_pct;
  msg.bubble_shape = magicreach::toString(t.bubble_shape);
  msg.enforce_single_branch = t.enforce_single_branch;
  msg.max_linear_speed_ms = t.max_linear_speed_ms;
  msg.max_angular_speed_deg_s = t.max_angular_speed_deg_s;
  msg.target_center = toArr(t.target_zone.center);
  msg.target_size = toArr(t.target_zone.size);
  msg.target_rpy = toArr(t.target_zone.rpy);
  msg.target_shape = t.target_zone.shape;
  for (const auto& o : t.obstacles) {
    magicreach_interfaces::msg::ObstacleBox ob;
    ob.id = o.id;
    ob.label = o.label;
    ob.kind = o.kind;
    ob.center = toArr(o.center);
    ob.size = toArr(o.size);
    msg.obstacles.push_back(std::move(ob));
  }
  return msg;
}

magicreach_interfaces::msg::SolvedBubble toMsg(const magicreach::SolvedBubble& b) {
  magicreach_interfaces::msg::SolvedBubble msg;
  msg.shape = magicreach::toString(b.shape);
  msg.label = b.label;
  msg.center = toArr(b.center);
  msg.volume_liters = b.volume_liters;
  msg.achieved_reachability_pct = b.achieved_reachability_pct;
  msg.sample_count = b.sample_count;
  msg.dimensions_label = b.dimensions_label;
  msg.radius = b.radius;
  msg.height = b.height;
  msg.radii = toArr(b.radii);
  msg.size = toArr(b.size);
  return msg;
}

magicreach_interfaces::msg::WorkspaceMetrics toMsg(
    const magicreach::WorkspaceMetrics& m, int compute_time_ms) {
  magicreach_interfaces::msg::WorkspaceMetrics msg;
  msg.verdict = m.verdict;
  msg.total_reachable_volume_liters = m.total_reachable_volume_liters;
  msg.useful_volume_liters = m.useful_volume_liters;
  msg.useful_fraction_pct = m.useful_fraction_pct;
  msg.target_coverage_pct = m.target_coverage_pct;
  msg.target_reach_only_pct = m.target_reach_only_pct;
  msg.mean_manipulability = m.mean_manipulability;
  msg.mean_manipulability_norm = m.mean_manipulability_norm;
  msg.mean_isotropy = m.mean_isotropy;
  msg.max_reach_radius_m = m.max_reach_radius_m;
  msg.torque_feasible_pct = m.torque_feasible_pct;
  msg.max_torque_utilization_pct = m.max_torque_utilization_pct;
  msg.collision_free_pct = m.collision_free_pct;
  msg.approach_pass_pct = m.approach_pass_pct;
  msg.roll_pass_pct = m.roll_pass_pct;
  msg.mean_achievable_roll_deg = m.mean_achievable_roll_deg;
  msg.max_achievable_roll_deg = m.max_achievable_roll_deg;
  msg.velocity_feasible_pct = m.velocity_feasible_pct;
  msg.mean_max_linear_speed_ms = m.mean_max_linear_speed_ms;
  msg.mean_max_angular_speed_deg_s = m.mean_max_angular_speed_deg_s;
  msg.single_branch_continuous = m.single_branch_continuous;
  msg.blocked_by_velocity_count = m.blocked_by_velocity_count;
  msg.blocked_by_branch_flip_count = m.blocked_by_branch_flip_count;
  msg.mean_clearance_m = m.mean_clearance_m;
  msg.min_clearance_m = m.min_clearance_m;
  msg.mean_scaled_manipulability = m.mean_scaled_manipulability;
  msg.mean_reach_score = m.mean_reach_score;
  msg.compute_time_ms = compute_time_ms;
  msg.bottlenecks = m.bottlenecks;
  for (const auto& ju : m.joint_utilization) {
    magicreach_interfaces::msg::JointUtilization jmsg;
    jmsg.name = ju.name;
    jmsg.lower_deg = ju.lower_deg;
    jmsg.upper_deg = ju.upper_deg;
    jmsg.used_min_deg = ju.used_min_deg;
    jmsg.used_max_deg = ju.used_max_deg;
    jmsg.utilization_pct = ju.utilization_pct;
    jmsg.peak_torque_nm = ju.peak_torque_nm;
    jmsg.effort_limit_nm = ju.effort_limit_nm;
    jmsg.torque_pct = ju.torque_pct;
    msg.joint_utilization.push_back(std::move(jmsg));
  }
  return msg;
}

magicreach_interfaces::msg::ConfigCandidate toMsg(const magicreach::ConfigCandidate& c) {
  magicreach_interfaces::msg::ConfigCandidate msg;
  msg.id = c.id;
  msg.title = c.title;
  msg.subtitle = c.subtitle;
  msg.rationale = c.rationale;
  msg.robot_id = c.robot_id;
  msg.robot_name = c.robot_name;
  msg.category = c.category;
  msg.mount = toMsg(c.mount);
  msg.score = c.score;
  msg.target_coverage_pct = c.target_coverage_pct;
  msg.delta_coverage_pct = c.delta_coverage_pct;
  msg.mean_manipulability_norm = c.mean_manipulability_norm;
  msg.mean_isotropy = c.mean_isotropy;
  msg.max_torque_utilization_pct = c.max_torque_utilization_pct;
  msg.useful_volume_liters = c.useful_volume_liters;
  msg.is_current_arm = c.is_current_arm;
  msg.verdict = c.verdict;
  return msg;
}

magicreach_interfaces::msg::WorkspaceState toStateMsg(
    const magicreach::WorkspaceAnalysisResult& res,
    const magicreach::RobotMetadata& meta,
    const magicreach::IKinematicsModel* model,
    const magicreach::CollisionResult& live_collision,
    bool workspace_solved,
    const rclcpp::Time& stamp) {
  magicreach_interfaces::msg::WorkspaceState st;
  st.header.stamp = stamp;
  st.header.frame_id = "world";
  st.active_robot = toMsg(meta, model);
  st.mount = toMsg(res.mount);
  st.task = toMsg(res.task);
  st.metrics = toMsg(res.metrics, res.compute_time_ms);
  st.active_bubble = toMsg(res.solved_volume.active);
  for (const auto& b : res.solved_volume.shapes) {
    st.shape_bubbles.push_back(toMsg(b));
  }
  for (const auto& [thr, vol] : res.solved_volume.volume_curve) {
    st.curve_thresholds.push_back(thr);
    st.curve_volumes_liters.push_back(vol);
  }
  for (const auto& t : res.solved_volume.volume_tours) {
    magicreach_interfaces::msg::VolumeTourInfo ti;
    ti.volume_id = t.volume_id;
    ti.label = t.label;
    ti.total_samples = t.total_samples;
    ti.tour_points = static_cast<int32_t>(t.positions.size());
    ti.estimated_volume_liters = t.estimated_volume_liters;
    ti.centroid = toArr(t.centroid);
    st.volume_tours.push_back(std::move(ti));
  }
  st.workspace_solved = workspace_solved;
  st.live_collision_free = live_collision.collision_free;
  st.live_colliding_object = live_collision.colliding_object;
  st.brief_decision = res.brief.decision;
  st.brief_headline = res.brief.headline;
  st.brief_diagnosis = res.brief.diagnosis;
  st.brief_top_action = res.brief.top_action;
  return st;
}

void fillSolveIkResponse(const magicreach::IkSolution& sol,
                         magicreach_interfaces::srv::SolveIK::Response& resp) {
  resp.success = sol.success;
  resp.collision_free = sol.collision.collision_free;
  resp.colliding_object = sol.collision.colliding_object;
  resp.position_error_m = sol.position_error_m;
  resp.orientation_error_deg = sol.orientation_error_deg;
  resp.manipulability = sol.ellipsoid.yoshikawa;
  resp.isotropy = sol.ellipsoid.isotropy;
  resp.max_torque_ratio = sol.max_torque_ratio;
  resp.max_linear_speed_ms = sol.velocity.max_linear_speed_ms;
  resp.max_angular_speed_deg_s = sol.velocity.max_angular_speed_deg_s;
  resp.achievable_spin_deg = sol.achievable_spin_deg;
  resp.joint_positions.assign(sol.joint_angles.data(),
                              sol.joint_angles.data() + sol.joint_angles.size());
  resp.joint_torques_nm.assign(sol.torques_nm.data(),
                               sol.torques_nm.data() + sol.torques_nm.size());
}

magicreach::MountConfig fromMsg(const magicreach_interfaces::msg::MountConfig& m) {
  magicreach::MountConfig out;
  out.type = m.mount_type.empty() ? "tabletop" : m.mount_type;
  out.label = m.label.empty() ? out.type : m.label;
  out.base_position = fromArr(m.base_position);
  out.base_rpy = fromArr(m.base_rpy);
  out.tcp_offset = fromArr(m.tcp_offset);
  out.tcp_rpy = fromArr(m.tcp_rpy);
  return out;
}

magicreach::TaskConstraints fromMsg(const magicreach_interfaces::msg::TaskConstraints& t) {
  magicreach::TaskConstraints out;
  out.approach.mode = magicreach::approachModeFromString(t.approach_mode);
  out.approach.axis = fromArr(t.approach_axis);
  out.approach.max_tilt_deg = t.max_tilt_deg > 0.0 ? t.max_tilt_deg : 35.0;
  out.required_tool_z_spin_deg = std::max(0.0, t.required_tool_z_spin_deg);
  out.payload_kg = std::max(0.0, t.payload_kg);
  out.min_manipulability = t.min_manipulability > 0.0 ? t.min_manipulability : 0.12;
  out.min_joint_margin = t.min_joint_margin >= 0.0 ? t.min_joint_margin : 0.03;
  out.torque_safety_factor = t.torque_safety_factor >= 0.5 ? t.torque_safety_factor : 1.15;
  out.min_clearance_m = std::max(0.0, t.min_clearance_m);
  out.min_reachability_pct = std::clamp(t.min_reachability_pct, 0.0, 100.0);
  out.bubble_shape = magicreach::bubbleShapeFromString(t.bubble_shape);
  out.enforce_single_branch = t.enforce_single_branch;
  out.max_linear_speed_ms = std::max(0.0, t.max_linear_speed_ms);
  out.max_angular_speed_deg_s = std::max(0.0, t.max_angular_speed_deg_s);
  if (t.target_shape == "none") {
    out.target_zone.shape = "none";
  } else if (t.target_size[0] > 0.01 && t.target_size[1] > 0.01) {
    out.target_zone.center = fromArr(t.target_center);
    out.target_zone.size = fromArr(t.target_size);
    if (t.target_shape != "surface" && out.target_zone.size.z() < 0.02) {
      out.target_zone.size.z() = 0.02;
    }
    out.target_zone.rpy = fromArr(t.target_rpy);
    out.target_zone.shape = t.target_shape.empty() ? "box" : t.target_shape;
  }
  for (const auto& ob : t.obstacles) {
    out.obstacles.push_back(magicreach::ObstacleBox{
        ob.id, ob.label, ob.kind, fromArr(ob.center), fromArr(ob.size)});
  }
  return out;
}

}  // namespace magicreach_ros
