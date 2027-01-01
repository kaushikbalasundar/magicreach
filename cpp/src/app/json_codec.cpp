#include "magicreach/app/json_codec.hpp"

namespace magicreach {

namespace {

nlohmann::json vec3Json(const Vec3& v) {
  return nlohmann::json::array({v.x(), v.y(), v.z()});
}

Vec3 vec3FromJson(const nlohmann::json& j, const Vec3& fallback) {
  if (!j.is_array() || j.size() != 3) return fallback;
  return Vec3(j[0].get<double>(), j[1].get<double>(), j[2].get<double>());
}

}  // namespace

nlohmann::json toJson(const RobotMetadata& r) {
  return {
      {"id", r.id},
      {"name", r.name},
      {"manufacturer", r.manufacturer},
      {"category", r.category},
      {"dof", r.dof},
      {"maxReachM", r.max_reach_m},
      {"characteristicLengthM", r.characteristic_length_m},
      {"payloadKg", r.payload_kg},
      {"weightKg", r.weight_kg},
      {"repeatabilityMm", r.repeatability_mm},
      {"baseLink", r.base_link},
      {"tipLink", r.tip_link},
  };
}

nlohmann::json toJson(const MountConfig& m) {
  return {
      {"type", m.type},
      {"label", m.label},
      {"basePosition", vec3Json(m.base_position)},
      {"baseRpy", vec3Json(m.base_rpy)},
      {"tcpOffset", vec3Json(m.tcp_offset)},
      {"tcpRpy", vec3Json(m.tcp_rpy)},
  };
}

nlohmann::json toJson(const TaskConstraints& t) {
  return {
      {"approachMode", toString(t.approach.mode)},
      {"approachAxis", vec3Json(t.approach.axis)},
      {"maxTiltDeg", t.approach.max_tilt_deg},
      {"payloadKg", t.payload_kg},
      {"minClearanceM", t.min_clearance_m},
      {"requiredToolZSpinDeg", t.required_tool_z_spin_deg},
      {"enforceSingleBranch", t.enforce_single_branch},
      {"maxLinearSpeedMs", t.max_linear_speed_ms},
      {"maxAngularSpeedDegS", t.max_angular_speed_deg_s},
      {"minReachabilityPct", t.min_reachability_pct},
      {"bubbleShape", toString(t.bubble_shape)},
      {"targetZone", {
          {"shape", t.target_zone.shape},
          {"center", vec3Json(t.target_zone.center)},
          {"size", vec3Json(t.target_zone.size)},
          {"rpy", vec3Json(t.target_zone.rpy)},
      }},
  };
}

nlohmann::json toJson(const SolvedBubble& b) {
  return {
      {"shape", toString(b.shape)},
      {"label", b.label},
      {"center", vec3Json(b.center)},
      {"volumeLiters", b.volume_liters},
      {"achievedReachabilityPct", b.achieved_reachability_pct},
      {"sampleCount", b.sample_count},
      {"dimensionsLabel", b.dimensions_label},
      {"radius", b.radius},
      {"height", b.height},
      {"radii", vec3Json(b.radii)},
      {"size", vec3Json(b.size)},
      {"axes", nlohmann::json::array({vec3Json(b.axes[0]), vec3Json(b.axes[1]), vec3Json(b.axes[2])})},
  };
}

nlohmann::json toJson(const IkSolution& sol) {
  std::vector<double> q(sol.joint_angles.data(), sol.joint_angles.data() + sol.joint_angles.size());
  std::vector<double> tau(sol.torques_nm.data(), sol.torques_nm.data() + sol.torques_nm.size());
  return {
      {"reachable", sol.success},
      {"positionErrorM", sol.position_error_m},
      {"orientationErrorDeg", sol.orientation_error_deg},
      {"collisionFree", sol.collision.collision_free},
      {"collidingObstacle", sol.collision.colliding_object},
      {"minClearanceM", sol.collision.min_clearance_m},
      {"yoshikawaManipulability", sol.ellipsoid.yoshikawa},
      {"isotropy", sol.ellipsoid.isotropy},
      {"maxTorqueUtilizationPct", sol.max_torque_ratio * 100.0},
      {"maxLinearSpeedMs", sol.velocity.max_linear_speed_ms},
      {"maxAngularSpeedDegS", sol.velocity.max_angular_speed_deg_s},
      {"achievableToolZSpinDeg", sol.achievable_spin_deg},
      {"jointAnglesRad", q},
      {"torquesNm", tau},
      {"tcpPosition", vec3Json(sol.fk.tcp_position)},
      {"toolAxis", vec3Json(sol.fk.tool_axis)},
  };
}

nlohmann::json toJson(const WorkspaceAnalysisResult& res) {
  const auto& m = res.metrics;
  nlohmann::json shapes_obj = nlohmann::json::object();
  for (const auto& b : res.solved_volume.shapes) {
    shapes_obj[toString(b.shape)] = toJson(b);
  }
  nlohmann::json curve_arr = nlohmann::json::array();
  for (const auto& [thr, vol] : res.solved_volume.volume_curve) {
    curve_arr.push_back({{"thresholdPct", thr}, {"volumeLiters", vol}});
  }
  return {
      {"robotId", res.robot_id},
      {"robotName", res.robot_name},
      {"computeTimeMs", res.compute_time_ms},
      {"mount", toJson(res.mount)},
      {"task", toJson(res.task)},
      {"sampleCount", res.samples.size()},
      {"solvedVolume", {
          {"thresholdPct", res.solved_volume.threshold_pct},
          {"activeShape", toString(res.solved_volume.active_shape)},
          {"active", toJson(res.solved_volume.active)},
          {"shapes", shapes_obj},
          {"volumeCurve", curve_arr},
          {"continuousVolumeTours", res.solved_volume.volume_tours.size()},
      }},
      {"brief", {
          {"decision", res.brief.decision},
          {"headline", res.brief.headline},
          {"diagnosis", res.brief.diagnosis},
          {"topAction", res.brief.top_action},
          {"plainText", res.brief.plain_text},
      }},
      {"metrics", {
          {"verdict", m.verdict},
          {"totalReachableVolumeLiters", m.total_reachable_volume_liters},
          {"usefulVolumeLiters", m.useful_volume_liters},
          {"solvedActiveVolumeLiters", res.solved_volume.active.volume_liters},
          {"targetCoveragePct", m.target_coverage_pct},
          {"targetReachOnlyPct", m.target_reach_only_pct},
          {"meanManipulabilityNorm", m.mean_manipulability_norm},
          {"meanIsotropy", m.mean_isotropy},
          {"maxTorqueUtilizationPct", m.max_torque_utilization_pct},
          {"collisionFreePct", m.collision_free_pct},
          {"velocityFeasiblePct", m.velocity_feasible_pct},
          {"meanMaxLinearSpeedMs", m.mean_max_linear_speed_ms},
          {"meanMaxAngularSpeedDegS", m.mean_max_angular_speed_deg_s},
          {"singleBranchContinuous", m.single_branch_continuous},
          {"blockedByVelocityCount", m.blocked_by_velocity_count},
          {"blockedByBranchFlipCount", m.blocked_by_branch_flip_count},
          {"meanClearanceM", m.mean_clearance_m},
          {"minClearanceM", m.min_clearance_m},
          {"meanScaledManipulability", m.mean_scaled_manipulability},
          {"meanReachScore", m.mean_reach_score},
          {"bottlenecks", m.bottlenecks},
      }},
  };
}

nlohmann::json toJson(const ConfigCandidate& c) {
  return {
      {"id", c.id},
      {"title", c.title},
      {"robotId", c.robot_id},
      {"robotName", c.robot_name},
      {"targetCoveragePct", c.target_coverage_pct},
      {"deltaCoveragePct", c.delta_coverage_pct},
      {"score", c.score},
      {"verdict", c.verdict},
      {"mount", toJson(c.mount)},
  };
}

nlohmann::json toJson(const WorkpieceReachResult& wp) {
  return {
      {"name", wp.transformed_mesh.name},
      {"vertexCount", wp.transformed_mesh.vertices.size()},
      {"triangleCount", wp.transformed_mesh.triangles.size()},
      {"targetCount", wp.target_count},
      {"reachableCount", wp.reachable_count},
      {"feasibleCount", wp.feasible_count},
      {"coveragePct", wp.coverage_pct},
      {"meanReachScore", wp.mean_reach_score},
      {"meanClearanceM", wp.mean_clearance_m},
      {"computeTimeMs", wp.compute_time_ms},
      {"note", wp.note},
  };
}

nlohmann::json toJson(const BasePlacementResult& bp) {
  return {
      {"bestPosition", vec3Json(bp.best_position)},
      {"bestYawRad", bp.best_yaw_rad},
      {"bestCoveragePct", bp.best_coverage_pct},
      {"bestScore", bp.best_score},
      {"currentCoveragePct", bp.current_coverage_pct},
      {"gainPct", bp.gain_pct},
      {"cellSizeM", bp.cell_size_m},
      {"validCells", bp.valid_cells},
      {"totalCells", bp.total_cells},
      {"computeTimeMs", bp.compute_time_ms},
  };
}

MountConfig mountFromJson(const nlohmann::json& j) {
  MountConfig m;
  m.type = j.value("type", "tabletop");
  m.label = j.value("label", "Tabletop");
  m.base_position = vec3FromJson(j.value("basePosition", nlohmann::json{}), m.base_position);
  m.base_rpy = vec3FromJson(j.value("baseRpy", nlohmann::json{}), m.base_rpy);
  m.tcp_offset = vec3FromJson(j.value("tcpOffset", nlohmann::json{}), m.tcp_offset);
  m.tcp_rpy = vec3FromJson(j.value("tcpRpy", nlohmann::json{}), m.tcp_rpy);
  return m;
}

TaskConstraints taskFromJson(const nlohmann::json& j) {
  TaskConstraints t;
  t.approach.mode = approachModeFromString(j.value("approachMode", "any"));
  t.approach.axis = vec3FromJson(j.value("approachAxis", nlohmann::json{}), t.approach.axis);
  t.approach.max_tilt_deg = j.value("maxTiltDeg", 35.0);
  t.payload_kg = j.value("payloadKg", 1.5);
  t.min_clearance_m = j.value("minClearanceM", 0.0);
  t.required_tool_z_spin_deg = j.value("requiredToolZSpinDeg", 0.0);
  t.enforce_single_branch = j.value("enforceSingleBranch", false);
  t.max_linear_speed_ms = j.value("maxLinearSpeedMs", 0.0);
  t.max_angular_speed_deg_s = j.value("maxAngularSpeedDegS", 0.0);
  t.min_reachability_pct = j.value("minReachabilityPct", 80.0);
  t.bubble_shape = bubbleShapeFromString(j.value("bubbleShape", "organic"));
  return t;
}

}  // namespace magicreach
