import type { Node } from "zenoh-ros-web/ros";

/**
 * Exact ROS 2 IDL definitions matching magicreach_interfaces/msg/* and srv/*.
 * Registered at runtime with zenoh-ros-web so CDR serialization and RIHS01 type hashes
 * match our native C++20 ROS 2 Lyrical node (magicreach_ros) bit-for-bit.
 */
export const MAGICREACH_ROS_DEFINITIONS: Record<string, string> = {
  "magicreach_interfaces/msg/RobotInfo": `
string id
string name
string manufacturer
string category
int32 dof
float64 max_reach_m
float64 payload_kg
float64 weight_kg
float64 repeatability_mm
string description
string accent_color
string base_link
string tip_link
string[] joint_names
float64[] joint_lower_rad
float64[] joint_upper_rad
float64[] joint_velocity_rad_s
float64[] joint_effort_nm
float64[] home_angles_rad
`,
  "magicreach_interfaces/msg/MountConfig": `
string mount_type
string label
float64[3] base_position
float64[3] base_rpy
float64[3] tcp_offset
float64[3] tcp_rpy
`,
  "magicreach_interfaces/msg/ObstacleBox": `
string id
string label
string kind
float64[3] center
float64[3] size
`,
  "magicreach_interfaces/msg/TaskConstraints": `
string approach_mode
float64[3] approach_axis
float64 max_tilt_deg
float64 required_tool_z_spin_deg
float64 payload_kg
float64 min_manipulability
float64 min_joint_margin
float64 torque_safety_factor
float64 min_reachability_pct
string bubble_shape
bool enforce_single_branch
float64 max_linear_speed_ms
float64 max_angular_speed_deg_s
float64[3] target_center
float64[3] target_size
float64[3] target_rpy
string target_shape
magicreach_interfaces/ObstacleBox[] obstacles
float64 min_clearance_m
`,
  "magicreach_interfaces/msg/JointUtilization": `
string name
float64 lower_deg
float64 upper_deg
float64 used_min_deg
float64 used_max_deg
float64 utilization_pct
float64 peak_torque_nm
float64 effort_limit_nm
float64 torque_pct
`,
  "magicreach_interfaces/msg/SolvedBubble": `
string shape
string label
float64[3] center
float64 volume_liters
float64 achieved_reachability_pct
int32 sample_count
string dimensions_label
float64 radius
float64 height
float64[3] radii
float64[3] size
`,
  "magicreach_interfaces/msg/WorkspaceMetrics": `
string verdict
float64 total_reachable_volume_liters
float64 useful_volume_liters
float64 useful_fraction_pct
float64 target_coverage_pct
float64 target_reach_only_pct
float64 mean_manipulability
float64 mean_manipulability_norm
float64 mean_isotropy
float64 max_reach_radius_m
float64 torque_feasible_pct
float64 max_torque_utilization_pct
float64 collision_free_pct
float64 approach_pass_pct
float64 roll_pass_pct
float64 mean_achievable_roll_deg
float64 max_achievable_roll_deg
float64 velocity_feasible_pct
float64 mean_max_linear_speed_ms
float64 mean_max_angular_speed_deg_s
bool single_branch_continuous
int32 blocked_by_velocity_count
int32 blocked_by_branch_flip_count
int32 compute_time_ms
string[] bottlenecks
magicreach_interfaces/JointUtilization[] joint_utilization
float64 mean_clearance_m
float64 min_clearance_m
float64 mean_scaled_manipulability
float64 mean_reach_score
`,
  "magicreach_interfaces/msg/ConfigCandidate": `
string id
string title
string subtitle
string rationale
string robot_id
string robot_name
string category
magicreach_interfaces/MountConfig mount
float64 score
float64 target_coverage_pct
float64 delta_coverage_pct
float64 mean_manipulability_norm
float64 mean_isotropy
float64 max_torque_utilization_pct
float64 useful_volume_liters
bool is_current_arm
string verdict
`,
  "magicreach_interfaces/msg/VolumeTourInfo": `
int32 volume_id
string label
int32 total_samples
int32 tour_points
float64 estimated_volume_liters
float64[3] centroid
`,
  "magicreach_interfaces/msg/SolveProgress": `
std_msgs/Header header
bool active
bool done
float32 progress_pct
string phase
int32 samples_done
int32 samples_total
float32 elapsed_ms
float32 feasible_volume_liters
`,
  "magicreach_interfaces/msg/ReplayStatus": `
std_msgs/Header header
bool playing
int32 active_volume_index
int32 total_volumes
string volume_label
int32 current_point
int32 total_points
`,
  "magicreach_interfaces/msg/WorkspaceState": `
std_msgs/Header header
magicreach_interfaces/RobotInfo active_robot
magicreach_interfaces/MountConfig mount
magicreach_interfaces/TaskConstraints task
magicreach_interfaces/WorkspaceMetrics metrics
magicreach_interfaces/SolvedBubble active_bubble
magicreach_interfaces/SolvedBubble[] shape_bubbles
float64[] curve_thresholds
float64[] curve_volumes_liters
magicreach_interfaces/VolumeTourInfo[] volume_tours
bool workspace_solved
bool live_collision_free
string live_colliding_object
string brief_decision
string brief_headline
string brief_diagnosis
string brief_top_action
`,
  "magicreach_interfaces/srv/ListRobots": `
---
magicreach_interfaces/RobotInfo[] robots
`,
  "magicreach_interfaces/srv/SelectRobot": `
string robot_id
string urdf_xml
string custom_name
---
bool ok
string message
magicreach_interfaces/RobotInfo robot
`,
  "magicreach_interfaces/srv/AnalyzeWorkspace": `
magicreach_interfaces/MountConfig mount
magicreach_interfaces/TaskConstraints task
int32 sample_count
bool preview_only
---
bool ok
string message
magicreach_interfaces/WorkspaceState state
`,
  "magicreach_interfaces/srv/SolveIK": `
geometry_msgs/Point target
bool use_current_seed
bool apply_to_robot
---
bool success
bool collision_free
string colliding_object
float64 position_error_m
float64 orientation_error_deg
float64 manipulability
float64 isotropy
float64 max_torque_ratio
float64 max_linear_speed_ms
float64 max_angular_speed_deg_s
float64 achievable_spin_deg
float64[] joint_positions
float64[] joint_torques_nm
`,
  "magicreach_interfaces/srv/OptimizeConfig": `
bool include_other_arms
---
magicreach_interfaces/ConfigCandidate[] candidates
`,
  "magicreach_interfaces/srv/SetJointState": `
float64[] positions
bool reset_home
---
bool collision_free
string colliding_object
`,
  "magicreach_interfaces/srv/ControlReplay": `
bool start
int32 volume_index
float32 speed
---
bool playing
int32 volume_count
string message
`,
  "magicreach_interfaces/srv/SetSlice": `
string axis
float64 position
---
bool ok
`,
  "magicreach_interfaces/srv/AnalyzeWorkpiece": `
string preset_id
string custom_mesh_bytes
string filename
float64[3] position
float64[3] rpy
float64 scale
int32 target_count
bool clear
---
bool success
string message
string name
int32 vertex_count
int32 triangle_count
int32 target_count
int32 reachable_count
int32 feasible_count
float64 coverage_pct
float64 mean_reach_score
float64 mean_clearance_m
int32 compute_time_ms
string note
`,
  "magicreach_interfaces/srv/ComputeBasePlacement": `
float64 grid_extent_m
float64 cell_size_m
bool use_active_workpiece
bool clear
---
bool success
string message
float64[3] best_position
float64 best_yaw_rad
float64 best_coverage_pct
float64 best_score
float64 current_coverage_pct
float64 gain_pct
float64 cell_size_m
int32 valid_cells
int32 total_cells
int32 compute_time_ms
`,
  "magicreach_interfaces/srv/ExportMap": `
string format
---
bool success
string message
string filename
string mime_type
string content
`,
};

export function registerMagicReachInterfaces(node: Node): void {
  node.context.registerDefinitions(MAGICREACH_ROS_DEFINITIONS);
}
