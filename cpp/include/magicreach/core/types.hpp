#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace magicreach {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg2Rad = kPi / 180.0;
constexpr double kRad2Deg = 180.0 / kPi;

using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;
using Isometry3 = Eigen::Isometry3d;

enum class JointType { Revolute, Continuous, Prismatic, Fixed };

enum class ApproachMode {
  Any,
  TopDown,
  BottomUp,
  HorizontalX,
  HorizontalNegX,
  HorizontalY,
  HorizontalNegY,
  Custom
};

enum class BubbleShape { Organic, Sphere, Ellipsoid, Cylinder, Cuboid };

enum class IkSolveStrategy { Speed, Distance, Manipulability };

struct JointSpec {
  std::string name;
  JointType type{JointType::Revolute};
  double lower{-kPi};
  double upper{kPi};
  double effort{50.0};
  double velocity{2.0};
};

struct RobotMetadata {
  std::string id;
  std::string name;
  std::string manufacturer;
  std::string category{"industrial"};
  int dof{6};
  double max_reach_m{0.8};
  double characteristic_length_m{0.8};
  double payload_kg{5.0};
  double weight_kg{20.0};
  double repeatability_mm{0.1};
  std::string description;
  std::vector<std::string> tags;
  std::string accent_color{"#38bdf8"};
  std::string base_link{"base_link"};
  std::string tip_link{"tool0"};
  std::vector<double> home_angles_rad;
  std::string urdf_xml;
};

struct MountConfig {
  std::string type{"tabletop"};
  std::string label{"Tabletop"};
  Vec3 base_position{0.0, 0.0, 0.0};
  Vec3 base_rpy{0.0, 0.0, 0.0};
  Vec3 tcp_offset{0.0, 0.0, 0.08};
  Vec3 tcp_rpy{0.0, 0.0, 0.0};

  [[nodiscard]] Isometry3 worldToBase() const;
  [[nodiscard]] Isometry3 tipToTcp() const;
};

struct ApproachConstraint {
  ApproachMode mode{ApproachMode::Any};
  Vec3 axis{0.0, 0.0, -1.0};
  double max_tilt_deg{35.0};

  [[nodiscard]] std::optional<Vec3> targetAxis() const;
  [[nodiscard]] double errorDeg(const Vec3& tool_axis) const;
};

struct ObstacleBox {
  std::string id;
  std::string label;
  std::string kind{"fixture"};  // table | wall | ceiling | fixture | keepout
  Vec3 center{0.0, 0.0, 0.0};
  Vec3 size{0.2, 0.2, 0.2};
};

struct TargetZone {
  std::string label{"Worktray"};
  std::string shape{"box"};  // box | surface | cylinder
  Vec3 center{0.46, 0.0, 0.22};
  Vec3 size{0.42, 0.34, 0.16};
  Vec3 rpy{0.0, 0.0, 0.0};  // [roll, pitch, yaw] in radians
};

struct TaskConstraints {
  std::string id{"default"};
  std::string summary;
  TargetZone target_zone;
  ApproachConstraint approach;
  std::vector<ObstacleBox> obstacles;
  double payload_kg{1.5};
  double min_manipulability{0.12};
  double min_joint_margin{0.03};
  double min_clearance_m{0.0};
  double torque_safety_factor{1.15};
  double required_tool_z_spin_deg{0.0};
  double min_reachability_pct{80.0};
  BubbleShape bubble_shape{BubbleShape::Organic};
  bool enforce_single_branch{false};
  double max_linear_speed_ms{0.0};
  double max_angular_speed_deg_s{0.0};
};

struct ForwardKinematicsState {
  Isometry3 tcp_pose{Isometry3::Identity()};
  Vec3 tcp_position{Vec3::Zero()};
  Vec3 tool_axis{0.0, 0.0, 1.0};
  std::vector<Vec3> chain_positions;
  Eigen::Matrix<double, 6, Eigen::Dynamic> jacobian_world;
};

struct ManipulabilityEllipsoid {
  std::array<Vec3, 3> axes{Vec3::UnitX(), Vec3::UnitY(), Vec3::UnitZ()};
  Vec3 radii{Vec3::Zero()};
  double yoshikawa{0.0};
  double isotropy{0.0};
};

struct CollisionResult {
  bool collision_free{true};
  std::string colliding_object;
  double min_clearance_m{1.0};
};

struct VelocityCapabilities {
  double max_linear_speed_ms{0.0};
  double max_angular_speed_deg_s{0.0};
  double max_axial_spin_deg_s{0.0};
  double linear_ratio{0.0};
  double angular_ratio{0.0};
  bool feasible{true};
};

struct AxialSpinResult {
  double pos_spin_deg{0.0};
  double neg_spin_deg{0.0};
  double total_span_deg{0.0};
  double achievable_spin_deg{0.0};
};

struct IkRequest {
  Vec3 target_position{Vec3::Zero()};
  std::optional<Mat3> target_orientation;
  std::optional<ApproachConstraint> approach;
  MountConfig mount;
  std::optional<Eigen::VectorXd> seed;
  std::vector<ObstacleBox> obstacles;
  double payload_kg{0.0};
  double min_clearance_m{0.0};
  double position_tolerance_m{0.012};
  double orientation_tolerance_rad{0.15};
  double timeout_sec{0.005};
  bool multi_start{true};
  IkSolveStrategy strategy{IkSolveStrategy::Speed};
};

struct IkSolution {
  bool success{false};
  Eigen::VectorXd joint_angles;
  double position_error_m{1e9};
  double orientation_error_deg{180.0};
  ForwardKinematicsState fk;
  ManipulabilityEllipsoid ellipsoid;
  Eigen::VectorXd torques_nm;
  double max_torque_ratio{0.0};
  CollisionResult collision;
  VelocityCapabilities velocity;
  double achievable_spin_deg{0.0};
};

struct WorkspaceSample {
  Vec3 position{Vec3::Zero()};
  Vec3 tool_axis{0.0, 0.0, 1.0};
  Eigen::VectorXd joint_angles;
  double manipulability{0.0};
  double manipulability_norm{0.0};
  double isotropy{0.0};
  double torque_ratio{0.0};
  double joint_margin{0.0};
  double achievable_spin_deg{0.0};
  double max_linear_speed_ms{0.0};
  double max_angular_speed_deg_s{0.0};
  bool in_target_zone{false};
  bool meets_approach{true};
  bool meets_spin{true};
  bool velocity_feasible{true};
  bool collision_free{true};
  bool torque_feasible{true};
  bool dexterous{true};
  bool useful{false};
  double task_reliability{0.0};  // Task-space capability score in [0, 1] for 0-100% iso-surface
  double min_clearance_m{1.0};
  double scaled_manipulability{0.0};
  double joint_penalty{1.0};
  double reach_score{0.0};
};

struct TargetGridPoint {
  Vec3 position{Vec3::Zero()};
  bool reachable{false};
  bool useful{false};
  bool meets_approach{false};
  bool meets_spin{false};
  bool velocity_feasible{false};
  bool collision_free{false};
  bool torque_feasible{false};
  bool dexterous{false};
  double manipulability{0.0};
  double manipulability_norm{0.0};
  double isotropy{0.0};
  double torque_ratio{0.0};
  double achievable_spin_deg{0.0};
  double max_linear_speed_ms{0.0};
  double max_angular_speed_deg_s{0.0};
  Eigen::VectorXd joint_angles;
  std::string failure_reason;
  double min_clearance_m{1.0};
  double scaled_manipulability{0.0};
  double joint_penalty{1.0};
  double reach_score{0.0};
};

struct JointUtilizationStat {
  std::string name;
  double lower_deg{0.0};
  double upper_deg{0.0};
  double used_min_deg{0.0};
  double used_max_deg{0.0};
  double utilization_pct{0.0};
  double peak_torque_nm{0.0};
  double effort_limit_nm{0.0};
  double torque_pct{0.0};
};

struct TriangleMesh {
  std::vector<Vec3> vertices;
  std::vector<std::array<uint32_t, 3>> triangles;
  double volume_liters{0.0};
};

struct SolvedBubble {
  BubbleShape shape{BubbleShape::Organic};
  std::string label;
  Vec3 center{Vec3::Zero()};
  double volume_liters{0.0};
  double achieved_reachability_pct{0.0};
  int sample_count{0};
  std::string dimensions_label;
  double radius{0.0};
  double height{0.0};
  Vec3 radii{Vec3::Zero()};
  std::array<Vec3, 3> axes{Vec3::UnitX(), Vec3::UnitY(), Vec3::UnitZ()};
  Vec3 size{Vec3::Zero()};
};

struct ContinuousVolumeTour {
  int volume_id{1};
  std::string label;
  int total_samples{0};
  double estimated_volume_liters{0.0};
  Vec3 centroid{Vec3::Zero()};
  std::vector<Vec3> positions;
  std::vector<Eigen::VectorXd> joint_angles;
};

struct SolvedWorkspaceVolume {
  double threshold_pct{80.0};
  BubbleShape active_shape{BubbleShape::Organic};
  SolvedBubble active;
  std::vector<SolvedBubble> shapes;  // 5 shapes in BubbleShape order
  std::vector<std::pair<double, double>> volume_curve;
  std::optional<Vec3> recommended_pose_target;
  TriangleMesh iso_surface;
  TriangleMesh reach_envelope;  // Continuous outer kinematic maximum-reach surface (0% shell)
  std::vector<ContinuousVolumeTour> volume_tours;
};

struct WorkspaceMetrics {
  std::string verdict{"infeasible"};
  double total_reachable_volume_liters{0.0};
  double useful_volume_liters{0.0};
  double useful_fraction_pct{0.0};
  double target_coverage_pct{0.0};
  double target_reach_only_pct{0.0};
  double mean_manipulability{0.0};
  double mean_manipulability_norm{0.0};
  double mean_isotropy{0.0};
  double max_reach_radius_m{0.0};
  double torque_feasible_pct{100.0};
  double max_torque_utilization_pct{0.0};
  double collision_free_pct{100.0};
  double approach_pass_pct{100.0};
  double roll_pass_pct{100.0};
  double mean_achievable_roll_deg{0.0};
  double max_achievable_roll_deg{0.0};
  double velocity_feasible_pct{100.0};
  double mean_max_linear_speed_ms{0.0};
  double mean_max_angular_speed_deg_s{0.0};
  bool single_branch_continuous{false};
  int blocked_by_velocity_count{0};
  int blocked_by_branch_flip_count{0};
  double mean_clearance_m{1.0};
  double min_clearance_m{1.0};
  double mean_scaled_manipulability{0.0};
  double mean_reach_score{0.0};
  std::vector<JointUtilizationStat> joint_utilization;
  std::vector<std::string> bottlenecks;
};

struct DecisionBrief {
  std::string decision{"NO-GO"};  // GO | CONDITIONAL | NO-GO
  std::string headline;
  std::string diagnosis;
  std::string top_action;
  double potential_gain_pct{0.0};
  std::string plain_text;
};

struct WorkspaceAnalysisResult {
  std::string robot_id;
  std::string robot_name;
  MountConfig mount;
  TaskConstraints task;
  std::vector<WorkspaceSample> samples;
  std::vector<TargetGridPoint> target_grid;
  WorkspaceMetrics metrics;
  SolvedWorkspaceVolume solved_volume;
  DecisionBrief brief;
  double max_raw_manipulability{1e-6};
  int compute_time_ms{0};
};

struct ConfigCandidate {
  std::string id;
  std::string title;
  std::string subtitle;
  std::string rationale;
  std::string robot_id;
  std::string robot_name;
  std::string category;
  MountConfig mount;
  double score{0.0};
  double target_coverage_pct{0.0};
  double delta_coverage_pct{0.0};
  double mean_manipulability_norm{0.0};
  double mean_isotropy{0.0};
  double max_torque_utilization_pct{0.0};
  double useful_volume_liters{0.0};
  bool is_current_arm{true};
  std::string verdict{"infeasible"};
};

// String conversion helpers
[[nodiscard]] std::string toString(ApproachMode mode);
[[nodiscard]] ApproachMode approachModeFromString(const std::string& s);
[[nodiscard]] std::string toString(BubbleShape shape);
[[nodiscard]] BubbleShape bubbleShapeFromString(const std::string& s);

}  // namespace magicreach
