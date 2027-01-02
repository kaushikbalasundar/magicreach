#include "magicreach/app/map_exporter.hpp"
#include "magicreach/app/robot_catalog.hpp"
#include "magicreach/app/workspace_service.hpp"
#include "magicreach/backends/coal_collision.hpp"
#include "magicreach/backends/pinocchio_model.hpp"
#include "magicreach/core/volume_solver.hpp"
#include "magicreach_ros/ros_conversions.hpp"
#include "magicreach_ros/visualization_builders.hpp"

#include "magicreach_interfaces/msg/replay_status.hpp"
#include "magicreach_interfaces/msg/solve_progress.hpp"
#include "magicreach_interfaces/srv/analyze_workpiece.hpp"
#include "magicreach_interfaces/srv/analyze_workspace.hpp"
#include "magicreach_interfaces/srv/compute_base_placement.hpp"
#include "magicreach_interfaces/srv/control_replay.hpp"
#include "magicreach_interfaces/srv/export_map.hpp"
#include "magicreach_interfaces/srv/list_robots.hpp"
#include "magicreach_interfaces/srv/optimize_config.hpp"
#include "magicreach_interfaces/srv/select_robot.hpp"
#include "magicreach_interfaces/srv/set_joint_state.hpp"
#include "magicreach_interfaces/srv/set_slice.hpp"
#include "magicreach_interfaces/srv/solve_ik.hpp"

#include <geometry_msgs/msg/point_stamped.hpp>
#include <interactive_markers/interactive_marker_server.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <visualization_msgs/msg/marker_array.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <nlohmann/json.hpp>
#include <sstream>
#include <string>

namespace magicreach_ros {

namespace {

bool mountsEqual(const magicreach::MountConfig& a, const magicreach::MountConfig& b) {
  return (a.base_position - b.base_position).norm() < 1e-5 &&
         (a.base_rpy - b.base_rpy).norm() < 1e-5 &&
         (a.tcp_offset - b.tcp_offset).norm() < 1e-5 &&
         (a.tcp_rpy - b.tcp_rpy).norm() < 1e-5;
}

bool samplingTaskEqual(const magicreach::TaskConstraints& a,
                       const magicreach::TaskConstraints& b) {
  if (a.approach.mode != b.approach.mode) return false;
  if ((a.approach.axis - b.approach.axis).norm() > 1e-4) return false;
  if (std::abs(a.approach.max_tilt_deg - b.approach.max_tilt_deg) > 1e-3) return false;
  if (std::abs(a.required_tool_z_spin_deg - b.required_tool_z_spin_deg) > 1e-3) return false;
  if (std::abs(a.payload_kg - b.payload_kg) > 1e-4) return false;
  if (std::abs(a.min_manipulability - b.min_manipulability) > 1e-4) return false;
  if (std::abs(a.min_joint_margin - b.min_joint_margin) > 1e-4) return false;
  if (std::abs(a.min_clearance_m - b.min_clearance_m) > 1e-4) return false;
  if (std::abs(a.torque_safety_factor - b.torque_safety_factor) > 1e-4) return false;
  if (a.enforce_single_branch != b.enforce_single_branch) return false;
  if (std::abs(a.max_linear_speed_ms - b.max_linear_speed_ms) > 1e-4) return false;
  if (std::abs(a.max_angular_speed_deg_s - b.max_angular_speed_deg_s) > 1e-3) return false;
  if (a.target_zone.shape != b.target_zone.shape) return false;
  if ((a.target_zone.center - b.target_zone.center).norm() > 1e-4) return false;
  if ((a.target_zone.size - b.target_zone.size).norm() > 1e-4) return false;
  if ((a.target_zone.rpy - b.target_zone.rpy).norm() > 1e-4) return false;
  if (a.obstacles.size() != b.obstacles.size()) return false;
  for (size_t i = 0; i < a.obstacles.size(); ++i) {
    if (a.obstacles[i].id != b.obstacles[i].id ||
        (a.obstacles[i].center - b.obstacles[i].center).norm() > 1e-4 ||
        (a.obstacles[i].size - b.obstacles[i].size).norm() > 1e-4) {
      return false;
    }
  }
  return true;
}

magicreach::Vec3 quatToRpy(const geometry_msgs::msg::Quaternion& q_msg) {
  Eigen::Quaterniond q(q_msg.w, q_msg.x, q_msg.y, q_msg.z);
  if (q.norm() < 1e-9) return magicreach::Vec3::Zero();
  q.normalize();
  const Eigen::Matrix3d R = q.toRotationMatrix();
  const double sy = std::clamp(-R(2, 0), -1.0, 1.0);
  const double pitch = std::asin(sy);
  double roll = 0.0;
  double yaw = 0.0;
  if (std::abs(std::cos(pitch)) > 1e-6) {
    roll = std::atan2(R(2, 1), R(2, 2));
    yaw = std::atan2(R(1, 0), R(0, 0));
  } else {
    roll = std::atan2(-R(1, 2), R(1, 1));
  }
  return magicreach::Vec3(roll, pitch, yaw);
}

}  // namespace

class MagicReachWorkspaceNode : public rclcpp::Node {
 public:
  MagicReachWorkspaceNode() : Node("magicreach_workspace_node") {
    this->declare_parameter<std::string>("default_arm", "kuka-lbr-med-7");
    this->declare_parameter<std::string>("urdf_dir", "");

    collision_ = std::make_shared<magicreach::CoalCollisionChecker>();
    const auto urdf_param = this->get_parameter("urdf_dir").as_string();
    const auto urdf_dir = urdf_param.empty()
                              ? magicreach::RobotCatalog::findDefaultUrdfDir()
                              : std::filesystem::path(urdf_param);
    catalog_ = std::make_shared<magicreach::RobotCatalog>(urdf_dir, collision_);
    service_ = std::make_unique<magicreach::WorkspaceService>(catalog_, collision_);

    // Latched QoS matching zenoh-ros-web QoS.transientLocal & RViz2
    const auto latched_qos = rclcpp::QoS(1).reliable().transient_local();

    pub_robot_desc_ = this->create_publisher<std_msgs::msg::String>("/robot_description", latched_qos);
    pub_joint_states_ = this->create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
    pub_cloud_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/magicreach/workspace_cloud", latched_qos);
    pub_markers_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/magicreach/workspace_markers", latched_qos);
    pub_gizmos_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/magicreach/live_gizmos", latched_qos);
    pub_replay_markers_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/magicreach/replay_markers", latched_qos);
    pub_workpiece_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/magicreach/workpiece_heatmap", latched_qos);
    pub_workpiece_status_ = this->create_publisher<std_msgs::msg::String>("/magicreach/workpiece_status", latched_qos);
    pub_base_map_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/magicreach/base_placement_map", latched_qos);
    pub_state_ = this->create_publisher<magicreach_interfaces::msg::WorkspaceState>("/magicreach/state", latched_qos);
    pub_progress_ = this->create_publisher<magicreach_interfaces::msg::SolveProgress>("/magicreach/solve_progress", 20);
    pub_replay_status_ = this->create_publisher<magicreach_interfaces::msg::ReplayStatus>("/magicreach/replay_status", latched_qos);

    // Initialize persistent user-input session log (logs/session_inputs.jsonl)
    const auto log_dir = std::filesystem::current_path() / "logs";
    std::error_code ec;
    std::filesystem::create_directories(log_dir, ec);
    session_log_path_ = (log_dir / "session_inputs.jsonl").string();

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    im_server_ = std::make_unique<interactive_markers::InteractiveMarkerServer>(
        "/magicreach/obstacles", this->get_node_base_interface(),
        this->get_node_clock_interface(), this->get_node_logging_interface(),
        this->get_node_topics_interface(), this->get_node_services_interface());
    im_workpiece_server_ = std::make_unique<interactive_markers::InteractiveMarkerServer>(
        "/magicreach/workpiece_control", this->get_node_base_interface(),
        this->get_node_clock_interface(), this->get_node_logging_interface(),
        this->get_node_topics_interface(), this->get_node_services_interface());

    // Separate callback groups so heavy solves/optimization NEVER block 30 Hz replay, TF, or Slice!
    cb_realtime_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    cb_solver_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    cb_opt_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    // First-class ROS 2 Services
    srv_list_ = this->create_service<magicreach_interfaces::srv::ListRobots>(
        "/magicreach/list_robots",
        [this](const std::shared_ptr<magicreach_interfaces::srv::ListRobots::Request>,
               std::shared_ptr<magicreach_interfaces::srv::ListRobots::Response> res) {
          std::lock_guard<std::mutex> lk(state_mtx_);
          for (const auto& meta : service_->listRobots()) {
            res->robots.push_back(toMsg(meta));
          }
        },
        rclcpp::ServicesQoS(), cb_realtime_);

    srv_select_ = this->create_service<magicreach_interfaces::srv::SelectRobot>(
        "/magicreach/select_robot",
        [this](const std::shared_ptr<magicreach_interfaces::srv::SelectRobot::Request> req,
               std::shared_ptr<magicreach_interfaces::srv::SelectRobot::Response> res) {
          std::lock_guard<std::mutex> lk(state_mtx_);
          try {
            stopReplayLocked();
            if (!req->urdf_xml.empty()) {
              active_robot_ = service_->registerCustomUrdf(req->urdf_xml, req->custom_name);
            } else {
              active_robot_ = service_->getRobot(req->robot_id);
            }
            mount_ = magicreach::MountConfig{};
            slice_ = SliceSpec{};
            current_q_ = active_robot_->model->homeAngles();
            last_published_robot_id_.clear();
            has_workpiece_ = false;
            has_base_placement_ = false;
            pub_workpiece_->publish(buildClearMarkersMsg("world", this->now()));
            pub_base_map_->publish(buildClearMarkersMsg("world", this->now()));
            syncInteractiveWorkpieceLocked();
            publishWorkpieceStatusLocked();
            publishPreviewLocked();
            logSessionEventLocked("select_robot", {{"robot_id", active_robot_->metadata.id}, {"custom", !req->urdf_xml.empty()}}, 0.0);
            res->ok = true;
            res->message = "Loaded " + active_robot_->metadata.name + " (ready to solve in Step 3)";
            res->robot = toMsg(active_robot_->metadata, active_robot_->model.get());
          } catch (const std::exception& e) {
            res->ok = false;
            res->message = e.what();
          }
        },
        rclcpp::ServicesQoS(), cb_solver_);

    srv_analyze_ = this->create_service<magicreach_interfaces::srv::AnalyzeWorkspace>(
        "/magicreach/analyze_workspace",
        [this](const std::shared_ptr<magicreach_interfaces::srv::AnalyzeWorkspace::Request> req,
               std::shared_ptr<magicreach_interfaces::srv::AnalyzeWorkspace::Response> res) {
          std::lock_guard<std::mutex> lk(state_mtx_);
          try {
            stopReplayLocked();
            const auto next_mount = fromMsg(req->mount);
            const auto next_task = fromMsg(req->task);

            if (req->preview_only) {
              mount_ = next_mount;
              task_ = next_task;
              publishPreviewLocked();
              logSessionEventLocked("preview", makeTaskSummaryJson(), 0.0);
              res->ok = true;
              res->message = "Preview updated";
              res->state = last_state_msg_;
              return;
            }

            // Fast path: if only Reliability Threshold or Envelope Shape changed on already-solved samples,
            // re-extract Surface Nets & continuous volume tours in ~15 ms without re-sampling kinematics!
            const bool can_reuse_samples =
                workspace_solved_ &&
                !last_analysis_.samples.empty() &&
                last_analysis_.robot_id == active_robot_->metadata.id &&
                mountsEqual(mount_, next_mount) &&
                samplingTaskEqual(task_, next_task) &&
                req->sample_count == last_sample_count_;

            mount_ = next_mount;
            task_ = next_task;

            const auto t_req = std::chrono::steady_clock::now();
            if (can_reuse_samples) {
              reextractVolumeOnlyLocked();
            } else {
              const int samples = req->sample_count > 100 ? req->sample_count : 1400;
              recomputeAndPublishLocked(samples);
            }
            const double req_ms = std::chrono::duration<double, std::milli>(
                                      std::chrono::steady_clock::now() - t_req)
                                      .count();
            logSessionEventLocked(can_reuse_samples ? "reextract_volume" : "solve_workspace",
                                  makeTaskSummaryJson(), req_ms);
            res->ok = true;
            res->message = "Analysis complete";
            res->state = last_state_msg_;
          } catch (const std::exception& e) {
            publishProgressLocked(false, true, 0.0f, std::string("Error: ") + e.what(), 0, 0, 0.0f, 0.0f);
            res->ok = false;
            res->message = e.what();
          }
        },
        rclcpp::ServicesQoS(), cb_solver_);

    srv_ik_ = this->create_service<magicreach_interfaces::srv::SolveIK>(
        "/magicreach/solve_ik",
        [this](const std::shared_ptr<magicreach_interfaces::srv::SolveIK::Request> req,
               std::shared_ptr<magicreach_interfaces::srv::SolveIK::Response> res) {
          std::lock_guard<std::mutex> lk(state_mtx_);
          stopReplayLocked();
          const magicreach::Vec3 target(req->target.x, req->target.y, req->target.z);
          const auto seed = req->use_current_seed ? std::optional<Eigen::VectorXd>(current_q_) : std::nullopt;
          const auto sol = service_->probePose(active_robot_->metadata.id, target, mount_, task_, seed);
          fillSolveIkResponse(sol, *res);
          if (req->apply_to_robot && sol.success) {
            current_q_ = sol.joint_angles;
            publishLivePoseLocked();
          }
        },
        rclcpp::ServicesQoS(), cb_realtime_);

    srv_opt_ = this->create_service<magicreach_interfaces::srv::OptimizeConfig>(
        "/magicreach/optimize_config",
        [this](const std::shared_ptr<magicreach_interfaces::srv::OptimizeConfig::Request> req,
               std::shared_ptr<magicreach_interfaces::srv::OptimizeConfig::Response> res) {
          // Snapshot inputs under lock, then run optimizer lock-free so replay/TF/slice never stall!
          std::string robot_id;
          magicreach::MountConfig mount_snap;
          magicreach::TaskConstraints task_snap;
          double base_cov = 0.0;
          {
            std::lock_guard<std::mutex> lk(state_mtx_);
            robot_id = active_robot_->metadata.id;
            mount_snap = mount_;
            task_snap = task_;
            base_cov = last_analysis_.metrics.target_coverage_pct;
          }
          const auto cands = service_->optimizeConfigs(
              robot_id, mount_snap, task_snap, base_cov, req->include_other_arms);
          for (const auto& c : cands) res->candidates.push_back(toMsg(c));
        },
        rclcpp::ServicesQoS(), cb_opt_);

    srv_joints_ = this->create_service<magicreach_interfaces::srv::SetJointState>(
        "/magicreach/set_joint_state",
        [this](const std::shared_ptr<magicreach_interfaces::srv::SetJointState::Request> req,
               std::shared_ptr<magicreach_interfaces::srv::SetJointState::Response> res) {
          std::lock_guard<std::mutex> lk(state_mtx_);
          stopReplayLocked();
          if (req->reset_home) {
            current_q_ = active_robot_->model->homeAngles();
          } else {
            Eigen::VectorXd q = current_q_;
            for (size_t i = 0; i < req->positions.size() && i < static_cast<size_t>(q.size()); ++i) {
              q[static_cast<Eigen::Index>(i)] = req->positions[i];
            }
            current_q_ = active_robot_->model->clampToLimits(q);
          }
          const auto col = publishLivePoseLocked();
          res->collision_free = col.collision_free;
          res->colliding_object = col.colliding_object;
        },
        rclcpp::ServicesQoS(), cb_realtime_);

    srv_replay_ = this->create_service<magicreach_interfaces::srv::ControlReplay>(
        "/magicreach/control_replay",
        [this](const std::shared_ptr<magicreach_interfaces::srv::ControlReplay::Request> req,
               std::shared_ptr<magicreach_interfaces::srv::ControlReplay::Response> res) {
          std::lock_guard<std::mutex> lk(state_mtx_);
          const auto& tours = last_analysis_.solved_volume.volume_tours;
          res->volume_count = static_cast<int32_t>(tours.size());

          if (!req->start || !workspace_solved_ || tours.empty()) {
            stopReplayLocked();
            res->playing = false;
            res->message = tours.empty() ? "No continuous reachable volumes to replay" : "Replay stopped";
            return;
          }

          replay_playing_ = true;
          replay_all_volumes_ = (req->volume_index < 0);
          replay_vol_idx_ = replay_all_volumes_
                                ? 0
                                : std::clamp<int>(req->volume_index, 0, static_cast<int>(tours.size()) - 1);
          replay_pt_idx_ = 0;
          const auto& tour = tours[static_cast<size_t>(replay_vol_idx_)];
          if (tour.joint_angles.size() > 1 &&
              tour.joint_angles[0].size() == current_q_.size() &&
              (tour.joint_angles[0] - current_q_).norm() < 0.05) {
            replay_pt_idx_ = 1;
          }
          replay_speed_ = std::clamp(req->speed > 0.0f ? req->speed : 1.0f, 0.25f, 3.0f);
          replay_q_start_ = current_q_;
          replay_phase_t_ = 0.0;
          replay_dwelling_ = false;

          const auto stamp = this->now();
          const auto fk = active_robot_->model->computeForwardKinematics(current_q_, mount_);
          pub_replay_markers_->publish(buildReplayMarkersMsg(
              tours, replay_vol_idx_, replay_pt_idx_, fk.tcp_position, "world", stamp));
          publishReplayStatusLocked();
          logSessionEventLocked("control_replay",
                                {{"start", true}, {"volume_index", req->volume_index}, {"tours", tours.size()}},
                                0.0);
          res->playing = true;
          res->message = "Replaying " + tour.label;
        },
        rclcpp::ServicesQoS(), cb_realtime_);

    srv_slice_ = this->create_service<magicreach_interfaces::srv::SetSlice>(
        "/magicreach/set_slice",
        [this](const std::shared_ptr<magicreach_interfaces::srv::SetSlice::Request> req,
               std::shared_ptr<magicreach_interfaces::srv::SetSlice::Response> res) {
          std::lock_guard<std::mutex> lk(state_mtx_);
          slice_.axis = req->axis.empty() ? "none" : req->axis;
          slice_.position = req->position;
          if (workspace_solved_) {
            const auto stamp = this->now();
            const auto fk = active_robot_->model->computeForwardKinematics(current_q_, mount_);
            const auto ell = active_robot_->model->computeManipulability(fk);
            pub_cloud_->publish(buildWorkspaceCloudMsg(last_analysis_, "world", stamp, slice_));
            pub_markers_->publish(buildWorkspaceMarkersMsg(
                last_analysis_, fk, ell, "world", stamp, true, slice_));
          }
          logSessionEventLocked("set_slice", {{"axis", slice_.axis}, {"position", slice_.position}}, 0.0);
          res->ok = true;
        },
        rclcpp::ServicesQoS(), cb_realtime_);

    srv_workpiece_ = this->create_service<magicreach_interfaces::srv::AnalyzeWorkpiece>(
        "/magicreach/analyze_workpiece",
        [this](const std::shared_ptr<magicreach_interfaces::srv::AnalyzeWorkpiece::Request> req,
               std::shared_ptr<magicreach_interfaces::srv::AnalyzeWorkpiece::Response> res) {
          std::lock_guard<std::mutex> lk(state_mtx_);
          try {
            if (req->clear) {
              has_workpiece_ = false;
              last_workpiece_ = magicreach::WorkpieceReachResult{};
              last_workpiece_spec_ = magicreach::WorkpieceReachSpec{};
              pub_workpiece_->publish(buildClearMarkersMsg("world", this->now()));
              syncInteractiveWorkpieceLocked();
              publishWorkpieceStatusLocked();
              res->success = true;
              res->message = "Cleared workpiece heatmap";
              return;
            }
            magicreach::WorkpieceReachSpec spec;
            spec.preset_id = req->preset_id.empty() ? "curved-panel" : req->preset_id;
            if (spec.preset_id == "custom" && req->custom_mesh_bytes.empty() &&
                !last_workpiece_spec_.custom_mesh_bytes.empty()) {
              spec.custom_mesh_bytes = last_workpiece_spec_.custom_mesh_bytes;
              spec.filename = last_workpiece_spec_.filename;
            } else {
              spec.custom_mesh_bytes = req->custom_mesh_bytes;
              spec.filename = req->filename;
            }
            spec.position = magicreach::Vec3(req->position[0], req->position[1], req->position[2]);
            spec.rpy = magicreach::Vec3(req->rpy[0], req->rpy[1], req->rpy[2]);
            spec.scale = req->scale > 0.05 ? req->scale : 1.0;
            spec.target_count = req->target_count > 10 ? req->target_count : 140;

            last_workpiece_spec_ = spec;
            last_workpiece_ = service_->analyzeWorkpiece(
                active_robot_->metadata.id, mount_, task_, last_workpiece_spec_);
            has_workpiece_ = true;
            pub_workpiece_->publish(buildWorkpieceHeatmapMarkers(last_workpiece_, "world", this->now()));
            syncInteractiveWorkpieceLocked();
            publishWorkpieceStatusLocked();

            res->success = true;
            res->message = "Workpiece reach study complete";
            res->name = last_workpiece_.transformed_mesh.name;
            res->vertex_count = static_cast<int32_t>(last_workpiece_.transformed_mesh.vertices.size());
            res->triangle_count = static_cast<int32_t>(last_workpiece_.transformed_mesh.triangles.size());
            res->target_count = last_workpiece_.target_count;
            res->reachable_count = last_workpiece_.reachable_count;
            res->feasible_count = last_workpiece_.feasible_count;
            res->coverage_pct = last_workpiece_.coverage_pct;
            res->mean_reach_score = last_workpiece_.mean_reach_score;
            res->mean_clearance_m = last_workpiece_.mean_clearance_m;
            res->compute_time_ms = last_workpiece_.compute_time_ms;
            res->note = last_workpiece_.note;
          } catch (const std::exception& e) {
            res->success = false;
            res->message = e.what();
          }
        },
        rclcpp::ServicesQoS(), cb_opt_);

    srv_base_map_ = this->create_service<magicreach_interfaces::srv::ComputeBasePlacement>(
        "/magicreach/compute_base_placement",
        [this](const std::shared_ptr<magicreach_interfaces::srv::ComputeBasePlacement::Request> req,
               std::shared_ptr<magicreach_interfaces::srv::ComputeBasePlacement::Response> res) {
          std::lock_guard<std::mutex> lk(state_mtx_);
          try {
            if (req->clear) {
              has_base_placement_ = false;
              last_base_placement_ = magicreach::BasePlacementResult{};
              pub_base_map_->publish(buildClearMarkersMsg("world", this->now()));
              res->success = true;
              res->message = "Cleared base placement heatmap";
              return;
            }
            const magicreach::WorkpieceReachResult* wp_ptr =
                (req->use_active_workpiece && has_workpiece_) ? &last_workpiece_ : nullptr;
            last_base_placement_ = service_->computeBasePlacement(
                active_robot_->metadata.id, mount_, task_, req->grid_extent_m, req->cell_size_m, wp_ptr);
            has_base_placement_ = true;
            pub_base_map_->publish(buildBasePlacementMarkers(last_base_placement_, "world", this->now()));

            res->success = true;
            res->message = "Base placement heatmap complete";
            res->best_position = {last_base_placement_.best_position.x(),
                                  last_base_placement_.best_position.y(),
                                  last_base_placement_.best_position.z()};
            res->best_yaw_rad = last_base_placement_.best_yaw_rad;
            res->best_coverage_pct = last_base_placement_.best_coverage_pct;
            res->best_score = last_base_placement_.best_score;
            res->current_coverage_pct = last_base_placement_.current_coverage_pct;
            res->gain_pct = last_base_placement_.gain_pct;
            res->cell_size_m = last_base_placement_.cell_size_m;
            res->valid_cells = last_base_placement_.valid_cells;
            res->total_cells = last_base_placement_.total_cells;
            res->compute_time_ms = last_base_placement_.compute_time_ms;
          } catch (const std::exception& e) {
            res->success = false;
            res->message = e.what();
          }
        },
        rclcpp::ServicesQoS(), cb_opt_);

    srv_export_ = this->create_service<magicreach_interfaces::srv::ExportMap>(
        "/magicreach/export_map",
        [this](const std::shared_ptr<magicreach_interfaces::srv::ExportMap::Request> req,
               std::shared_ptr<magicreach_interfaces::srv::ExportMap::Response> res) {
          std::lock_guard<std::mutex> lk(state_mtx_);
          try {
            const std::string fmt = req->format.empty() ? "pcd" : req->format;
            const std::string slug = active_robot_->metadata.id;
            if (fmt == "pcd") {
              res->filename = "magicreach-" + slug + ".pcd";
              res->mime_type = "text/plain";
              res->content = magicreach::exportReachabilityPcd(last_analysis_);
            } else if (fmt == "csv") {
              res->filename = "magicreach-" + slug + ".csv";
              res->mime_type = "text/csv";
              res->content = magicreach::exportReachabilityCsv(last_analysis_);
            } else if (fmt == "workpiece_ply") {
              if (!has_workpiece_) {
                res->success = false;
                res->message = "Run a Workpiece Reach Study first";
                return;
              }
              magicreach::TriangleMesh tm;
              tm.vertices = last_workpiece_.transformed_mesh.vertices;
              tm.triangles = last_workpiece_.transformed_mesh.triangles;
              res->filename = "magicreach-workpiece-" + slug + ".ply";
              res->mime_type = "text/plain";
              res->content = magicreach::exportMeshPly(tm, last_workpiece_.vertex_colors);
            } else if (fmt == "ply") {
              res->filename = "magicreach-" + slug + ".ply";
              res->mime_type = "text/plain";
              res->content = magicreach::exportMeshPly(last_analysis_.solved_volume.iso_surface);
            } else {
              res->success = false;
              res->message = "Unknown export format: " + fmt;
              return;
            }
            res->success = true;
            res->message = "Exported " + res->filename;
          } catch (const std::exception& e) {
            res->success = false;
            res->message = e.what();
          }
        },
        rclcpp::ServicesQoS(), cb_realtime_);

    // Native zenoh-ros-web Publish Point tool -> Click-to-IK
    sub_clicked_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
        "/clicked_point", 10,
        [this](const geometry_msgs::msg::PointStamped::SharedPtr msg) {
          std::lock_guard<std::mutex> lk(state_mtx_);
          stopReplayLocked();
          const magicreach::Vec3 target(msg->point.x, msg->point.y, msg->point.z);
          const auto sol = service_->probePose(
              active_robot_->metadata.id, target, mount_, task_, current_q_);
          if (sol.success) {
            current_q_ = sol.joint_angles;
            publishLivePoseLocked();
          }
        });

    // Initialize default robot in lightweight preview mode (solving happens in Step 3!)
    {
      std::lock_guard<std::mutex> lk(state_mtx_);
      active_robot_ = service_->getRobot(this->get_parameter("default_arm").as_string());
      current_q_ = active_robot_->model->homeAngles();
      task_.approach.mode = magicreach::ApproachMode::Any;
      task_.target_zone.shape = "none";
      task_.payload_kg = 1.5;
      task_.min_reachability_pct = 80.0;
      publishPreviewLocked();
    }

    // 30 Hz loop during replay; lightweight 2 Hz idle heartbeat so browser stays 60 FPS with minimal traffic
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(33),
        [this]() {
          std::lock_guard<std::mutex> lk(state_mtx_);
          if (replay_playing_) {
            stepReplayLocked(0.033);
          } else if (++heartbeat_div_ >= 15) {
            heartbeat_div_ = 0;
            publishTfAndJointsLocked();
          }
        },
        cb_realtime_);

    RCLCPP_INFO(this->get_logger(),
                "MagicReach C++20 ROS 2 Lyrical node ready (Pinocchio + TRAC-IK + Coal over rmw_zenoh_cpp). Active arm: %s",
                active_robot_->metadata.name.c_str());
  }

 private:
  void publishProgressLocked(bool active, bool done, float pct, const std::string& phase,
                             int samples_done, int samples_total, float elapsed_ms,
                             float feasible_liters) {
    magicreach_interfaces::msg::SolveProgress msg;
    msg.header.stamp = this->now();
    msg.header.frame_id = "world";
    msg.active = active;
    msg.done = done;
    msg.progress_pct = pct;
    msg.phase = phase;
    msg.samples_done = samples_done;
    msg.samples_total = samples_total;
    msg.elapsed_ms = elapsed_ms;
    msg.feasible_volume_liters = feasible_liters;
    pub_progress_->publish(msg);
  }

  void publishReplayStatusLocked() {
    magicreach_interfaces::msg::ReplayStatus st;
    st.header.stamp = this->now();
    st.header.frame_id = "world";
    const auto& tours = last_analysis_.solved_volume.volume_tours;
    st.playing = replay_playing_;
    st.active_volume_index = replay_playing_ ? replay_vol_idx_ : -1;
    st.total_volumes = static_cast<int32_t>(tours.size());
    if (replay_playing_ && replay_vol_idx_ >= 0 &&
        replay_vol_idx_ < static_cast<int>(tours.size())) {
      const auto& t = tours[static_cast<size_t>(replay_vol_idx_)];
      st.volume_label = t.label;
      st.current_point = replay_pt_idx_ + 1;
      st.total_points = static_cast<int32_t>(t.positions.size());
    }
    pub_replay_status_->publish(st);
  }

  void stopReplayLocked() {
    const bool was_playing = replay_playing_;
    replay_playing_ = false;
    pub_replay_markers_->publish(buildClearMarkersMsg("world", this->now()));
    if (was_playing) publishReplayStatusLocked();
  }

  void stepReplayLocked(double dt) {
    const auto& tours = last_analysis_.solved_volume.volume_tours;
    if (!workspace_solved_ || tours.empty() || replay_vol_idx_ >= static_cast<int>(tours.size())) {
      stopReplayLocked();
      return;
    }

    const auto& tour = tours[static_cast<size_t>(replay_vol_idx_)];
    if (tour.joint_angles.empty()) {
      stopReplayLocked();
      return;
    }

    const Eigen::VectorXd& q_goal = tour.joint_angles[static_cast<size_t>(replay_pt_idx_)];
    const double move_dur = 0.72 / replay_speed_;
    const double dwell_dur = 0.22 / replay_speed_;

    replay_phase_t_ += dt;
    if (!replay_dwelling_) {
      const double u = std::clamp(replay_phase_t_ / move_dur, 0.0, 1.0);
      // Smooth cosine ease-in-out in joint space
      const double s = 0.5 * (1.0 - std::cos(magicreach::kPi * u));
      if (replay_q_start_.size() == q_goal.size()) {
        current_q_ = active_robot_->model->clampToLimits((1.0 - s) * replay_q_start_ + s * q_goal);
      } else {
        current_q_ = q_goal;
      }
      if (u >= 1.0) {
        replay_dwelling_ = true;
        replay_phase_t_ = 0.0;
      }
    } else if (replay_phase_t_ >= dwell_dur) {
      replay_dwelling_ = false;
      replay_phase_t_ = 0.0;
      replay_q_start_ = current_q_;
      replay_pt_idx_++;
      if (replay_pt_idx_ >= static_cast<int>(tour.joint_angles.size())) {
        replay_pt_idx_ = 0;
        if (replay_all_volumes_ && tours.size() > 1) {
          replay_vol_idx_ = (replay_vol_idx_ + 1) % static_cast<int>(tours.size());
        }
      }
      publishReplayStatusLocked();
    }

    const auto stamp = this->now();
    const auto fk = active_robot_->model->computeForwardKinematics(current_q_, mount_);
    const auto ell = active_robot_->model->computeManipulability(fk);
    publishTfAndJointsLocked();
    pub_replay_markers_->publish(buildReplayMarkersMsg(
        tours, replay_vol_idx_, replay_pt_idx_, fk.tcp_position, "world", stamp));
    // Refresh ONLY tiny live gizmos (< 1 KB) at 10 Hz during replay — NEVER re-upload heavy iso_surface triangles!
    if (++replay_ell_div_ >= 3) {
      replay_ell_div_ = 0;
      pub_gizmos_->publish(buildLiveGizmosMsg(task_, fk, ell, "world", stamp));
    }
  }

  nlohmann::json makeTaskSummaryJson() const {
    return {
        {"robot_id", active_robot_ ? active_robot_->metadata.id : ""},
        {"mount_type", mount_.type},
        {"base_pos", {mount_.base_position.x(), mount_.base_position.y(), mount_.base_position.z()}},
        {"tcp_z_mm", std::round(mount_.tcp_offset.z() * 1000.0)},
        {"approach", magicreach::toString(task_.approach.mode)},
        {"tilt_deg", task_.approach.max_tilt_deg},
        {"spin_deg", task_.required_tool_z_spin_deg},
        {"payload_kg", task_.payload_kg},
        {"lin_speed_ms", task_.max_linear_speed_ms},
        {"ang_speed_deg_s", task_.max_angular_speed_deg_s},
        {"single_branch", task_.enforce_single_branch},
        {"threshold_pct", task_.min_reachability_pct},
        {"shape", magicreach::toString(task_.bubble_shape)},
        {"target_shape", task_.target_zone.shape},
        {"obstacles", task_.obstacles.size()},
    };
  }

  void logSessionEventLocked(const std::string& action, const nlohmann::json& inputs, double elapsed_ms) {
    if (session_log_path_.empty()) return;
    try {
      const auto now_tp = std::chrono::system_clock::now();
      const std::time_t tt = std::chrono::system_clock::to_time_t(now_tp);
      std::tm tm_buf{};
      gmtime_r(&tt, &tm_buf);
      std::ostringstream ts;
      ts << std::put_time(&tm_buf, "%Y-%m-%dT%H:%M:%SZ");

      nlohmann::json rec;
      rec["ts"] = ts.str();
      rec["action"] = action;
      rec["elapsed_ms"] = std::round(elapsed_ms * 10.0) / 10.0;
      rec["inputs"] = inputs;
      rec["workspace_solved"] = workspace_solved_;
      if (workspace_solved_) {
        const auto& sv = last_analysis_.solved_volume;
        nlohmann::json vols = nlohmann::json::object();
        double iso_l = 0.0;
        bool inv_ok = true;
        std::vector<std::string> warnings;
        for (const auto& b : sv.shapes) {
          const std::string k = magicreach::toString(b.shape);
          vols[k] = std::round(b.volume_liters * 10.0) / 10.0;
          if (b.shape == magicreach::BubbleShape::Organic) iso_l = b.volume_liters;
        }
        for (const auto& b : sv.shapes) {
          if (b.shape != magicreach::BubbleShape::Organic && b.volume_liters > iso_l + 0.1) {
            inv_ok = false;
            warnings.push_back(magicreach::toString(b.shape) + "_exceeds_iso");
          }
        }
        const double reach_l = last_analysis_.metrics.total_reachable_volume_liters;
        if (iso_l > reach_l + 0.1) {
          inv_ok = false;
          warnings.push_back("iso_exceeds_reach_env");
        }
        rec["result"] = {
            {"reach_env_l", std::round(reach_l * 10.0) / 10.0},
            {"active_l", std::round(sv.active.volume_liters * 10.0) / 10.0},
            {"shapes_l", vols},
            {"tours", sv.volume_tours.size()},
            {"samples", last_analysis_.samples.size()},
            {"invariants_ok", inv_ok},
            {"warnings", warnings},
        };
      }
      std::ofstream ofs(session_log_path_, std::ios::app);
      if (ofs) ofs << rec.dump() << "\n";
    } catch (...) {
      // Logging must never disrupt ROS 2 execution
    }
  }

  void syncInteractiveObstaclesLocked() {
    im_server_->clear();
    for (const auto& obs : task_.obstacles) {
      auto im = buildObstacleInteractiveMarker(obs, "world");
      im_server_->insert(
          im,
          [this](const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr& fb) {
            if (fb->event_type != visualization_msgs::msg::InteractiveMarkerFeedback::MOUSE_UP &&
                fb->event_type != visualization_msgs::msg::InteractiveMarkerFeedback::POSE_UPDATE) {
              return;
            }
            std::lock_guard<std::mutex> lk(state_mtx_);
            for (auto& o : task_.obstacles) {
              if (o.id == fb->marker_name) {
                o.center = magicreach::Vec3(fb->pose.position.x, fb->pose.position.y, fb->pose.position.z);
              }
            }
            if (fb->event_type == visualization_msgs::msg::InteractiveMarkerFeedback::MOUSE_UP) {
              if (workspace_solved_) {
                recomputeAndPublishLocked(last_sample_count_ > 100 ? last_sample_count_ : 1400);
              } else {
                publishPreviewLocked();
              }
            }
          });
    }
    im_server_->applyChanges();
  }

  void publishWorkpieceStatusLocked() {
    nlohmann::json j;
    j["active"] = has_workpiece_;
    j["name"] = has_workpiece_ ? last_workpiece_.transformed_mesh.name : "";
    j["preset_id"] = last_workpiece_spec_.custom_mesh_bytes.empty()
                         ? (last_workpiece_spec_.preset_id.empty() ? "curved-panel" : last_workpiece_spec_.preset_id)
                         : "custom";
    j["position"] = {last_workpiece_spec_.position.x(),
                     last_workpiece_spec_.position.y(),
                     last_workpiece_spec_.position.z()};
    j["rpy"] = {last_workpiece_spec_.rpy.x(),
                last_workpiece_spec_.rpy.y(),
                last_workpiece_spec_.rpy.z()};
    j["scale"] = last_workpiece_spec_.scale;
    j["vertex_count"] = static_cast<int32_t>(last_workpiece_.transformed_mesh.vertices.size());
    j["triangle_count"] = static_cast<int32_t>(last_workpiece_.transformed_mesh.triangles.size());
    j["target_count"] = last_workpiece_.target_count;
    j["reachable_count"] = last_workpiece_.reachable_count;
    j["feasible_count"] = last_workpiece_.feasible_count;
    j["coverage_pct"] = last_workpiece_.coverage_pct;
    j["mean_reach_score"] = last_workpiece_.mean_reach_score;
    j["mean_clearance_m"] = last_workpiece_.mean_clearance_m;
    j["compute_time_ms"] = last_workpiece_.compute_time_ms;
    j["note"] = last_workpiece_.note;

    std_msgs::msg::String msg;
    msg.data = j.dump();
    pub_workpiece_status_->publish(msg);
  }

  void syncInteractiveWorkpieceLocked() {
    im_workpiece_server_->clear();
    if (has_workpiece_) {
      auto im = buildWorkpieceInteractiveMarker(
          last_workpiece_.transformed_mesh.name,
          last_workpiece_spec_.position,
          last_workpiece_spec_.rpy,
          "world");
      im_workpiece_server_->insert(
          im,
          [this](const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr& fb) {
            if (fb->event_type != visualization_msgs::msg::InteractiveMarkerFeedback::POSE_UPDATE &&
                fb->event_type != visualization_msgs::msg::InteractiveMarkerFeedback::MOUSE_UP) {
              return;
            }
            std::lock_guard<std::mutex> lk(state_mtx_);
            if (!has_workpiece_) return;

            last_workpiece_spec_.position = magicreach::Vec3(
                fb->pose.position.x, fb->pose.position.y, fb->pose.position.z);
            last_workpiece_spec_.rpy = quatToRpy(fb->pose.orientation);

            const auto now_tp = std::chrono::steady_clock::now();
            const bool is_up =
                (fb->event_type == visualization_msgs::msg::InteractiveMarkerFeedback::MOUSE_UP);
            if (!is_up &&
                std::chrono::duration_cast<std::chrono::milliseconds>(now_tp - last_wp_drag_eval_)
                        .count() < 85) {
              return;
            }
            last_wp_drag_eval_ = now_tp;

            try {
              last_workpiece_ = service_->analyzeWorkpiece(
                  active_robot_->metadata.id, mount_, task_, last_workpiece_spec_);
              pub_workpiece_->publish(
                  buildWorkpieceHeatmapMarkers(last_workpiece_, "world", this->now()));
              publishWorkpieceStatusLocked();
            } catch (...) {
              // Keep interactive drag responsive even on unexpected errors
            }
            if (is_up) {
              im_workpiece_server_->setPose("workpiece", fb->pose);
              im_workpiece_server_->applyChanges();
            }
          });
    }
    im_workpiece_server_->applyChanges();
  }

  void publishTfAndJointsLocked() {
    const auto stamp = this->now();
    const auto fk = active_robot_->model->computeForwardKinematics(current_q_, mount_);
    const auto [taus, max_tau] = active_robot_->model->computeStaticTorques(
        current_q_, fk, mount_, task_.payload_kg);
    (void)max_tau;

    pub_joint_states_->publish(buildJointStateMsg(*active_robot_->model, current_q_, taus, stamp));
    if (auto* pin = dynamic_cast<const magicreach::PinocchioModel*>(active_robot_->model.get())) {
      tf_broadcaster_->sendTransform(buildAllLinkTransforms(*pin, current_q_, mount_, "world", stamp));
    }
  }

  magicreach::CollisionResult publishLivePoseLocked() {
    const auto stamp = this->now();
    const auto fk = active_robot_->model->computeForwardKinematics(current_q_, mount_);
    const auto ell = active_robot_->model->computeManipulability(fk);
    const auto col = collision_->checkAllCollisions(fk, task_.obstacles);

    publishTfAndJointsLocked();
    pub_gizmos_->publish(buildLiveGizmosMsg(task_, fk, ell, "world", stamp));

    last_state_msg_.header.stamp = stamp;
    last_state_msg_.workspace_solved = workspace_solved_;
    last_state_msg_.live_collision_free = col.collision_free;
    last_state_msg_.live_colliding_object = col.colliding_object;
    pub_state_->publish(last_state_msg_);
    return col;
  }

  void publishRobotDescriptionIfChangedLocked(bool force = false) {
    if (!force && last_published_robot_id_ == active_robot_->metadata.id) {
      return;
    }
    std_msgs::msg::String urdf_msg;
    urdf_msg.data = active_robot_->metadata.urdf_xml;
    pub_robot_desc_->publish(urdf_msg);
    last_published_robot_id_ = active_robot_->metadata.id;
  }

  // Instant (< 2 ms) Stage 1 & Stage 2 preview: updates robot, mount, gizmos, obstacles WITHOUT solving workspace
  void publishPreviewLocked() {
    const auto stamp = this->now();
    workspace_solved_ = false;

    publishRobotDescriptionIfChangedLocked(false);

    last_analysis_ = magicreach::WorkspaceAnalysisResult{};
    last_analysis_.robot_id = active_robot_->metadata.id;
    last_analysis_.robot_name = active_robot_->metadata.name;
    last_analysis_.mount = mount_;
    last_analysis_.task = task_;

    const auto fk = active_robot_->model->computeForwardKinematics(current_q_, mount_);
    const auto ell = active_robot_->model->computeManipulability(fk);
    const auto col = collision_->checkAllCollisions(fk, task_.obstacles);

    publishTfAndJointsLocked();
    pub_cloud_->publish(buildWorkspaceCloudMsg(last_analysis_, "world", stamp));
    pub_markers_->publish(buildClearMarkersMsg("world", stamp));
    pub_gizmos_->publish(buildLiveGizmosMsg(task_, fk, ell, "world", stamp));
    pub_replay_markers_->publish(buildClearMarkersMsg("world", stamp));
    syncInteractiveObstaclesLocked();

    last_state_msg_ = toStateMsg(
        last_analysis_, active_robot_->metadata, active_robot_->model.get(), col, false, stamp);
    pub_state_->publish(last_state_msg_);
    publishReplayStatusLocked();
  }

  // Fast (~15 ms) re-extraction when only Reliability Threshold or Envelope Shape changes in Stage 3
  void reextractVolumeOnlyLocked() {
    const auto t0 = std::chrono::steady_clock::now();
    publishProgressLocked(true, false, 35.0f, "Updating iso-surface threshold & envelope geometry",
                          static_cast<int>(last_analysis_.samples.size()),
                          static_cast<int>(last_analysis_.samples.size()), 0.0f, 0.0f);

    last_analysis_.task = task_;
    auto saved_reach_env = std::move(last_analysis_.solved_volume.reach_envelope);
    last_analysis_.solved_volume = magicreach::solveUsefulWorkspaceVolume(
        last_analysis_.samples, active_robot_->metadata, mount_,
        task_.min_reachability_pct, task_.bubble_shape);
    last_analysis_.solved_volume.reach_envelope = std::move(saved_reach_env);
    if (last_analysis_.solved_volume.active.volume_liters > 0.0) {
      last_analysis_.metrics.useful_volume_liters = last_analysis_.solved_volume.active.volume_liters;
      if (last_analysis_.metrics.useful_volume_liters >
          last_analysis_.metrics.total_reachable_volume_liters) {
        last_analysis_.metrics.total_reachable_volume_liters =
            last_analysis_.metrics.useful_volume_liters;
      }
    }

    const auto stamp = this->now();
    const auto fk = active_robot_->model->computeForwardKinematics(current_q_, mount_);
    const auto ell = active_robot_->model->computeManipulability(fk);
    const auto col = collision_->checkAllCollisions(fk, task_.obstacles);

    pub_markers_->publish(buildWorkspaceMarkersMsg(
        last_analysis_, fk, ell, "world", stamp, true, slice_));
    pub_gizmos_->publish(buildLiveGizmosMsg(task_, fk, ell, "world", stamp));
    last_state_msg_ = toStateMsg(
        last_analysis_, active_robot_->metadata, active_robot_->model.get(), col, true, stamp);
    pub_state_->publish(last_state_msg_);
    publishReplayStatusLocked();

    const float elapsed_ms = static_cast<float>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - t0)
            .count());
    publishProgressLocked(false, true, 100.0f, "Workspace updated",
                          static_cast<int>(last_analysis_.samples.size()),
                          static_cast<int>(last_analysis_.samples.size()), elapsed_ms,
                          static_cast<float>(last_analysis_.solved_volume.active.volume_liters));
  }

  void recomputeAndPublishLocked(int sample_count) {
    const auto t0 = std::chrono::steady_clock::now();
    const auto stamp_start = this->now();
    last_sample_count_ = sample_count;

    publishRobotDescriptionIfChangedLocked(false);

    publishProgressLocked(true, false, 1.0f, "Starting Pinocchio + TRAC-IK + Coal workspace solve",
                          0, sample_count, 0.0f, 0.0f);

    magicreach::WorkspaceAnalyzeOptions opts;
    opts.sample_count = sample_count;
    opts.on_progress = [this, t0](double pct, const std::string& phase, int done, int total) {
      const float elapsed = static_cast<float>(
          std::chrono::duration_cast<std::chrono::milliseconds>(
              std::chrono::steady_clock::now() - t0)
              .count());
      // Reserve 99->100 for publishing final ROS 2 topics
      const float clamped = static_cast<float>(std::min(98.0, pct));
      publishProgressLocked(true, false, clamped, phase, done, total, elapsed, 0.0f);
    };

    last_analysis_ = service_->analyze(active_robot_->metadata.id, mount_, task_, opts);
    workspace_solved_ = true;

    // Auto-pose arm into a guaranteed collision-free pose inside the solved core
    if (last_analysis_.solved_volume.recommended_pose_target.has_value()) {
      const auto target = *last_analysis_.solved_volume.recommended_pose_target;
      const auto sol = service_->probePose(active_robot_->metadata.id, target, mount_, task_);
      if (sol.success && sol.collision.collision_free) {
        current_q_ = sol.joint_angles;
      } else {
        double best_d = 1e9;
        for (const auto& s : last_analysis_.samples) {
          if (!s.useful || !s.collision_free) continue;
          const double d = (s.position - target).norm();
          if (d < best_d) {
            best_d = d;
            current_q_ = s.joint_angles;
          }
        }
      }
    }

    const auto stamp = this->now();
    (void)stamp_start;
    const auto fk = active_robot_->model->computeForwardKinematics(current_q_, mount_);
    const auto ell = active_robot_->model->computeManipulability(fk);
    const auto col = collision_->checkAllCollisions(fk, task_.obstacles);

    publishTfAndJointsLocked();
    pub_cloud_->publish(buildWorkspaceCloudMsg(last_analysis_, "world", stamp, slice_));
    pub_markers_->publish(buildWorkspaceMarkersMsg(
        last_analysis_, fk, ell, "world", stamp, true, slice_));
    pub_gizmos_->publish(buildLiveGizmosMsg(task_, fk, ell, "world", stamp));
    pub_replay_markers_->publish(buildClearMarkersMsg("world", stamp));
    syncInteractiveObstaclesLocked();

    last_state_msg_ = toStateMsg(
        last_analysis_, active_robot_->metadata, active_robot_->model.get(), col, true, stamp);
    pub_state_->publish(last_state_msg_);
    publishReplayStatusLocked();

    const float elapsed_ms = static_cast<float>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - t0)
            .count());
    publishProgressLocked(false, true, 100.0f, "Workspace solved",
                          static_cast<int>(last_analysis_.samples.size()),
                          static_cast<int>(last_analysis_.samples.size()), elapsed_ms,
                          static_cast<float>(last_analysis_.solved_volume.active.volume_liters));
  }

  std::mutex state_mtx_;
  std::shared_ptr<magicreach::CoalCollisionChecker> collision_;
  std::shared_ptr<magicreach::RobotCatalog> catalog_;
  std::unique_ptr<magicreach::WorkspaceService> service_;
  std::shared_ptr<magicreach::LoadedRobot> active_robot_;
  magicreach::MountConfig mount_;
  magicreach::TaskConstraints task_;
  Eigen::VectorXd current_q_;
  magicreach::WorkspaceAnalysisResult last_analysis_;
  magicreach::WorkpieceReachResult last_workpiece_;
  magicreach::WorkpieceReachSpec last_workpiece_spec_;
  std::chrono::steady_clock::time_point last_wp_drag_eval_{};
  bool has_workpiece_{false};
  magicreach::BasePlacementResult last_base_placement_;
  bool has_base_placement_{false};
  magicreach_interfaces::msg::WorkspaceState last_state_msg_;
  bool workspace_solved_{false};
  int last_sample_count_{1400};
  SliceSpec slice_{};

  // Continuous reachable volume replay state (driven at 30 Hz)
  bool replay_playing_{false};
  bool replay_all_volumes_{true};
  int replay_vol_idx_{0};
  int replay_pt_idx_{0};
  float replay_speed_{1.0f};
  Eigen::VectorXd replay_q_start_;
  double replay_phase_t_{0.0};
  bool replay_dwelling_{false};
  int heartbeat_div_{0};
  int replay_ell_div_{0};

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_robot_desc_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_joint_states_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_cloud_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_markers_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_gizmos_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_replay_markers_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_workpiece_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_workpiece_status_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_base_map_;
  std::string session_log_path_;
  std::string last_published_robot_id_;
  rclcpp::Publisher<magicreach_interfaces::msg::WorkspaceState>::SharedPtr pub_state_;
  rclcpp::Publisher<magicreach_interfaces::msg::SolveProgress>::SharedPtr pub_progress_;
  rclcpp::Publisher<magicreach_interfaces::msg::ReplayStatus>::SharedPtr pub_replay_status_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::unique_ptr<interactive_markers::InteractiveMarkerServer> im_server_;
  std::unique_ptr<interactive_markers::InteractiveMarkerServer> im_workpiece_server_;

  rclcpp::CallbackGroup::SharedPtr cb_realtime_;
  rclcpp::CallbackGroup::SharedPtr cb_solver_;
  rclcpp::CallbackGroup::SharedPtr cb_opt_;
  rclcpp::Service<magicreach_interfaces::srv::ListRobots>::SharedPtr srv_list_;
  rclcpp::Service<magicreach_interfaces::srv::SelectRobot>::SharedPtr srv_select_;
  rclcpp::Service<magicreach_interfaces::srv::AnalyzeWorkspace>::SharedPtr srv_analyze_;
  rclcpp::Service<magicreach_interfaces::srv::SolveIK>::SharedPtr srv_ik_;
  rclcpp::Service<magicreach_interfaces::srv::OptimizeConfig>::SharedPtr srv_opt_;
  rclcpp::Service<magicreach_interfaces::srv::SetJointState>::SharedPtr srv_joints_;
  rclcpp::Service<magicreach_interfaces::srv::ControlReplay>::SharedPtr srv_replay_;
  rclcpp::Service<magicreach_interfaces::srv::SetSlice>::SharedPtr srv_slice_;
  rclcpp::Service<magicreach_interfaces::srv::AnalyzeWorkpiece>::SharedPtr srv_workpiece_;
  rclcpp::Service<magicreach_interfaces::srv::ComputeBasePlacement>::SharedPtr srv_base_map_;
  rclcpp::Service<magicreach_interfaces::srv::ExportMap>::SharedPtr srv_export_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr sub_clicked_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace magicreach_ros

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<magicreach_ros::MagicReachWorkspaceNode>();
  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 3);
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
