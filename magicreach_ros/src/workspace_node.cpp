#include "magicreach/app/robot_catalog.hpp"
#include "magicreach/app/workspace_service.hpp"
#include "magicreach/backends/coal_collision.hpp"
#include "magicreach/backends/pinocchio_model.hpp"
#include "magicreach/core/volume_solver.hpp"
#include "magicreach_ros/ros_conversions.hpp"
#include "magicreach_ros/visualization_builders.hpp"

#include "magicreach_interfaces/msg/replay_status.hpp"
#include "magicreach_interfaces/msg/solve_progress.hpp"
#include "magicreach_interfaces/srv/analyze_workspace.hpp"
#include "magicreach_interfaces/srv/control_replay.hpp"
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
#include <memory>
#include <mutex>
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
  if (std::abs(a.torque_safety_factor - b.torque_safety_factor) > 1e-4) return false;
  if (a.enforce_single_branch != b.enforce_single_branch) return false;
  if (std::abs(a.max_linear_speed_ms - b.max_linear_speed_ms) > 1e-4) return false;
  if (std::abs(a.max_angular_speed_deg_s - b.max_angular_speed_deg_s) > 1e-3) return false;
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
    pub_replay_markers_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/magicreach/replay_markers", latched_qos);
    pub_state_ = this->create_publisher<magicreach_interfaces::msg::WorkspaceState>("/magicreach/state", latched_qos);
    pub_progress_ = this->create_publisher<magicreach_interfaces::msg::SolveProgress>("/magicreach/solve_progress", 20);
    pub_replay_status_ = this->create_publisher<magicreach_interfaces::msg::ReplayStatus>("/magicreach/replay_status", latched_qos);

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    im_server_ = std::make_unique<interactive_markers::InteractiveMarkerServer>(
        "/magicreach/obstacles", this->get_node_base_interface(),
        this->get_node_clock_interface(), this->get_node_logging_interface(),
        this->get_node_topics_interface(), this->get_node_services_interface());

    // First-class ROS 2 Services
    srv_list_ = this->create_service<magicreach_interfaces::srv::ListRobots>(
        "/magicreach/list_robots",
        [this](const std::shared_ptr<magicreach_interfaces::srv::ListRobots::Request>,
               std::shared_ptr<magicreach_interfaces::srv::ListRobots::Response> res) {
          std::lock_guard<std::mutex> lk(state_mtx_);
          for (const auto& meta : service_->listRobots()) {
            res->robots.push_back(toMsg(meta));
          }
        });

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
            current_q_ = active_robot_->model->homeAngles();
            publishPreviewLocked();
            res->ok = true;
            res->message = "Loaded " + active_robot_->metadata.name + " (ready to solve in Step 3)";
            res->robot = toMsg(active_robot_->metadata, active_robot_->model.get());
          } catch (const std::exception& e) {
            res->ok = false;
            res->message = e.what();
          }
        });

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

            if (can_reuse_samples) {
              reextractVolumeOnlyLocked();
            } else {
              const int samples = req->sample_count > 100 ? req->sample_count : 1400;
              recomputeAndPublishLocked(samples);
            }
            res->ok = true;
            res->message = "Analysis complete";
            res->state = last_state_msg_;
          } catch (const std::exception& e) {
            publishProgressLocked(false, true, 0.0f, std::string("Error: ") + e.what(), 0, 0, 0.0f, 0.0f);
            res->ok = false;
            res->message = e.what();
          }
        });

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
        });

    srv_opt_ = this->create_service<magicreach_interfaces::srv::OptimizeConfig>(
        "/magicreach/optimize_config",
        [this](const std::shared_ptr<magicreach_interfaces::srv::OptimizeConfig::Request> req,
               std::shared_ptr<magicreach_interfaces::srv::OptimizeConfig::Response> res) {
          std::lock_guard<std::mutex> lk(state_mtx_);
          const double base_cov = last_analysis_.metrics.target_coverage_pct;
          const auto cands = service_->optimizeConfigs(
              active_robot_->metadata.id, mount_, task_, base_cov, req->include_other_arms);
          for (const auto& c : cands) res->candidates.push_back(toMsg(c));
        });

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
        });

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
          replay_speed_ = std::clamp(req->speed > 0.0f ? req->speed : 1.0f, 0.25f, 3.0f);
          replay_q_start_ = current_q_;
          replay_phase_t_ = 0.0;
          replay_dwelling_ = false;

          publishReplayStatusLocked();
          res->playing = true;
          res->message = "Replaying " + tours[static_cast<size_t>(replay_vol_idx_)].label;
        });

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
          res->ok = true;
        });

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
      task_.payload_kg = 1.5;
      task_.min_reachability_pct = 80.0;
      publishPreviewLocked();
    }

    // 30 Hz loop: smooth continuous-volume replay animation + 10 Hz TF/JointState heartbeat
    timer_ = this->create_wall_timer(std::chrono::milliseconds(33), [this]() {
      std::lock_guard<std::mutex> lk(state_mtx_);
      if (replay_playing_) {
        stepReplayLocked(0.033);
      } else if (++heartbeat_div_ >= 3) {
        heartbeat_div_ = 0;
        publishTfAndJointsLocked();
      }
    });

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
    if (!replay_playing_) return;
    replay_playing_ = false;
    pub_replay_markers_->publish(buildClearMarkersMsg("world", this->now()));
    publishReplayStatusLocked();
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
    // Refresh live ellipsoid at 10 Hz during replay
    if (++replay_ell_div_ >= 3) {
      replay_ell_div_ = 0;
      pub_markers_->publish(buildWorkspaceMarkersMsg(
          last_analysis_, fk, ell, "world", stamp, workspace_solved_, slice_));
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
                recomputeAndPublishLocked(1400);
              } else {
                publishPreviewLocked();
              }
            }
          });
    }
    im_server_->applyChanges();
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
    pub_markers_->publish(buildWorkspaceMarkersMsg(
        last_analysis_, fk, ell, "world", stamp, workspace_solved_, slice_));

    last_state_msg_.header.stamp = stamp;
    last_state_msg_.workspace_solved = workspace_solved_;
    last_state_msg_.live_collision_free = col.collision_free;
    last_state_msg_.live_colliding_object = col.colliding_object;
    pub_state_->publish(last_state_msg_);
    return col;
  }

  // Instant (< 2 ms) Stage 1 & Stage 2 preview: updates robot, mount, gizmos, obstacles WITHOUT solving workspace
  void publishPreviewLocked() {
    const auto stamp = this->now();
    workspace_solved_ = false;

    std_msgs::msg::String urdf_msg;
    urdf_msg.data = active_robot_->metadata.urdf_xml;
    pub_robot_desc_->publish(urdf_msg);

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
    pub_markers_->publish(buildWorkspaceMarkersMsg(last_analysis_, fk, ell, "world", stamp, false));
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
    last_analysis_.solved_volume = magicreach::solveUsefulWorkspaceVolume(
        last_analysis_.samples, active_robot_->metadata, mount_,
        task_.min_reachability_pct, task_.bubble_shape);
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

    std_msgs::msg::String urdf_msg;
    urdf_msg.data = active_robot_->metadata.urdf_xml;
    pub_robot_desc_->publish(urdf_msg);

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
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_replay_markers_;
  rclcpp::Publisher<magicreach_interfaces::msg::WorkspaceState>::SharedPtr pub_state_;
  rclcpp::Publisher<magicreach_interfaces::msg::SolveProgress>::SharedPtr pub_progress_;
  rclcpp::Publisher<magicreach_interfaces::msg::ReplayStatus>::SharedPtr pub_replay_status_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::unique_ptr<interactive_markers::InteractiveMarkerServer> im_server_;

  rclcpp::Service<magicreach_interfaces::srv::ListRobots>::SharedPtr srv_list_;
  rclcpp::Service<magicreach_interfaces::srv::SelectRobot>::SharedPtr srv_select_;
  rclcpp::Service<magicreach_interfaces::srv::AnalyzeWorkspace>::SharedPtr srv_analyze_;
  rclcpp::Service<magicreach_interfaces::srv::SolveIK>::SharedPtr srv_ik_;
  rclcpp::Service<magicreach_interfaces::srv::OptimizeConfig>::SharedPtr srv_opt_;
  rclcpp::Service<magicreach_interfaces::srv::SetJointState>::SharedPtr srv_joints_;
  rclcpp::Service<magicreach_interfaces::srv::ControlReplay>::SharedPtr srv_replay_;
  rclcpp::Service<magicreach_interfaces::srv::SetSlice>::SharedPtr srv_slice_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr sub_clicked_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace magicreach_ros

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<magicreach_ros::MagicReachWorkspaceNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
