#include "magicreach/app/robot_catalog.hpp"
#include "magicreach/app/workspace_service.hpp"
#include "magicreach/backends/coal_collision.hpp"
#include "magicreach/backends/pinocchio_model.hpp"
#include "magicreach_ros/ros_conversions.hpp"
#include "magicreach_ros/visualization_builders.hpp"

#include "magicreach_interfaces/srv/analyze_workspace.hpp"
#include "magicreach_interfaces/srv/list_robots.hpp"
#include "magicreach_interfaces/srv/optimize_config.hpp"
#include "magicreach_interfaces/srv/select_robot.hpp"
#include "magicreach_interfaces/srv/set_joint_state.hpp"
#include "magicreach_interfaces/srv/solve_ik.hpp"

#include <geometry_msgs/msg/point_stamped.hpp>
#include <interactive_markers/interactive_marker_server.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <visualization_msgs/msg/marker_array.hpp>

#include <chrono>
#include <memory>
#include <mutex>
#include <string>

namespace magicreach_ros {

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
    pub_state_ = this->create_publisher<magicreach_interfaces::msg::WorkspaceState>("/magicreach/state", latched_qos);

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
            if (!req->urdf_xml.empty()) {
              active_robot_ = service_->registerCustomUrdf(req->urdf_xml, req->custom_name);
            } else {
              active_robot_ = service_->getRobot(req->robot_id);
            }
            mount_ = magicreach::MountConfig{};
            current_q_ = active_robot_->model->homeAngles();
            recomputeAndPublishLocked(1400);
            res->ok = true;
            res->message = "Loaded " + active_robot_->metadata.name;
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
            mount_ = fromMsg(req->mount);
            task_ = fromMsg(req->task);
            const int samples = req->sample_count > 100 ? req->sample_count : 1400;
            recomputeAndPublishLocked(samples);
            res->ok = true;
            res->message = "Analysis complete";
            res->state = last_state_msg_;
          } catch (const std::exception& e) {
            res->ok = false;
            res->message = e.what();
          }
        });

    srv_ik_ = this->create_service<magicreach_interfaces::srv::SolveIK>(
        "/magicreach/solve_ik",
        [this](const std::shared_ptr<magicreach_interfaces::srv::SolveIK::Request> req,
               std::shared_ptr<magicreach_interfaces::srv::SolveIK::Response> res) {
          std::lock_guard<std::mutex> lk(state_mtx_);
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

    // Native zenoh-ros-web Publish Point tool -> Click-to-IK
    sub_clicked_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
        "/clicked_point", 10,
        [this](const geometry_msgs::msg::PointStamped::SharedPtr msg) {
          std::lock_guard<std::mutex> lk(state_mtx_);
          const magicreach::Vec3 target(msg->point.x, msg->point.y, msg->point.z);
          const auto sol = service_->probePose(
              active_robot_->metadata.id, target, mount_, task_, current_q_);
          if (sol.success) {
            current_q_ = sol.joint_angles;
            publishLivePoseLocked();
          }
        });

    // Initialize default robot & publish initial workspace
    {
      std::lock_guard<std::mutex> lk(state_mtx_);
      active_robot_ = service_->getRobot(this->get_parameter("default_arm").as_string());
      current_q_ = active_robot_->model->homeAngles();
      task_.approach.mode = magicreach::ApproachMode::Any;
      task_.payload_kg = 1.5;
      task_.min_reachability_pct = 80.0;
      recomputeAndPublishLocked(1400);
    }

    // 10 Hz TF + JointState heartbeat so late-joining zenoh-ros-web & RViz2 clients render immediately
    timer_ = this->create_wall_timer(std::chrono::milliseconds(100), [this]() {
      std::lock_guard<std::mutex> lk(state_mtx_);
      publishTfAndJointsLocked();
    });

    RCLCPP_INFO(this->get_logger(),
                "MagicReach C++20 ROS 2 Lyrical node ready (Pinocchio + TRAC-IK + Coal over rmw_zenoh_cpp). Active arm: %s",
                active_robot_->metadata.name.c_str());
  }

 private:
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
              recomputeAndPublishLocked(1200);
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
    pub_markers_->publish(buildWorkspaceMarkersMsg(last_analysis_, fk, ell, "world", stamp));

    last_state_msg_.header.stamp = stamp;
    last_state_msg_.live_collision_free = col.collision_free;
    last_state_msg_.live_colliding_object = col.colliding_object;
    pub_state_->publish(last_state_msg_);
    return col;
  }

  void recomputeAndPublishLocked(int sample_count) {
    const auto stamp = this->now();

    std_msgs::msg::String urdf_msg;
    urdf_msg.data = active_robot_->metadata.urdf_xml;
    pub_robot_desc_->publish(urdf_msg);

    magicreach::WorkspaceAnalyzeOptions opts;
    opts.sample_count = sample_count;
    last_analysis_ = service_->analyze(active_robot_->metadata.id, mount_, task_, opts);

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

    const auto fk = active_robot_->model->computeForwardKinematics(current_q_, mount_);
    const auto ell = active_robot_->model->computeManipulability(fk);
    const auto col = collision_->checkAllCollisions(fk, task_.obstacles);

    publishTfAndJointsLocked();
    pub_cloud_->publish(buildWorkspaceCloudMsg(last_analysis_, "world", stamp));
    pub_markers_->publish(buildWorkspaceMarkersMsg(last_analysis_, fk, ell, "world", stamp));
    syncInteractiveObstaclesLocked();

    last_state_msg_ = toStateMsg(
        last_analysis_, active_robot_->metadata, active_robot_->model.get(), col, stamp);
    pub_state_->publish(last_state_msg_);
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

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_robot_desc_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_joint_states_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_cloud_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_markers_;
  rclcpp::Publisher<magicreach_interfaces::msg::WorkspaceState>::SharedPtr pub_state_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::unique_ptr<interactive_markers::InteractiveMarkerServer> im_server_;

  rclcpp::Service<magicreach_interfaces::srv::ListRobots>::SharedPtr srv_list_;
  rclcpp::Service<magicreach_interfaces::srv::SelectRobot>::SharedPtr srv_select_;
  rclcpp::Service<magicreach_interfaces::srv::AnalyzeWorkspace>::SharedPtr srv_analyze_;
  rclcpp::Service<magicreach_interfaces::srv::SolveIK>::SharedPtr srv_ik_;
  rclcpp::Service<magicreach_interfaces::srv::OptimizeConfig>::SharedPtr srv_opt_;
  rclcpp::Service<magicreach_interfaces::srv::SetJointState>::SharedPtr srv_joints_;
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
