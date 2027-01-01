#pragma once

#include "magicreach/core/ports.hpp"
#include "magicreach_interfaces/msg/config_candidate.hpp"
#include "magicreach_interfaces/msg/mount_config.hpp"
#include "magicreach_interfaces/msg/robot_info.hpp"
#include "magicreach_interfaces/msg/solved_bubble.hpp"
#include "magicreach_interfaces/msg/task_constraints.hpp"
#include "magicreach_interfaces/msg/workspace_metrics.hpp"
#include "magicreach_interfaces/msg/workspace_state.hpp"
#include "magicreach_interfaces/srv/solve_ik.hpp"

#include <rclcpp/time.hpp>

namespace magicreach_ros {

magicreach_interfaces::msg::RobotInfo toMsg(const magicreach::RobotMetadata& meta,
                                            const magicreach::IKinematicsModel* model = nullptr);
magicreach_interfaces::msg::MountConfig toMsg(const magicreach::MountConfig& m);
magicreach_interfaces::msg::TaskConstraints toMsg(const magicreach::TaskConstraints& t);
magicreach_interfaces::msg::SolvedBubble toMsg(const magicreach::SolvedBubble& b);
magicreach_interfaces::msg::WorkspaceMetrics toMsg(const magicreach::WorkspaceMetrics& m,
                                                   int compute_time_ms);
magicreach_interfaces::msg::ConfigCandidate toMsg(const magicreach::ConfigCandidate& c);
magicreach_interfaces::msg::WorkspaceState toStateMsg(
    const magicreach::WorkspaceAnalysisResult& res,
    const magicreach::RobotMetadata& meta,
    const magicreach::IKinematicsModel* model,
    const magicreach::CollisionResult& live_collision,
    bool workspace_solved,
    const rclcpp::Time& stamp);

void fillSolveIkResponse(const magicreach::IkSolution& sol,
                         magicreach_interfaces::srv::SolveIK::Response& resp);

magicreach::MountConfig fromMsg(const magicreach_interfaces::msg::MountConfig& m);
magicreach::TaskConstraints fromMsg(const magicreach_interfaces::msg::TaskConstraints& t);

}  // namespace magicreach_ros
