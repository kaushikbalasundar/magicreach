#pragma once

#include "magicreach/app/robot_catalog.hpp"
#include "magicreach/core/workspace_sampler.hpp"

namespace magicreach {

/**
 * Application-layer use-case facade shared by magicreach_cli and magicreach_ros.
 */
class WorkspaceService {
 public:
  WorkspaceService(std::shared_ptr<RobotCatalog> catalog,
                   std::shared_ptr<ICollisionChecker> collision);

  [[nodiscard]] std::vector<RobotMetadata> listRobots() const;
  [[nodiscard]] std::shared_ptr<LoadedRobot> getRobot(const std::string& id) const;
  [[nodiscard]] std::shared_ptr<LoadedRobot> registerCustomUrdf(
      const std::string& urdf_xml, const std::string& name);

  [[nodiscard]] WorkspaceAnalysisResult analyze(
      const std::string& robot_id,
      const MountConfig& mount,
      const TaskConstraints& task,
      const WorkspaceAnalyzeOptions& options = {}) const;

  [[nodiscard]] IkSolution probePose(
      const std::string& robot_id,
      const Vec3& target,
      const MountConfig& mount,
      const TaskConstraints& task,
      const std::optional<Eigen::VectorXd>& seed = std::nullopt) const;

  [[nodiscard]] std::vector<ConfigCandidate> optimizeConfigs(
      const std::string& robot_id,
      const MountConfig& current_mount,
      const TaskConstraints& task,
      double baseline_coverage_pct,
      bool include_other_arms = true) const;

  [[nodiscard]] std::shared_ptr<ICollisionChecker> collisionChecker() const {
    return collision_;
  }

 private:
  std::shared_ptr<RobotCatalog> catalog_;
  std::shared_ptr<ICollisionChecker> collision_;
};

}  // namespace magicreach
