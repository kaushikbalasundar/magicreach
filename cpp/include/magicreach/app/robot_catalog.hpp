#pragma once

#include "magicreach/core/ports.hpp"

#include <filesystem>
#include <unordered_map>

namespace magicreach {

struct LoadedRobot {
  RobotMetadata metadata;
  std::shared_ptr<IKinematicsModel> model;
  std::shared_ptr<IIkSolver> ik_solver;
};

/**
 * Loads the official 12-arm URDF catalog from disk (public/urdfs/catalog.json)
 * and builds Pinocchio + TRAC-IK instances on demand (also supports custom URDF XML).
 */
class RobotCatalog {
 public:
  explicit RobotCatalog(
      std::filesystem::path urdf_dir,
      std::shared_ptr<ICollisionChecker> collision_checker);

  [[nodiscard]] std::vector<RobotMetadata> listRobots() const;
  [[nodiscard]] std::shared_ptr<LoadedRobot> getRobot(const std::string& id) const;
  [[nodiscard]] std::shared_ptr<LoadedRobot> loadCustomUrdf(
      const std::string& urdf_xml, const std::string& custom_name);

  [[nodiscard]] static std::filesystem::path findDefaultUrdfDir();

 private:
  std::filesystem::path urdf_dir_;
  std::shared_ptr<ICollisionChecker> collision_;
  std::vector<RobotMetadata> catalog_order_;
  mutable std::unordered_map<std::string, RobotMetadata> meta_by_id_;
  mutable std::unordered_map<std::string, std::shared_ptr<LoadedRobot>> cache_;
};

}  // namespace magicreach
