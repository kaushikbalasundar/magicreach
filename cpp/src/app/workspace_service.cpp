#include "magicreach/app/workspace_service.hpp"

#include "magicreach/app/config_optimizer.hpp"
#include "magicreach/core/axial_spin.hpp"

namespace magicreach {

WorkspaceService::WorkspaceService(
    std::shared_ptr<RobotCatalog> catalog,
    std::shared_ptr<ICollisionChecker> collision)
    : catalog_(std::move(catalog)), collision_(std::move(collision)) {}

std::vector<RobotMetadata> WorkspaceService::listRobots() const {
  return catalog_->listRobots();
}

std::shared_ptr<LoadedRobot> WorkspaceService::getRobot(const std::string& id) const {
  return catalog_->getRobot(id);
}

std::shared_ptr<LoadedRobot> WorkspaceService::registerCustomUrdf(
    const std::string& urdf_xml, const std::string& name) {
  return catalog_->loadCustomUrdf(urdf_xml, name);
}

WorkspaceAnalysisResult WorkspaceService::analyze(
    const std::string& robot_id,
    const MountConfig& mount,
    const TaskConstraints& task,
    const WorkspaceAnalyzeOptions& options) const {
  const auto loaded = catalog_->getRobot(robot_id);
  return analyzeWorkspace(*loaded->model, *loaded->ik_solver, *collision_, mount, task, options);
}

WorkpieceReachResult WorkspaceService::analyzeWorkpiece(
    const std::string& robot_id,
    const MountConfig& mount,
    const TaskConstraints& task,
    const WorkpieceReachSpec& spec) const {
  const auto loaded = catalog_->getRobot(robot_id);
  return analyzeWorkpieceReach(*loaded->model, *loaded->ik_solver, *collision_, mount, task, spec);
}

BasePlacementResult WorkspaceService::computeBasePlacement(
    const std::string& robot_id,
    const MountConfig& current_mount,
    const TaskConstraints& task,
    double grid_extent_m,
    double cell_size_m,
    const WorkpieceReachResult* active_workpiece) const {
  const auto loaded = catalog_->getRobot(robot_id);
  return computeBasePlacementMap(
      *loaded->model, *loaded->ik_solver, *collision_,
      current_mount, task, grid_extent_m, cell_size_m, active_workpiece);
}

IkSolution WorkspaceService::probePose(
    const std::string& robot_id,
    const Vec3& target,
    const MountConfig& mount,
    const TaskConstraints& task,
    const std::optional<Eigen::VectorXd>& seed) const {
  const auto loaded = catalog_->getRobot(robot_id);
  IkRequest req;
  req.target_position = target;
  req.approach = task.approach;
  req.mount = mount;
  req.seed = seed;
  req.obstacles = task.obstacles;
  req.payload_kg = task.payload_kg;
  req.min_clearance_m = task.min_clearance_m;
  req.multi_start = true;
  req.strategy = IkSolveStrategy::Speed;

  auto sol = loaded->ik_solver->solve(req);
  if (sol.success && sol.collision.collision_free) {
    AxialSpinOptions sopt;
    sopt.mount = mount;
    sopt.obstacles = task.obstacles;
    sopt.max_total_span_deg = std::max(580.0, task.required_tool_z_spin_deg * 2.0 + 40.0);
    sopt.step_deg = 24.0;
    sopt.required_angular_speed_deg_s = task.max_angular_speed_deg_s;
    sol.achievable_spin_deg = computeContinuousToolZSpin(
                                  *loaded->model, *loaded->ik_solver, *collision_,
                                  sol.joint_angles, sopt)
                                  .achievable_spin_deg;
  }
  return sol;
}

std::vector<ConfigCandidate> WorkspaceService::optimizeConfigs(
    const std::string& robot_id,
    const MountConfig& current_mount,
    const TaskConstraints& task,
    double baseline_coverage_pct,
    bool include_other_arms) const {
  return envisionConfigurations(
      *catalog_, *collision_, robot_id, current_mount, task,
      baseline_coverage_pct, include_other_arms);
}

}  // namespace magicreach
