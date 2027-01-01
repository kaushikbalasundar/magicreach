#include "magicreach/app/config_optimizer.hpp"
#include "magicreach/core/workspace_sampler.hpp"

#include <algorithm>
#include <cmath>

namespace magicreach {

std::vector<ConfigCandidate> envisionConfigurations(
    const RobotCatalog& catalog,
    const ICollisionChecker& collision,
    const std::string& current_robot_id,
    const MountConfig& current_mount,
    const TaskConstraints& task,
    double baseline_coverage_pct,
    bool include_other_arms) {
  std::vector<ConfigCandidate> candidates;

  const auto cur = catalog.getRobot(current_robot_id);
  TaskConstraints eval_task = task;
  if (eval_task.target_zone.shape == "none" || eval_task.target_zone.shape.empty()) {
    const double R = std::max(0.35, cur->metadata.max_reach_m);
    eval_task.target_zone.shape = "box";
    eval_task.target_zone.center = Vec3(R * 0.50, 0.0, R * 0.30);
    eval_task.target_zone.size = Vec3(R * 0.45, R * 0.45, R * 0.25);
    eval_task.target_zone.rpy = Vec3::Zero();
  }

  const auto& tc = eval_task.target_zone.center;
  const std::vector<std::tuple<std::string, std::string, MountConfig>> presets = {
      {"tabletop", "Standard Tabletop", current_mount},
      {"pedestal", "Elevated Pedestal (+25 cm)",
       MountConfig{"pedestal", "Pedestal (+25cm)", Vec3(0.0, 0.0, 0.25), Vec3::Zero(), current_mount.tcp_offset, current_mount.tcp_rpy}},
      {"ceiling", "Ceiling Inverted Mount",
       MountConfig{"ceiling", "Ceiling Inverted", Vec3(tc.x() * 0.65, tc.y(), 0.85), Vec3(kPi, 0.0, 0.0), current_mount.tcp_offset, current_mount.tcp_rpy}},
      {"wall", "Side Wall Mount (90°)",
       MountConfig{"wall", "Wall Mount", Vec3(-0.08, tc.y(), 0.42), Vec3(0.0, 90.0 * kDeg2Rad, 0.0), current_mount.tcp_offset, current_mount.tcp_rpy}},
      {"tilted", "35° Tilted Base",
       MountConfig{"tilted", "35° Tilted", Vec3(0.0, 0.0, 0.18), Vec3(0.0, 35.0 * kDeg2Rad, 0.0), current_mount.tcp_offset, current_mount.tcp_rpy}},
  };

  WorkspaceAnalyzeOptions fast_opts;
  fast_opts.fast_target_only = true;
  fast_opts.target_grid_dims = {3, 3, 2};

  for (const auto& [pid, title, m] : presets) {
    const auto res = analyzeWorkspace(*cur->model, *cur->ik_solver, collision, m, eval_task, fast_opts);
    const double score = res.metrics.target_coverage_pct * 0.72 +
                         res.metrics.mean_manipulability_norm * 20.0 +
                         std::max(0.0, 100.0 - res.metrics.max_torque_utilization_pct) * 0.08;
    candidates.push_back(ConfigCandidate{
        cur->metadata.id + "-" + pid,
        title,
        cur->metadata.name + " · " + m.label,
        res.metrics.bottlenecks.empty() ? "" : res.metrics.bottlenecks.front(),
        cur->metadata.id,
        cur->metadata.name,
        cur->metadata.category,
        m,
        score,
        res.metrics.target_coverage_pct,
        res.metrics.target_coverage_pct - baseline_coverage_pct,
        res.metrics.mean_manipulability_norm,
        res.metrics.mean_isotropy,
        res.metrics.max_torque_utilization_pct,
        res.metrics.useful_volume_liters,
        true,
        res.metrics.verdict,
    });
  }

  if (include_other_arms) {
    for (const auto& meta : catalog.listRobots()) {
      if (meta.id == current_robot_id) continue;
      const auto other = catalog.getRobot(meta.id);
      const auto res = analyzeWorkspace(*other->model, *other->ik_solver, collision, current_mount, eval_task, fast_opts);
      const double score = res.metrics.target_coverage_pct * 0.72 +
                           res.metrics.mean_manipulability_norm * 20.0 +
                           std::max(0.0, 100.0 - res.metrics.max_torque_utilization_pct) * 0.08;
      candidates.push_back(ConfigCandidate{
          meta.id + "-current-mount",
          meta.name + " (" + current_mount.label + ")",
          std::to_string(meta.dof) + " DOF · " + std::to_string(static_cast<int>(meta.max_reach_m * 1000)) + " mm",
          res.metrics.bottlenecks.empty() ? "" : res.metrics.bottlenecks.front(),
          meta.id,
          meta.name,
          meta.category,
          current_mount,
          score,
          res.metrics.target_coverage_pct,
          res.metrics.target_coverage_pct - baseline_coverage_pct,
          res.metrics.mean_manipulability_norm,
          res.metrics.mean_isotropy,
          res.metrics.max_torque_utilization_pct,
          res.metrics.useful_volume_liters,
          false,
          res.metrics.verdict,
      });
    }
  }

  std::sort(candidates.begin(), candidates.end(),
            [](const ConfigCandidate& a, const ConfigCandidate& b) { return a.score > b.score; });
  return candidates;
}

}  // namespace magicreach
