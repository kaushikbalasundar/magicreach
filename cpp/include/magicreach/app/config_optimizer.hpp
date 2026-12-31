#pragma once

#include "magicreach/app/robot_catalog.hpp"

namespace magicreach {

[[nodiscard]] std::vector<ConfigCandidate> envisionConfigurations(
    const RobotCatalog& catalog,
    const ICollisionChecker& collision,
    const std::string& current_robot_id,
    const MountConfig& current_mount,
    const TaskConstraints& task,
    double baseline_coverage_pct,
    bool include_other_arms = true);

}  // namespace magicreach
