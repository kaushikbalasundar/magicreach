#pragma once

#include "magicreach/core/base_placement.hpp"
#include "magicreach/core/types.hpp"
#include "magicreach/core/workpiece_reach.hpp"
#include <nlohmann/json.hpp>

namespace magicreach {

nlohmann::json toJson(const RobotMetadata& r);
nlohmann::json toJson(const MountConfig& m);
nlohmann::json toJson(const TaskConstraints& t);
nlohmann::json toJson(const SolvedBubble& b);
nlohmann::json toJson(const IkSolution& sol);
nlohmann::json toJson(const WorkspaceAnalysisResult& res);
nlohmann::json toJson(const ConfigCandidate& c);
nlohmann::json toJson(const WorkpieceReachResult& wp);
nlohmann::json toJson(const BasePlacementResult& bp);

MountConfig mountFromJson(const nlohmann::json& j);
TaskConstraints taskFromJson(const nlohmann::json& j);

}  // namespace magicreach
