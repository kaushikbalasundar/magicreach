#pragma once

#include "magicreach/core/types.hpp"
#include <nlohmann/json.hpp>

namespace magicreach {

nlohmann::json toJson(const RobotMetadata& r);
nlohmann::json toJson(const MountConfig& m);
nlohmann::json toJson(const TaskConstraints& t);
nlohmann::json toJson(const SolvedBubble& b);
nlohmann::json toJson(const IkSolution& sol);
nlohmann::json toJson(const WorkspaceAnalysisResult& res);
nlohmann::json toJson(const ConfigCandidate& c);

MountConfig mountFromJson(const nlohmann::json& j);
TaskConstraints taskFromJson(const nlohmann::json& j);

}  // namespace magicreach
