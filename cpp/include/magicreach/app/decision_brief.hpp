#pragma once

#include "magicreach/core/types.hpp"

#include <span>

namespace magicreach {

[[nodiscard]] DecisionBrief buildDecisionBrief(
    const RobotMetadata& robot,
    const WorkspaceAnalysisResult& analysis,
    std::span<const ConfigCandidate> candidates = {});

}  // namespace magicreach
