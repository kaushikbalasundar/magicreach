#pragma once

#include "magicreach/core/types.hpp"

#include <array>
#include <string>
#include <vector>

namespace magicreach {

/** Exports workspace samples as a valid PCL v0.7 ASCII .pcd file (per DLR-MO/reachability_map). */
[[nodiscard]] std::string exportReachabilityPcd(const WorkspaceAnalysisResult& res);

/** Exports workspace samples and all evaluator metrics as RFC-4180 CSV. */
[[nodiscard]] std::string exportReachabilityCsv(const WorkspaceAnalysisResult& res);

/** Exports an iso-surface or workpiece triangle mesh as standard ASCII .ply (with optional RGB). */
[[nodiscard]] std::string exportMeshPly(
    const TriangleMesh& mesh,
    const std::vector<std::array<float, 3>>& vertex_colors = {});

}  // namespace magicreach
