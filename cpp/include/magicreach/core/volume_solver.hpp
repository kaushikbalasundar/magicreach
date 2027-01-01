#pragma once

#include "magicreach/core/ports.hpp"

namespace magicreach {

/**
 * Solves the 0-100% feasible task-space volume for all 5 bubble shapes
 * (Freeform Surface Nets Iso-Surface, Sphere, Ellipsoid, Cylinder, Cuboid)
 * and extracts a smooth 3D TriangleMesh for RViz / zenoh-ros-web MarkerArray.
 */
[[nodiscard]] SolvedWorkspaceVolume solveUsefulWorkspaceVolume(
    std::span<const WorkspaceSample> samples,
    const RobotMetadata& robot,
    const MountConfig& mount,
    double threshold_pct,
    BubbleShape active_shape);

[[nodiscard]] TriangleMesh buildFreeformIsoSurface(
    std::span<const WorkspaceSample> samples,
    double threshold_pct,
    const MountConfig* mount = nullptr,
    double base_keepout_r = 0.0,
    double base_keepout_h = 0.0);

}  // namespace magicreach
