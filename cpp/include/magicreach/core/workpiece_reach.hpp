#pragma once

#include "magicreach/core/ports.hpp"
#include "magicreach/core/types.hpp"

#include <array>
#include <string>
#include <vector>

namespace magicreach {

struct WorkpieceMesh {
  std::string name;
  std::vector<Vec3> vertices;
  std::vector<std::array<uint32_t, 3>> triangles;
};

struct WorkpieceTargetResult {
  Vec3 position{Vec3::Zero()};
  Vec3 normal{Vec3::UnitZ()};
  bool reachable{false};
  bool feasible{false};
  double reach_score{0.0};
  double clearance_m{1.0};
  double manipulability{0.0};
  Eigen::VectorXd joint_angles;
  std::string failure_reason;
};

struct WorkpieceReachSpec {
  std::string preset_id{"curved-panel"};  // curved-panel | l-bracket | dome
  std::string custom_mesh_bytes;
  std::string filename;
  Vec3 position{0.48, 0.0, 0.26};
  Vec3 rpy{0.0, 0.0, 0.0};
  double scale{1.0};
  int target_count{140};
};

struct WorkpieceReachResult {
  WorkpieceMesh transformed_mesh;
  std::vector<std::array<float, 3>> vertex_colors;  // RGB in [0, 1]
  std::vector<double> vertex_scores;                // [0, 1]
  std::vector<WorkpieceTargetResult> targets;
  int target_count{0};
  int reachable_count{0};
  int feasible_count{0};
  double coverage_pct{0.0};
  double mean_reach_score{0.0};
  double mean_clearance_m{1.0};
  int compute_time_ms{0};
  std::string note;
};

/** Procedural CAD workpiece presets with outward surface normals (~300–600 triangles). */
[[nodiscard]] WorkpieceMesh buildWorkpiecePreset(const std::string& preset_id);

/**
 * Parses Binary STL, ASCII STL, or Wavefront OBJ bytes into a centered triangle mesh.
 * Auto-scales millimeter-scale meshes (max_extent > 5.0) by 0.001 so they match ROS meters.
 */
[[nodiscard]] WorkpieceMesh parseWorkpieceMesh(
    const std::string& bytes, const std::string& filename, std::string* note_out = nullptr);

/** Maps normalized reach score in [0, 1] to a vivid perceptual heatmap RGB (red -> amber -> emerald/cyan). */
[[nodiscard]] std::array<float, 3> reachScoreToRgb(double score, bool reachable);

/**
 * Multi-threaded surface reach study inspired by ros-industrial/reach & reach_ros2.
 * Samples area-weighted points + outward normals on the workpiece, enforces approach opposing
 * the normal (-n_i), checks Coal clearance + Pinocchio torque + manipulability, and projects
 * scores onto mesh vertices via inverse-distance weighting (k=6 nearest targets).
 */
[[nodiscard]] WorkpieceReachResult analyzeWorkpieceReach(
    const IKinematicsModel& model,
    const IIkSolver& ik_solver,
    const ICollisionChecker& collision,
    const MountConfig& mount,
    const TaskConstraints& task,
    const WorkpieceReachSpec& spec);

}  // namespace magicreach
