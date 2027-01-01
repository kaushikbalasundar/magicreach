#include "magicreach/app/map_exporter.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace magicreach {

std::string exportReachabilityPcd(const WorkspaceAnalysisResult& res) {
  std::ostringstream oss;
  const size_t n = res.samples.size();
  oss << "# .PCD v0.7 - MagicReach reachability map (" << res.robot_name << ")\n"
      << "VERSION 0.7\n"
      << "FIELDS x y z reliability manipulability scaled_manipulability isotropy clearance_m torque_ratio reach_score useful\n"
      << "SIZE 4 4 4 4 4 4 4 4 4 4 4\n"
      << "TYPE F F F F F F F F F F F\n"
      << "COUNT 1 1 1 1 1 1 1 1 1 1 1\n"
      << "WIDTH " << n << "\n"
      << "HEIGHT 1\n"
      << "VIEWPOINT 0 0 0 1 0 0 0\n"
      << "POINTS " << n << "\n"
      << "DATA ascii\n";
  oss << std::fixed << std::setprecision(5);
  for (const auto& s : res.samples) {
    oss << s.position.x() << ' ' << s.position.y() << ' ' << s.position.z() << ' '
        << s.task_reliability << ' ' << s.manipulability << ' ' << s.scaled_manipulability << ' '
        << s.isotropy << ' ' << s.min_clearance_m << ' ' << s.torque_ratio << ' '
        << s.reach_score << ' ' << (s.useful ? 1.0 : 0.0) << '\n';
  }
  return oss.str();
}

std::string exportReachabilityCsv(const WorkspaceAnalysisResult& res) {
  std::ostringstream oss;
  oss << "x,y,z,reliability,manipulability,scaled_manipulability,isotropy,clearance_m,"
         "torque_ratio,joint_margin_rad,joint_penalty,max_linear_speed_ms,max_angular_speed_deg_s,"
         "reach_score,useful,collision_free,torque_feasible,velocity_feasible\n";
  oss << std::fixed << std::setprecision(5);
  for (const auto& s : res.samples) {
    oss << s.position.x() << ',' << s.position.y() << ',' << s.position.z() << ','
        << s.task_reliability << ',' << s.manipulability << ',' << s.scaled_manipulability << ','
        << s.isotropy << ',' << s.min_clearance_m << ',' << s.torque_ratio << ','
        << s.joint_margin << ',' << s.joint_penalty << ',' << s.max_linear_speed_ms << ','
        << s.max_angular_speed_deg_s << ',' << s.reach_score << ','
        << (s.useful ? 1 : 0) << ',' << (s.collision_free ? 1 : 0) << ','
        << (s.torque_feasible ? 1 : 0) << ',' << (s.velocity_feasible ? 1 : 0) << '\n';
  }
  return oss.str();
}

std::string exportMeshPly(
    const TriangleMesh& mesh,
    const std::vector<std::array<float, 3>>& vertex_colors) {
  const bool has_colors = vertex_colors.size() == mesh.vertices.size();
  std::ostringstream oss;
  oss << "ply\n"
      << "format ascii 1.0\n"
      << "comment Exported by MagicReach\n"
      << "element vertex " << mesh.vertices.size() << "\n"
      << "property float x\n"
      << "property float y\n"
      << "property float z\n";
  if (has_colors) {
    oss << "property uchar red\n"
        << "property uchar green\n"
        << "property uchar blue\n";
  }
  oss << "element face " << mesh.triangles.size() << "\n"
      << "property list uchar int vertex_indices\n"
      << "end_header\n";
  oss << std::fixed << std::setprecision(5);
  for (size_t i = 0; i < mesh.vertices.size(); ++i) {
    const auto& v = mesh.vertices[i];
    oss << v.x() << ' ' << v.y() << ' ' << v.z();
    if (has_colors) {
      const auto& c = vertex_colors[i];
      const int r = static_cast<int>(std::round(std::clamp(c[0], 0.0f, 1.0f) * 255.0f));
      const int g = static_cast<int>(std::round(std::clamp(c[1], 0.0f, 1.0f) * 255.0f));
      const int b = static_cast<int>(std::round(std::clamp(c[2], 0.0f, 1.0f) * 255.0f));
      oss << ' ' << r << ' ' << g << ' ' << b;
    }
    oss << '\n';
  }
  for (const auto& t : mesh.triangles) {
    oss << "3 " << t[0] << ' ' << t[1] << ' ' << t[2] << '\n';
  }
  return oss.str();
}

}  // namespace magicreach
