#include "magicreach/app/json_codec.hpp"
#include "magicreach/app/robot_catalog.hpp"
#include "magicreach/app/workspace_service.hpp"
#include "magicreach/backends/coal_collision.hpp"

#include <iostream>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

namespace {

magicreach::Vec3 parseVec3(const std::string& s, const magicreach::Vec3& fallback) {
  std::stringstream ss(s);
  std::string item;
  std::vector<double> vals;
  while (std::getline(ss, item, ',')) {
    try {
      vals.push_back(std::stod(item));
    } catch (...) {
      return fallback;
    }
  }
  return vals.size() == 3 ? magicreach::Vec3(vals[0], vals[1], vals[2]) : fallback;
}

void printHelp() {
  std::cout
      << "magicreach_cli — Native C++20 Kinematic Workspace Analyzer (Pinocchio + TRAC-IK + Coal)\n\n"
      << "Commands:\n"
      << "  list-arms                          List all 12 built-in arms\n"
      << "  analyze [options]                  Run workspace analysis (Monte Carlo or --single-branch BFS)\n"
      << "  check-pose --target x,y,z          Solve TRAC-IK + Coal collision + Pinocchio torque + velocity\n"
      << "  optimize-config [options]          Rank mount presets and alternative arms\n\n"
      << "Options:\n"
      << "  --arm <id>                         Robot ID (default: kuka-lbr-med-7)\n"
      << "  --approach <mode>                  any|top-down|bottom-up|horizontal-x|horizontal-neg-x|horizontal-y|horizontal-neg-y|custom\n"
      << "  --max-tilt <deg>                   Approach cone half-angle (default: 35)\n"
      << "  --tool-rz <deg>                    Required continuous Tool-Z spin ±deg\n"
      << "  --payload <kg>                     TCP payload mass in kg\n"
      << "  --single-branch                    Enable 6-connected Single-Branch BFS continuous solver\n"
      << "  --linear-speed <m/s>               Required guaranteed linear TCP speed\n"
      << "  --angular-speed <deg/s>            Required guaranteed rotational TCP speed\n"
      << "  --samples <n>                      Sample count (default: 1500)\n"
      << "  --target <x,y,z>                   Target 3D point for check-pose\n"
      << "  --brief                            Print concise human-readable Decision Brief\n";
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    printHelp();
    return 0;
  }
  const std::string cmd = argv[1];
  if (cmd == "--help" || cmd == "-h" || cmd == "help") {
    printHelp();
    return 0;
  }

  std::unordered_map<std::string, std::string> flags;
  for (int i = 2; i < argc; ++i) {
    std::string a = argv[i];
    if (a.rfind("--", 0) == 0) {
      std::string key = a.substr(2);
      if (i + 1 < argc && std::string(argv[i + 1]).rfind("--", 0) != 0) {
        flags[key] = argv[++i];
      } else {
        flags[key] = "true";
      }
    }
  }

  try {
    auto collision = std::make_shared<magicreach::CoalCollisionChecker>();
    auto catalog = std::make_shared<magicreach::RobotCatalog>(
        magicreach::RobotCatalog::findDefaultUrdfDir(), collision);
    magicreach::WorkspaceService svc(catalog, collision);

    if (cmd == "list-arms") {
      nlohmann::json arr = nlohmann::json::array();
      for (const auto& r : svc.listRobots()) arr.push_back(magicreach::toJson(r));
      std::cout << nlohmann::json({{"count", arr.size()}, {"arms", arr}}).dump(2) << "\n";
      return 0;
    }

    const std::string arm_id = flags.contains("arm") ? flags["arm"] : "kuka-lbr-med-7";
    magicreach::MountConfig mount;
    magicreach::TaskConstraints task;
    if (flags.contains("approach")) {
      task.approach.mode = magicreach::approachModeFromString(flags["approach"]);
      if (auto ax = task.approach.targetAxis()) task.approach.axis = *ax;
    }
    if (flags.contains("max-tilt")) task.approach.max_tilt_deg = std::stod(flags["max-tilt"]);
    if (flags.contains("payload")) task.payload_kg = std::stod(flags["payload"]);
    if (flags.contains("tool-rz")) task.required_tool_z_spin_deg = std::stod(flags["tool-rz"]);
    if (flags.contains("single-branch")) task.enforce_single_branch = true;
    if (flags.contains("linear-speed")) task.max_linear_speed_ms = std::stod(flags["linear-speed"]);
    if (flags.contains("angular-speed")) task.max_angular_speed_deg_s = std::stod(flags["angular-speed"]);
    if (flags.contains("center")) task.target_zone.center = parseVec3(flags["center"], task.target_zone.center);
    if (flags.contains("size")) task.target_zone.size = parseVec3(flags["size"], task.target_zone.size);

    if (cmd == "check-pose") {
      const auto target = flags.contains("target")
                              ? parseVec3(flags["target"], task.target_zone.center)
                              : task.target_zone.center;
      const auto sol = svc.probePose(arm_id, target, mount, task);
      std::cout << magicreach::toJson(sol).dump(2) << "\n";
      return 0;
    }

    if (cmd == "analyze") {
      magicreach::WorkspaceAnalyzeOptions opts;
      if (flags.contains("samples")) opts.sample_count = std::stoi(flags["samples"]);
      const auto res = svc.analyze(arm_id, mount, task, opts);
      if (flags.contains("brief")) {
        std::cout << res.brief.plain_text << "\n";
      } else {
        std::cout << magicreach::toJson(res).dump(2) << "\n";
      }
      return 0;
    }

    if (cmd == "optimize-config") {
      magicreach::WorkspaceAnalyzeOptions fast;
      fast.fast_target_only = true;
      fast.target_grid_dims = {3, 3, 2};
      const auto base = svc.analyze(arm_id, mount, task, fast);
      const auto cands = svc.optimizeConfigs(
          arm_id, mount, task, base.metrics.target_coverage_pct, !flags.contains("no-arm-compare"));
      nlohmann::json arr = nlohmann::json::array();
      for (const auto& c : cands) arr.push_back(magicreach::toJson(c));
      std::cout << nlohmann::json({{"baselineCoveragePct", base.metrics.target_coverage_pct},
                                   {"candidates", arr}})
                       .dump(2)
                << "\n";
      return 0;
    }

    std::cerr << nlohmann::json({{"error", "Unknown command: " + cmd}}).dump() << "\n";
    return 1;
  } catch (const std::exception& e) {
    std::cerr << nlohmann::json({{"error", e.what()}}).dump() << "\n";
    return 1;
  }
}
