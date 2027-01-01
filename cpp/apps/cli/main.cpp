#include "magicreach/app/json_codec.hpp"
#include "magicreach/app/map_exporter.hpp"
#include "magicreach/app/robot_catalog.hpp"
#include "magicreach/app/workspace_service.hpp"
#include "magicreach/backends/coal_collision.hpp"

#include <algorithm>
#include <fstream>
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

std::string readFile(const std::string& path) {
  std::ifstream in(path);
  if (!in.is_open()) {
    throw std::runtime_error("Failed to open file: " + path);
  }
  std::ostringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

void applyMountPreset(magicreach::MountConfig& mount, const std::string& preset) {
  mount.type = preset;
  if (preset == "tabletop") {
    mount.label = "Tabletop";
    mount.base_position = {0.0, 0.0, 0.0};
    mount.base_rpy = {0.0, 0.0, 0.0};
  } else if (preset == "pedestal") {
    mount.label = "Pedestal (+25cm)";
    mount.base_position = {0.0, 0.0, 0.25};
    mount.base_rpy = {0.0, 0.0, 0.0};
  } else if (preset == "ceiling") {
    mount.label = "Ceiling Inverted";
    mount.base_position = {0.25, 0.0, 0.85};
    mount.base_rpy = {magicreach::kPi, 0.0, 0.0};
  } else if (preset == "wall") {
    mount.label = "Wall Mount";
    mount.base_position = {-0.08, 0.0, 0.42};
    mount.base_rpy = {0.0, magicreach::kPi * 0.5, 0.0};
  } else if (preset == "tilted") {
    mount.label = "35° Tilted";
    mount.base_position = {0.0, 0.0, 0.18};
    mount.base_rpy = {0.0, 35.0 * magicreach::kDeg2Rad, 0.0};
  }
}

nlohmann::json buildAgentSchema() {
  return {
      {"name", "MagicReach"},
      {"version", "0.3.0"},
      {"purpose",
       "Deterministic C++20 kinematic reachability, manipulability, payload/gravity-torque, "
       "velocity-polytope, collision, and SO(3) inscribed-volume analyzer backed by Pinocchio 4.1, "
       "TRAC-IK 2.2, and Coal 3.0. Exposed as a native CLI, ROS 2 Lyrical node (rmw_zenoh_cpp), "
       "and zenoh-ros-web 3D studio."},
      {"useWhen", nlohmann::json::array({
          "Gating whether a robot arm + mount + tool can feasibly execute a task before planning",
          "Comparing multiple arms or mounts (tabletop, pedestal, ceiling, wall, tilted)",
          "Finding the largest arbitrarily oriented SO(3) sphere, ellipsoid, cylinder, or cuboid inside the feasible workspace",
          "Checking payload gravity-torque limits, 6-DOF SVD singularities, and continuous Tool-Z spin (Rz)",
          "Enforcing isotropic linear/angular TCP speeds and continuous 1-Branch joint continuity",
          "Validating custom URDFs and generating shareable browser links for human review"
      })},
      {"notFor", nlohmann::json::array({
          "Time-optimal dynamic trajectory generation or online MPC/servo control (use MoveIt 2 / Pinocchio OCP after gating with MagicReach)"
      })},
      {"conventions", {
          {"worldFrame", "Right-handed ROS Z-up (+X forward, +Y left, +Z up)"},
          {"lengthUnit", "meters (m)"},
          {"angleUnit", "radians in URDF/joint/RPY fields; degrees where suffixed Deg/deg"},
          {"massUnit", "kg"},
          {"torqueUnit", "N*m"},
          {"toolAxis", "Local +Z of tool0 after mount.tcpOffset and mount.tcpRpy"},
          {"volumeUnit", "liters (L)"}
      }},
      {"decisionThresholds", {
          {"optimal", "targetCoveragePct >= 88% (when target zone active) or usefulVolumeLiters > 0"},
          {"viable", "65% <= targetCoveragePct < 88% — run optimize-config before committing"},
          {"marginal", "30% <= targetCoveragePct < 65% — mount or arm change strongly recommended"},
          {"infeasible", "0 L feasible or targetCoveragePct < 30% — inspect metrics.bottlenecks"},
          {"torqueWarningPct", 85.0},
          {"isotropyWarning", 0.15}
      }},
      {"cliCommands", {
          {"schema", "Print this self-describing JSON manifest for AI agents"},
          {"list-arms", "List all 12 built-in arms (industrial, medical, hobbyist) with DOF, reach, payload"},
          {"validate-urdf --urdf <path>", "Parse custom .urdf, run Pinocchio + Coal self-collision check at home pose"},
          {"analyze [options]", "Compute feasible workspace, SO(3) inscribed shapes (with axes), torque/velocity metrics, and Decision Brief"},
          {"check-pose --target x,y,z [options]", "Solve single-pose TRAC-IK + Coal collision + Pinocchio torque + velocity + Tool-Z spin"},
          {"optimize-config [options]", "Rank mount presets and alternative arms for a task"},
          {"compare-arms [--category all|industrial|medical|hobbyist] [options]", "Benchmark catalog arms against a task"},
          {"reach-study [--preset curved-panel|l-bracket|dome | --mesh <stl|obj>] [options]", "Evaluate workpiece surface reach heatmap (ros-industrial/reach style)"},
          {"base-placement [options]", "Compute RM4D-inspired Inverse Reachability Map (IRM) & optimal floor base pose"},
          {"export-urdf --arm <id>", "Print raw URDF XML to stdout for MoveIt 2 / Gazebo / Isaac Sim"}
      }},
      {"cliFlags", {
          {"--arm <id>", "Robot ID from list-arms (default: kuka-lbr-med-7)"},
          {"--urdf <path>", "Path to custom .urdf file (overrides --arm)"},
          {"--mount <preset>", "tabletop|pedestal|ceiling|wall|tilted"},
          {"--base-pos <x,y,z>", "Robot base position in world frame (m)"},
          {"--base-rpy <r,p,y>", "Robot base orientation RPY (rad)"},
          {"--tcp-z <m>", "Axial TCP extension along tool0 +Z (m)"},
          {"--approach <mode>", "any|top-down|bottom-up|horizontal-x|horizontal-neg-x|horizontal-y|horizontal-neg-y|custom"},
          {"--max-tilt <deg>", "Approach cone half-angle (default: 35)"},
          {"--tool-rz <deg>", "Required continuous Tool-Z axial spin ±deg"},
          {"--payload <kg>", "TCP payload mass in kg (enforced against rated max payload)"},
          {"--min-clearance <m>", "Minimum signed Coal obstacle clearance margin (m)"},
          {"--single-branch", "Enable 6-connected Single-Branch BFS continuous solver"},
          {"--linear-speed <m/s>", "Guaranteed isotropic linear TCP speed"},
          {"--angular-speed <deg/s>", "Guaranteed isotropic rotational TCP speed"},
          {"--threshold <pct>", "Reliability threshold 0-100% (default: 80)"},
          {"--shape <name>", "organic|sphere|ellipsoid|cylinder|cuboid"},
          {"--samples <n>", "500 (Coarse), 1400 (Standard), 3000 (Fine), 5000 (Ultra)"},
          {"--target-shape <name>", "none|box|surface|cylinder (default: none unless --center/--size set)"},
          {"--center <x,y,z>", "Target zone center (m)"},
          {"--size <sx,sy,sz>", "Target zone dimensions (m)"},
          {"--preset <name>", "For reach-study: curved-panel|l-bracket|dome"},
          {"--mesh <path>", "For reach-study: path to .stl (ASCII/Binary) or .obj mesh"},
          {"--pos <x,y,z>", "For reach-study: workpiece world position (m)"},
          {"--rpy <r,p,y>", "For reach-study: workpiece orientation RPY (rad)"},
          {"--scale <factor>", "For reach-study: uniform mesh scale (default: 1.0)"},
          {"--targets <n>", "For reach-study: sampled surface target count (default: 140)"},
          {"--cell-size <m>", "For base-placement: floor grid cell spacing (m)"},
          {"--export-pcd <path>", "Export reachability samples to PCL v0.7 ASCII .pcd"},
          {"--export-csv <path>", "Export reachability samples & metrics to CSV"},
          {"--export-ply <path>", "Export iso-surface or colored workpiece heatmap mesh to ASCII .ply"},
          {"--task <file.json>", "Load TaskConstraints from JSON file"},
          {"--mount-file <file.json>", "Load MountConfig from JSON file"},
          {"--brief", "Print concise plain-text Decision Brief instead of JSON"}
      }},
      {"ros2Interfaces", {
          {"rmw", "rmw_zenoh_cpp (ROS 2 Lyrical)"},
          {"services", nlohmann::json::array({
              "/magicreach/list_robots (magicreach_interfaces/srv/ListRobots)",
              "/magicreach/select_robot (magicreach_interfaces/srv/SelectRobot)",
              "/magicreach/analyze_workspace (magicreach_interfaces/srv/AnalyzeWorkspace)",
              "/magicreach/solve_ik (magicreach_interfaces/srv/SolveIK)",
              "/magicreach/set_joint_state (magicreach_interfaces/srv/SetJointState)",
              "/magicreach/optimize_config (magicreach_interfaces/srv/OptimizeConfig)",
              "/magicreach/control_replay (magicreach_interfaces/srv/ControlReplay)",
              "/magicreach/set_slice (magicreach_interfaces/srv/SetSlice)",
              "/magicreach/analyze_workpiece (magicreach_interfaces/srv/AnalyzeWorkpiece)",
              "/magicreach/compute_base_placement (magicreach_interfaces/srv/ComputeBasePlacement)",
              "/magicreach/export_map (magicreach_interfaces/srv/ExportMap)"
          })},
          {"topics", nlohmann::json::array({
              "/robot_description (std_msgs/msg/String, transient_local)",
              "/joint_states (sensor_msgs/msg/JointState)",
              "/tf (tf2_msgs/msg/TFMessage)",
              "/magicreach/state (magicreach_interfaces/msg/WorkspaceState, transient_local)",
              "/magicreach/solve_progress (magicreach_interfaces/msg/SolveProgress)",
              "/magicreach/replay_status (magicreach_interfaces/msg/ReplayStatus, transient_local)",
              "/magicreach/workspace_markers (visualization_msgs/msg/MarkerArray, transient_local)",
              "/magicreach/live_gizmos (visualization_msgs/msg/MarkerArray, transient_local)",
              "/magicreach/workspace_cloud (sensor_msgs/msg/PointCloud2, transient_local)",
              "/magicreach/replay_markers (visualization_msgs/msg/MarkerArray, transient_local)",
              "/magicreach/workpiece_heatmap (visualization_msgs/msg/MarkerArray, transient_local)",
              "/magicreach/base_placement_map (visualization_msgs/msg/MarkerArray, transient_local)"
          })}
      }},
      {"webPermalink", {
          {"example", "http://localhost:3005/?arm=ur5e&mount=tilted&app=top-down&tilt=30&spin=90&pay=2.0&pts=3000&shape=cuboid&solve=1"},
          {"params", "arm, mount, bpos, brpy, tcp (mm), app, tilt, axis, spin, pay, v, w, branch=1, thr, shape, tz, tzc, tzs, pts, solve=1"}
      }}
  };
}

void printHelp() {
  std::cout
      << "magicreach_cli — Native C++20 Kinematic Workspace Analyzer (Pinocchio + TRAC-IK + Coal)\n\n"
      << "Commands:\n"
      << "  schema                             Print self-describing JSON manifest for AI agents\n"
      << "  list-arms                          List all 12 built-in arms\n"
      << "  validate-urdf --urdf <path>        Validate custom URDF (DOF, limits, Coal home collision)\n"
      << "  analyze [options]                  Compute feasible workspace & SO(3) inscribed shapes\n"
      << "  check-pose --target x,y,z          Solve TRAC-IK + Coal collision + Pinocchio torque + velocity\n"
      << "  optimize-config [options]          Rank mount presets and alternative arms\n"
      << "  compare-arms [options]             Benchmark built-in arms against a task\n"
      << "  export-urdf --arm <id>             Print raw URDF XML to stdout\n\n"
      << "Options:\n"
      << "  --arm <id>                         Robot ID (default: kuka-lbr-med-7)\n"
      << "  --urdf <path>                      Load custom .urdf file (overrides --arm)\n"
      << "  --mount <preset>                   tabletop|pedestal|ceiling|wall|tilted\n"
      << "  --base-pos x,y,z                   Base position in world frame (m)\n"
      << "  --base-rpy r,p,y                   Base orientation RPY (rad)\n"
      << "  --tcp-z <m>                        Tool TCP Z extension (m)\n"
      << "  --approach <mode>                  any|top-down|bottom-up|horizontal-x|horizontal-neg-x|horizontal-y|horizontal-neg-y|custom\n"
      << "  --max-tilt <deg>                   Approach cone half-angle (default: 35)\n"
      << "  --tool-rz <deg>                    Required continuous Tool-Z spin ±deg\n"
      << "  --payload <kg>                     TCP payload mass in kg\n"
      << "  --single-branch                    Enable 6-connected Single-Branch BFS continuous solver\n"
      << "  --linear-speed <m/s>               Required guaranteed linear TCP speed\n"
      << "  --angular-speed <deg/s>            Required guaranteed rotational TCP speed\n"
      << "  --threshold <pct>                  Reliability threshold 0-100% (default: 80)\n"
      << "  --shape <name>                     organic|sphere|ellipsoid|cylinder|cuboid\n"
      << "  --samples <n>                      Sample count: 500|1400|3000|5000 (default: 1400)\n"
      << "  --target-shape <name>              none|box|surface|cylinder (default: none)\n"
      << "  --center x,y,z                     Target zone center (m)\n"
      << "  --size sx,sy,sz                    Target zone dimensions (m)\n"
      << "  --task <file.json>                 Load TaskConstraints JSON\n"
      << "  --mount-file <file.json>           Load MountConfig JSON\n"
      << "  --category <name>                  For compare-arms: all|industrial|medical|hobbyist\n"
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
  if (cmd == "schema") {
    std::cout << buildAgentSchema().dump(2) << "\n";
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

    if (cmd == "validate-urdf") {
      if (!flags.contains("urdf")) {
        throw std::runtime_error("validate-urdf requires --urdf <path>");
      }
      const std::string path = flags["urdf"];
      const std::string xml = readFile(path);
      auto loaded = svc.registerCustomUrdf(xml, path);
      const auto home_q = loaded->model->homeAngles();
      const auto fk = loaded->model->computeForwardKinematics(home_q, magicreach::MountConfig{});
      const auto col = collision->checkAllCollisions(fk, {});
      nlohmann::json jarr = nlohmann::json::array();
      for (const auto& j : loaded->model->joints()) {
        jarr.push_back({
            {"name", j.name},
            {"lowerRad", j.lower},
            {"upperRad", j.upper},
            {"effortNm", j.effort},
            {"velocityRadS", j.velocity},
        });
      }
      nlohmann::json out = magicreach::toJson(loaded->metadata);
      out["valid"] = true;
      out["homeCollisionFree"] = col.collision_free;
      out["homeCollidingObject"] = col.colliding_object;
      out["joints"] = jarr;
      std::cout << out.dump(2) << "\n";
      return 0;
    }

    std::string arm_id = flags.contains("arm") ? flags["arm"] : "kuka-lbr-med-7";
    if (cmd == "export-urdf") {
      auto loaded = svc.getRobot(arm_id);
      std::cout << loaded->metadata.urdf_xml;
      return 0;
    }

    if (flags.contains("urdf")) {
      const std::string path = flags["urdf"];
      auto loaded = svc.registerCustomUrdf(readFile(path), path);
      arm_id = loaded->metadata.id;
    }

    magicreach::MountConfig mount;
    if (flags.contains("mount-file")) {
      mount = magicreach::mountFromJson(nlohmann::json::parse(readFile(flags["mount-file"])));
    }
    if (flags.contains("mount")) applyMountPreset(mount, flags["mount"]);
    if (flags.contains("base-pos")) mount.base_position = parseVec3(flags["base-pos"], mount.base_position);
    if (flags.contains("base-rpy")) mount.base_rpy = parseVec3(flags["base-rpy"], mount.base_rpy);
    if (flags.contains("tcp-z")) mount.tcp_offset.z() = std::stod(flags["tcp-z"]);

    magicreach::TaskConstraints task;
    // Default CLI to freeform workspace (target_zone.shape = "none") unless user specifies a zone!
    task.target_zone.shape = "none";
    if (flags.contains("task")) {
      task = magicreach::taskFromJson(nlohmann::json::parse(readFile(flags["task"])));
    }
    if (flags.contains("approach")) {
      task.approach.mode = magicreach::approachModeFromString(flags["approach"]);
      if (auto ax = task.approach.targetAxis()) task.approach.axis = *ax;
    }
    if (flags.contains("max-tilt")) task.approach.max_tilt_deg = std::stod(flags["max-tilt"]);
    if (flags.contains("payload")) task.payload_kg = std::stod(flags["payload"]);
    if (flags.contains("min-clearance")) task.min_clearance_m = std::stod(flags["min-clearance"]);
    if (flags.contains("tool-rz")) task.required_tool_z_spin_deg = std::stod(flags["tool-rz"]);
    if (flags.contains("single-branch")) task.enforce_single_branch = true;
    if (flags.contains("linear-speed")) task.max_linear_speed_ms = std::stod(flags["linear-speed"]);
    if (flags.contains("angular-speed")) task.max_angular_speed_deg_s = std::stod(flags["angular-speed"]);
    if (flags.contains("threshold")) task.min_reachability_pct = std::stod(flags["threshold"]);
    if (flags.contains("shape")) task.bubble_shape = magicreach::bubbleShapeFromString(flags["shape"]);
    if (flags.contains("center") || flags.contains("size")) {
      task.target_zone.shape = "box";
    }
    if (flags.contains("target-shape")) task.target_zone.shape = flags["target-shape"];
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
      opts.sample_count = flags.contains("samples") ? std::stoi(flags["samples"]) : 1400;
      const auto res = svc.analyze(arm_id, mount, task, opts);
      auto writeOut = [](const std::string& path, const std::string& data) {
        std::ofstream out(path, std::ios::binary);
        if (!out.is_open()) throw std::runtime_error("Failed to write file: " + path);
        out << data;
      };
      if (flags.contains("export-pcd")) writeOut(flags["export-pcd"], magicreach::exportReachabilityPcd(res));
      if (flags.contains("export-csv")) writeOut(flags["export-csv"], magicreach::exportReachabilityCsv(res));
      if (flags.contains("export-ply")) writeOut(flags["export-ply"], magicreach::exportMeshPly(res.solved_volume.iso_surface));
      if (flags.contains("brief")) {
        std::cout << res.brief.plain_text << "\n";
      } else {
        std::cout << magicreach::toJson(res).dump(2) << "\n";
      }
      return 0;
    }

    if (cmd == "reach-study") {
      magicreach::WorkpieceReachSpec spec;
      if (flags.contains("preset")) spec.preset_id = flags["preset"];
      if (flags.contains("mesh")) {
        std::ifstream in(flags["mesh"], std::ios::binary);
        if (!in.is_open()) throw std::runtime_error("Failed to open mesh file: " + flags["mesh"]);
        std::ostringstream ss;
        ss << in.rdbuf();
        spec.custom_mesh_bytes = ss.str();
        spec.filename = flags["mesh"];
      }
      if (flags.contains("pos")) spec.position = parseVec3(flags["pos"], spec.position);
      if (flags.contains("rpy")) spec.rpy = parseVec3(flags["rpy"], spec.rpy);
      if (flags.contains("scale")) spec.scale = std::stod(flags["scale"]);
      if (flags.contains("targets")) spec.target_count = std::stoi(flags["targets"]);
      const auto wp = svc.analyzeWorkpiece(arm_id, mount, task, spec);
      if (flags.contains("export-ply")) {
        magicreach::TriangleMesh tm;
        tm.vertices = wp.transformed_mesh.vertices;
        tm.triangles = wp.transformed_mesh.triangles;
        std::ofstream out(flags["export-ply"], std::ios::binary);
        if (!out.is_open()) throw std::runtime_error("Failed to write PLY: " + flags["export-ply"]);
        out << magicreach::exportMeshPly(tm, wp.vertex_colors);
      }
      std::cout << magicreach::toJson(wp).dump(2) << "\n";
      return 0;
    }

    if (cmd == "base-placement") {
      if (flags.contains("target-center")) {
        task.target_zone.shape = "box";
        task.target_zone.center = parseVec3(flags["target-center"], task.target_zone.center);
      }
      if (flags.contains("target-size")) {
        task.target_zone.shape = "box";
        task.target_zone.size = parseVec3(flags["target-size"], task.target_zone.size);
      }
      const double cell_sz = flags.contains("cell-size") ? std::stod(flags["cell-size"]) : 0.0;
      const auto bp = svc.computeBasePlacement(arm_id, mount, task, 0.0, cell_sz, nullptr);
      std::cout << magicreach::toJson(bp).dump(2) << "\n";
      return 0;
    }

    if (cmd == "compare-arms") {
      const std::string cat = flags.contains("category") ? flags["category"] : "all";
      magicreach::WorkspaceAnalyzeOptions opts;
      opts.sample_count = flags.contains("samples") ? std::stoi(flags["samples"]) : 800;
      nlohmann::json results = nlohmann::json::array();
      for (const auto& r : svc.listRobots()) {
        if (cat != "all" && r.category != cat) continue;
        const auto res = svc.analyze(r.id, mount, task, opts);
        results.push_back({
            {"robotId", r.id},
            {"robotName", r.name},
            {"category", r.category},
            {"dof", r.dof},
            {"maxReachM", r.max_reach_m},
            {"ratedPayloadKg", r.payload_kg},
            {"verdict", res.metrics.verdict},
            {"feasibleVolumeLiters", res.solved_volume.active.volume_liters},
            {"maxReachVolumeLiters", res.metrics.total_reachable_volume_liters},
            {"targetCoveragePct", res.metrics.target_coverage_pct},
            {"meanIsotropy", res.metrics.mean_isotropy},
            {"maxTorqueUtilizationPct", res.metrics.max_torque_utilization_pct},
            {"bottleneck", res.metrics.bottlenecks.empty() ? "" : res.metrics.bottlenecks[0]},
        });
      }
      std::sort(results.begin(), results.end(), [](const nlohmann::json& a, const nlohmann::json& b) {
        if (std::abs(a["targetCoveragePct"].get<double>() - b["targetCoveragePct"].get<double>()) > 0.5) {
          return a["targetCoveragePct"].get<double>() > b["targetCoveragePct"].get<double>();
        }
        return a["feasibleVolumeLiters"].get<double>() > b["feasibleVolumeLiters"].get<double>();
      });
      std::cout << nlohmann::json({{"count", results.size()}, {"arms", results}}).dump(2) << "\n";
      return 0;
    }

    if (cmd == "optimize-config") {
      if (task.target_zone.shape == "none") task.target_zone.shape = "box";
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
