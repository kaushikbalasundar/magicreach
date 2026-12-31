#include "magicreach/app/robot_catalog.hpp"
#include "magicreach/backends/pinocchio_model.hpp"
#include "magicreach/backends/trac_ik_solver.hpp"

#include <nlohmann/json.hpp>

#include <cstdlib>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace magicreach {

namespace {

std::string readFileToString(const std::filesystem::path& p) {
  std::ifstream in(p);
  if (!in.is_open()) {
    throw std::runtime_error("Failed to open file: " + p.string());
  }
  std::ostringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

}  // namespace

std::filesystem::path RobotCatalog::findDefaultUrdfDir() {
  if (const char* root = std::getenv("MAGICREACH_ROOT")) {
    const auto p = std::filesystem::path(root) / "public" / "urdfs";
    if (std::filesystem::exists(p / "catalog.json")) return p;
  }
  for (const auto& candidate : {
           std::filesystem::path("public/urdfs"),
           std::filesystem::path("../public/urdfs"),
           std::filesystem::path("../../public/urdfs"),
       }) {
    if (std::filesystem::exists(candidate / "catalog.json")) {
      return std::filesystem::canonical(candidate);
    }
  }
  throw std::runtime_error("Unable to locate public/urdfs/catalog.json (set MAGICREACH_ROOT)");
}

RobotCatalog::RobotCatalog(
    std::filesystem::path urdf_dir,
    std::shared_ptr<ICollisionChecker> collision_checker)
    : urdf_dir_(std::move(urdf_dir)), collision_(std::move(collision_checker)) {
  const auto manifest_str = readFileToString(urdf_dir_ / "catalog.json");
  const auto arr = nlohmann::json::parse(manifest_str);

  for (const auto& item : arr) {
    RobotMetadata m;
    m.id = item.at("id").get<std::string>();
    m.name = item.at("name").get<std::string>();
    m.manufacturer = item.value("manufacturer", "");
    m.category = item.value("category", "industrial");
    m.dof = item.value("dof", 6);
    m.max_reach_m = item.value("maxReachM", 0.8);
    m.payload_kg = item.value("payloadKg", 5.0);
    m.weight_kg = item.value("weightKg", 20.0);
    m.repeatability_mm = item.value("repeatabilityMm", 0.1);
    m.description = item.value("description", "");
    m.tags = item.value("tags", std::vector<std::string>{});
    m.accent_color = item.value("accentColor", "#38bdf8");
    m.base_link = item.value("baseLink", "base_link");
    m.tip_link = item.value("tipLink", "tool0");
    m.home_angles_rad = item.value("homeAnglesRad", std::vector<double>{});
    const std::string urdf_file = item.at("urdfFile").get<std::string>();
    m.urdf_xml = readFileToString(urdf_dir_ / urdf_file);

    catalog_order_.push_back(m);
    meta_by_id_[m.id] = std::move(m);
  }
}

std::vector<RobotMetadata> RobotCatalog::listRobots() const {
  return catalog_order_;
}

std::shared_ptr<LoadedRobot> RobotCatalog::getRobot(const std::string& id) const {
  if (auto it = cache_.find(id); it != cache_.end()) {
    return it->second;
  }
  auto mit = meta_by_id_.find(id);
  if (mit == meta_by_id_.end()) {
    throw std::out_of_range("Unknown robot ID: " + id);
  }
  auto model = std::make_shared<PinocchioModel>(mit->second);
  auto ik = std::make_shared<TracIkSolver>(model, collision_);
  auto loaded = std::make_shared<LoadedRobot>(LoadedRobot{model->metadata(), model, ik});
  cache_[id] = loaded;
  return loaded;
}

std::shared_ptr<LoadedRobot> RobotCatalog::loadCustomUrdf(
    const std::string& urdf_xml, const std::string& custom_name) {
  RobotMetadata meta;
  meta.id = "custom-" + std::to_string(meta_by_id_.size() + 1);
  meta.name = custom_name.empty() ? "Custom URDF Robot" : custom_name;
  meta.manufacturer = "Custom";
  meta.category = "custom";
  meta.accent_color = "#a855f7";
  meta.urdf_xml = urdf_xml;

  auto model = std::make_shared<PinocchioModel>(meta);
  auto ik = std::make_shared<TracIkSolver>(model, collision_);
  meta = model->metadata();

  // Estimate max reach from straight/home chain positions
  const auto fk = model->computeForwardKinematics(Eigen::VectorXd::Zero(model->dof()), MountConfig{});
  double chain_len = 0.0;
  for (size_t i = 1; i < fk.chain_positions.size(); ++i) {
    chain_len += (fk.chain_positions[i] - fk.chain_positions[i - 1]).norm();
  }
  meta.max_reach_m = std::max(0.3, chain_len);

  auto loaded = std::make_shared<LoadedRobot>(LoadedRobot{meta, model, ik});
  meta_by_id_[meta.id] = meta;
  catalog_order_.insert(catalog_order_.begin(), meta);
  cache_[meta.id] = loaded;
  return loaded;
}

}  // namespace magicreach
