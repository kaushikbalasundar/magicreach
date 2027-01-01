#include "magicreach/backends/coal_collision.hpp"

#include <coal/collision.h>
#include <coal/collision_data.h>
#include <coal/distance.h>
#include <coal/shape/geometric_shapes.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>
#include <vector>

namespace magicreach {

namespace {

struct LinkCapsule {
  coal::Capsule shape;
  coal::Transform3s tf;
  double radius{0.025};
  double length{0.0};
};

LinkCapsule makeCapsule(const Vec3& a, const Vec3& b, double radius) {
  const Vec3 diff = b - a;
  const double len = diff.norm();
  const Vec3 mid = 0.5 * (a + b);

  Mat3 R = Mat3::Identity();
  if (len > 1e-6) {
    R = Eigen::Quaterniond::FromTwoVectors(Vec3::UnitZ(), diff / len).toRotationMatrix();
  }
  return LinkCapsule{
      coal::Capsule(radius, std::max(len, 1e-5)),
      coal::Transform3s(R, mid),
      radius,
      len,
  };
}

std::string formatClearanceViolation(double actual_m, double required_m, const std::string& label) {
  char buf[128];
  std::snprintf(buf, sizeof(buf), "Clearance < %d mm (%.0f mm to %s)",
                static_cast<int>(std::round(required_m * 1000.0)),
                std::max(0.0, actual_m * 1000.0),
                label.c_str());
  return std::string(buf);
}

}  // namespace

CollisionResult CoalCollisionChecker::checkSelfCollision(
    const ForwardKinematicsState& fk) const {
  const auto& pts = fk.chain_positions;
  if (pts.size() < 3) return {true, "", 1.0};

  // Collapse co-located / near-zero joint hops (< 18 mm) into distinct physical segments
  std::vector<Vec3> nodes;
  nodes.reserve(pts.size());
  nodes.push_back(pts.front());
  double total_chain_len = 0.0;

  for (size_t i = 1; i < pts.size(); ++i) {
    const double d = (pts[i] - nodes.back()).norm();
    if (d >= 0.018 || i == pts.size() - 1) {
      if (d >= 0.005) {
        total_chain_len += d;
        nodes.push_back(pts[i]);
      }
    }
  }

  const size_t seg_count = nodes.size() > 1 ? nodes.size() - 1 : 0;
  if (seg_count < 3) return {true, "", 1.0};

  std::vector<double> cum_arc(seg_count + 1, 0.0);
  for (size_t i = 0; i < seg_count; ++i) {
    cum_arc[i + 1] = cum_arc[i] + (nodes[i + 1] - nodes[i]).norm();
  }

  const double r_base = std::clamp(total_chain_len * 0.075, 0.040, 0.088);
  const double r_link = std::clamp(total_chain_len * 0.034, 0.018, 0.042);
  const double r_tool = std::clamp(total_chain_len * 0.022, 0.014, 0.028);

  std::vector<LinkCapsule> capsules;
  capsules.reserve(seg_count);
  for (size_t i = 0; i < seg_count; ++i) {
    const double r = (i == 0) ? r_base : (i == seg_count - 1 ? r_tool : r_link);
    capsules.push_back(makeCapsule(nodes[i], nodes[i + 1], r));
  }

  coal::CollisionRequest req;
  req.num_max_contacts = 1;

  // 1. Non-adjacent link capsule pairs separated by real chain arc length (Coal GJK/EPA)
  for (size_t i = 0; i + 2 < seg_count; ++i) {
    for (size_t j = i + 2; j < seg_count; ++j) {
      const double arc_between = cum_arc[j] - cum_arc[i + 1];
      if (arc_between < (capsules[i].radius + capsules[j].radius) * 1.6) {
        continue;
      }
      coal::CollisionResult res;
      if (coal::collide(&capsules[i].shape, capsules[i].tf,
                        &capsules[j].shape, capsules[j].tf, req, res) > 0) {
        return {false, i == 0 ? "Self-collision (base/shoulder)" : "Self-collision (link-link)", 0.0};
      }
    }
  }

  // 2. Spherical base housing guard at nodes[0] vs distal capsules
  const coal::Sphere base_sphere(r_base);
  const coal::Transform3s base_tf(Mat3::Identity(), nodes[0]);
  for (size_t j = 2; j < seg_count; ++j) {
    if (cum_arc[j] < (r_base + capsules[j].radius) * 2.2) continue;
    coal::CollisionResult res;
    if (coal::collide(&base_sphere, base_tf,
                      &capsules[j].shape, capsules[j].tf, req, res) > 0) {
      return {false, "Self-collision (base housing)", 0.0};
    }
  }

  return {true, "", 1.0};
}

CollisionResult CoalCollisionChecker::checkAllCollisions(
    const ForwardKinematicsState& fk,
    std::span<const ObstacleBox> obstacles,
    double link_radius,
    double required_clearance_m) const {
  const auto& pts = fk.chain_positions;
  double min_d = 1.0;

  // 1. Check robot link capsules against Coal Boxes for scene obstacles using signed coal::distance
  if (!obstacles.empty() && pts.size() >= 2) {
    min_d = std::numeric_limits<double>::infinity();
    coal::DistanceRequest dreq;
    dreq.enable_nearest_points = false;
    dreq.enable_signed_distance = true;
    const double req_clr = std::max(0.0, required_clearance_m);

    struct SegCap {
      size_t orig_idx;
      LinkCapsule cap;
    };
    std::vector<SegCap> segs;
    segs.reserve(pts.size() - 1);
    for (size_t s = 0; s + 1 < pts.size(); ++s) {
      if ((pts[s + 1] - pts[s]).norm() < 1e-4) continue;
      segs.push_back({s, makeCapsule(pts[s], pts[s + 1], link_radius)});
    }

    std::string closest_obs;
    for (const auto& obs : obstacles) {
      const coal::Box box(obs.size.x(), obs.size.y(), obs.size.z());
      const coal::Transform3s box_tf(Mat3::Identity(), obs.center);
      const bool is_table = (obs.kind == "table");
      const std::string obs_label = obs.label.empty() ? obs.id : obs.label;

      for (const auto& seg : segs) {
        if (is_table && seg.orig_idx == 0) continue;
        coal::DistanceResult dres;
        double d = 0.0;
        if (is_table && seg.orig_idx == 1) {
          const Vec3 p0 = pts[seg.orig_idx];
          const Vec3 p1 = pts[seg.orig_idx + 1];
          const Vec3 p0_trim = p0 + 0.15 * (p1 - p0);
          const auto trimmed = makeCapsule(p0_trim, p1, link_radius);
          d = coal::distance(&trimmed.shape, trimmed.tf, &box, box_tf, dreq, dres);
        } else {
          d = coal::distance(&seg.cap.shape, seg.cap.tf, &box, box_tf, dreq, dres);
        }
        if (d < min_d) {
          min_d = d;
          closest_obs = obs_label;
        }
        if (d <= 0.0) {
          return {false, obs_label, d};
        }
      }
    }

    if (!std::isfinite(min_d)) min_d = 1.0;
    if (req_clr > 0.0 && min_d < req_clr) {
      return {false, formatClearanceViolation(min_d, req_clr, closest_obs), min_d};
    }
  }

  // 2. Always enforce self-collision safety
  auto self_res = checkSelfCollision(fk);
  if (!self_res.collision_free) {
    self_res.min_clearance_m = 0.0;
    return self_res;
  }
  self_res.min_clearance_m = std::clamp(min_d, 0.0, 2.0);
  return self_res;
}

}  // namespace magicreach
