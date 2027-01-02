#include "magicreach_ros/visualization_builders.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>

namespace magicreach_ros {

namespace {

geometry_msgs::msg::Point toPt(const magicreach::Vec3& v) {
  geometry_msgs::msg::Point p;
  p.x = v.x();
  p.y = v.y();
  p.z = v.z();
  return p;
}

std_msgs::msg::ColorRGBA rgba(float r, float g, float b, float a) {
  std_msgs::msg::ColorRGBA c;
  c.r = r; c.g = g; c.b = b; c.a = a;
  return c;
}

float packRgb(uint8_t r, uint8_t g, uint8_t b) {
  const uint32_t u = (static_cast<uint32_t>(r) << 16) |
                     (static_cast<uint32_t>(g) << 8) |
                     static_cast<uint32_t>(b);
  float f = 0.0f;
  std::memcpy(&f, &u, sizeof(float));
  return f;
}

sensor_msgs::msg::PointField makeField(const std::string& name, uint32_t offset) {
  sensor_msgs::msg::PointField pf;
  pf.name = name;
  pf.offset = offset;
  pf.datatype = sensor_msgs::msg::PointField::FLOAT32;
  pf.count = 1;
  return pf;
}

double sliceCoord(const magicreach::Vec3& p, const std::string& axis) {
  if (axis == "xy") return p.z();
  if (axis == "xz") return p.y();
  if (axis == "yz") return p.x();
  return 0.0;
}

bool passesSliceSlab(const magicreach::Vec3& p, const SliceSpec& slice, double half_thick = 0.09) {
  if (slice.axis == "none" || slice.axis.empty()) return true;
  return std::abs(sliceCoord(p, slice.axis) - slice.position) <= half_thick;
}

bool passesSliceHalfspace(const magicreach::Vec3& p, const SliceSpec& slice) {
  if (slice.axis == "none" || slice.axis.empty()) return true;
  return sliceCoord(p, slice.axis) <= slice.position + 0.015;
}

}  // namespace

sensor_msgs::msg::PointCloud2 buildWorkspaceCloudMsg(
    const magicreach::WorkspaceAnalysisResult& analysis,
    const std::string& frame_id,
    const rclcpp::Time& stamp,
    const SliceSpec& slice) {
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.stamp = stamp;
  cloud.header.frame_id = frame_id;
  cloud.height = 1;
  // Filter by optional cross-section slab, then cap to ~2200 points for 60 FPS WebGL rendering
  std::vector<size_t> filtered;
  filtered.reserve(analysis.samples.size());
  for (size_t i = 0; i < analysis.samples.size(); ++i) {
    if (passesSliceSlab(analysis.samples[i].position, slice, 0.09)) {
      filtered.push_back(i);
    }
  }
  const size_t total_n = filtered.size();
  constexpr uint32_t kFixedCloudWidth = 6000;
  const size_t stride = total_n > kFixedCloudWidth ? ((total_n + kFixedCloudWidth - 1) / kFixedCloudWidth) : 1;
  std::vector<size_t> indices;
  indices.reserve(std::min<size_t>(total_n, kFixedCloudWidth));
  for (size_t i = 0; i < total_n && indices.size() < kFixedCloudWidth; i += stride) {
    indices.push_back(filtered[i]);
  }

  // Always emit a constant-width PointCloud2 (unused tail padded with NaN positions) so
  // WebGL / zenoh-ros-web InterleavedBuffer GPU uploads never shrink byteLength and throw
  // THREE.WebGLAttributes buffer-resize errors across previews, slices, or re-solves.
  cloud.width = kFixedCloudWidth;
  cloud.is_bigendian = false;
  cloud.is_dense = false;

  // 11 float32 fields = 44 bytes per point (GPU-ready for zenoh-ros-web point-cloud colorBy!)
  cloud.fields = {
      makeField("x", 0),
      makeField("y", 4),
      makeField("z", 8),
      makeField("rgb", 12),
      makeField("feasible", 16),
      makeField("manipulability", 20),
      makeField("torque", 24),
      makeField("speed", 28),
      makeField("spin", 32),
      makeField("clearance_m", 36),
      makeField("reach_score", 40),
  };
  cloud.point_step = 44;
  cloud.row_step = cloud.point_step * cloud.width;
  cloud.data.resize(cloud.row_step);

  for (size_t out_i = 0; out_i < indices.size(); ++out_i) {
    const auto& s = analysis.samples[indices[out_i]];
    uint8_t r = 51, g = 65, b = 85;
    if (s.useful) {
      r = 16; g = 185; b = 129;  // emerald
    } else if (s.collision_free && s.torque_feasible) {
      r = 59; g = 130; b = 246;  // blue
    }

    const float vals[11] = {
        static_cast<float>(s.position.x()),
        static_cast<float>(s.position.y()),
        static_cast<float>(s.position.z()),
        packRgb(r, g, b),
        s.useful ? 1.0f : 0.0f,
        static_cast<float>(s.manipulability_norm),
        static_cast<float>(s.torque_ratio),
        static_cast<float>(s.max_linear_speed_ms),
        static_cast<float>(s.achievable_spin_deg),
        static_cast<float>(s.min_clearance_m),
        static_cast<float>(s.reach_score),
    };
    std::memcpy(cloud.data.data() + out_i * 44, vals, sizeof(vals));
  }
  const float nan_f = std::numeric_limits<float>::quiet_NaN();
  const float pad_vals[11] = {nan_f, nan_f, nan_f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
  for (size_t out_i = indices.size(); out_i < kFixedCloudWidth; ++out_i) {
    std::memcpy(cloud.data.data() + out_i * 44, pad_vals, sizeof(pad_vals));
  }
  return cloud;
}

visualization_msgs::msg::MarkerArray buildWorkspaceMarkersMsg(
    const magicreach::WorkspaceAnalysisResult& analysis,
    const magicreach::ForwardKinematicsState& live_fk,
    const magicreach::ManipulabilityEllipsoid& live_ell,
    const std::string& frame_id,
    const rclcpp::Time& stamp,
    bool include_workspace_envelope,
    const SliceSpec& slice) {
  visualization_msgs::msg::MarkerArray arr;

  // Clear previous markers cleanly first
  visualization_msgs::msg::Marker del;
  del.header.stamp = stamp;
  del.header.frame_id = frame_id;
  del.action = visualization_msgs::msg::Marker::DELETEALL;
  arr.markers.push_back(del);

  auto baseMarker = [&](const std::string& ns, int32_t id, int32_t type) {
    visualization_msgs::msg::Marker m;
    m.header.stamp = stamp;
    m.header.frame_id = frame_id;
    m.ns = ns;
    m.id = id;
    m.type = type;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.orientation.w = 1.0;
    return m;
  };

  // 1. Solved Feasible Workspace Envelope (Freeform Surface Nets TRIANGLE_LIST or Consistent Inscribed Shape)
  const auto& sv = analysis.solved_volume;
  auto emitIsoMesh = [&](const std::string& ns, int32_t id, float alpha) {
    if (sv.iso_surface.triangles.empty()) return;
    auto m = baseMarker(ns, id, visualization_msgs::msg::Marker::TRIANGLE_LIST);
    m.scale.x = m.scale.y = m.scale.z = 1.0;
    m.color = rgba(0.06f, 0.72f, 0.51f, alpha);
    m.points.reserve(sv.iso_surface.triangles.size() * 3);
    for (const auto& tri : sv.iso_surface.triangles) {
      const auto& v0 = sv.iso_surface.vertices[tri[0]];
      const auto& v1 = sv.iso_surface.vertices[tri[1]];
      const auto& v2 = sv.iso_surface.vertices[tri[2]];
      const magicreach::Vec3 tri_c = (v0 + v1 + v2) / 3.0;
      if (!passesSliceHalfspace(tri_c, slice)) continue;
      m.points.push_back(toPt(v0));
      m.points.push_back(toPt(v1));
      m.points.push_back(toPt(v2));
    }
    if (!m.points.empty()) arr.markers.push_back(std::move(m));
  };

  // 0. Continuous Outer Maximum-Reach Surface (amber-gold translucent shell, toggleable in UI)
  if (include_workspace_envelope && !sv.reach_envelope.triangles.empty()) {
    auto rm = baseMarker("reach_envelope", 12, visualization_msgs::msg::Marker::TRIANGLE_LIST);
    rm.scale.x = rm.scale.y = rm.scale.z = 1.0;
    rm.color = rgba(0.95f, 0.68f, 0.18f, 0.11f);
    rm.points.reserve(sv.reach_envelope.triangles.size() * 3);
    for (const auto& tri : sv.reach_envelope.triangles) {
      const auto& v0 = sv.reach_envelope.vertices[tri[0]];
      const auto& v1 = sv.reach_envelope.vertices[tri[1]];
      const auto& v2 = sv.reach_envelope.vertices[tri[2]];
      const magicreach::Vec3 tri_c = (v0 + v1 + v2) / 3.0;
      if (!passesSliceHalfspace(tri_c, slice)) continue;
      rm.points.push_back(toPt(v0));
      rm.points.push_back(toPt(v1));
      rm.points.push_back(toPt(v2));
    }
    if (!rm.points.empty()) arr.markers.push_back(std::move(rm));
  }

  if (include_workspace_envelope && sv.active_shape == magicreach::BubbleShape::Organic) {
    emitIsoMesh("iso_surface", 1, 0.30f);
  } else if (include_workspace_envelope && sv.active.volume_liters > 0.0) {
    // Subtle translucent ghost of the parent Iso-Surface so you see the largest inscribed shape
    // sitting snugly inside the feasible workspace!
    emitIsoMesh("iso_surface", 1, 0.07f);

    // Render the selected inscribed shape with the EXACT SAME double-sided emerald bubble
    // TRIANGLE_LIST shader as Iso-Surface (plus crisp wireframe edges & dimension label + Slice support!)
    const auto& b = sv.active;
    auto surf = baseMarker("inscribed_shape", 2, visualization_msgs::msg::Marker::TRIANGLE_LIST);
    surf.scale.x = surf.scale.y = surf.scale.z = 1.0;
    surf.color = rgba(0.06f, 0.78f, 0.55f, 0.36f);

    auto wire = baseMarker("inscribed_shape", 3, visualization_msgs::msg::Marker::LINE_LIST);
    wire.scale.x = 0.004;
    wire.color = rgba(0.25f, 0.96f, 0.72f, 0.88f);

    auto addTri = [&](const magicreach::Vec3& a, const magicreach::Vec3& p_b, const magicreach::Vec3& c) {
      const magicreach::Vec3 tc = (a + p_b + c) / 3.0;
      if (!passesSliceHalfspace(tc, slice)) return;
      surf.points.push_back(toPt(a));
      surf.points.push_back(toPt(p_b));
      surf.points.push_back(toPt(c));
    };
    auto addEdge = [&](const magicreach::Vec3& a, const magicreach::Vec3& p_b) {
      const magicreach::Vec3 mc = 0.5 * (a + p_b);
      if (!passesSliceHalfspace(mc, slice)) return;
      wire.points.push_back(toPt(a));
      wire.points.push_back(toPt(p_b));
    };

    auto frameFromAxes = [](const std::array<magicreach::Vec3, 3>& axes) -> magicreach::Mat3 {
      magicreach::Mat3 R = magicreach::Mat3::Identity();
      if (axes[0].norm() > 1e-5 && axes[1].norm() > 1e-5 && axes[2].norm() > 1e-5) {
        R.col(0) = axes[0].normalized();
        R.col(1) = axes[1].normalized();
        R.col(2) = axes[2].normalized();
        if (R.determinant() < 0.0) R.col(2) = -R.col(2);
      }
      return R;
    };

    double label_z_top = b.center.z() + 0.15;
    if (b.shape == magicreach::BubbleShape::Sphere || b.shape == magicreach::BubbleShape::Ellipsoid) {
      const magicreach::Vec3 rad =
          (b.shape == magicreach::BubbleShape::Sphere)
              ? magicreach::Vec3::Constant(b.radius)
              : b.radii;
      const magicreach::Mat3 R =
          (b.shape == magicreach::BubbleShape::Ellipsoid)
              ? frameFromAxes(b.axes)
              : magicreach::Mat3::Identity();
      auto evalPt = [&](double phi, double theta) -> magicreach::Vec3 {
        const magicreach::Vec3 loc(
            rad.x() * std::sin(theta) * std::cos(phi),
            rad.y() * std::sin(theta) * std::sin(phi),
            rad.z() * std::cos(theta));
        return b.center + R * loc;
      };
      constexpr int kStacks = 14;
      constexpr int kSlices = 24;
      for (int i = 0; i < kStacks; ++i) {
        const double t0 = magicreach::kPi * i / kStacks;
        const double t1 = magicreach::kPi * (i + 1) / kStacks;
        for (int j = 0; j < kSlices; ++j) {
          const double p0 = 2.0 * magicreach::kPi * j / kSlices;
          const double p1 = 2.0 * magicreach::kPi * (j + 1) / kSlices;
          const auto v00 = evalPt(p0, t0);
          const auto v10 = evalPt(p1, t0);
          const auto v01 = evalPt(p0, t1);
          const auto v11 = evalPt(p1, t1);
          if (i > 0) addTri(v00, v01, v10);
          if (i < kStacks - 1) addTri(v10, v01, v11);
        }
      }
      // 3 orthogonal principal wireframe rings (XY, XZ, YZ)
      constexpr int kRing = 36;
      for (int j = 0; j < kRing; ++j) {
        const double a0 = 2.0 * magicreach::kPi * j / kRing;
        const double a1 = 2.0 * magicreach::kPi * (j + 1) / kRing;
        addEdge(b.center + R * magicreach::Vec3(rad.x() * std::cos(a0), rad.y() * std::sin(a0), 0.0),
                b.center + R * magicreach::Vec3(rad.x() * std::cos(a1), rad.y() * std::sin(a1), 0.0));
        addEdge(b.center + R * magicreach::Vec3(rad.x() * std::cos(a0), 0.0, rad.z() * std::sin(a0)),
                b.center + R * magicreach::Vec3(rad.x() * std::cos(a1), 0.0, rad.z() * std::sin(a1)));
        addEdge(b.center + R * magicreach::Vec3(0.0, rad.y() * std::cos(a0), rad.z() * std::sin(a0)),
                b.center + R * magicreach::Vec3(0.0, rad.y() * std::cos(a1), rad.z() * std::sin(a1)));
      }
      const double z_ext = std::sqrt(
          (R(2, 0) * rad.x()) * (R(2, 0) * rad.x()) +
          (R(2, 1) * rad.y()) * (R(2, 1) * rad.y()) +
          (R(2, 2) * rad.z()) * (R(2, 2) * rad.z()));
      label_z_top = b.center.z() + z_ext + 0.07;
    } else if (b.shape == magicreach::BubbleShape::Cylinder) {
      constexpr int kSeg = 28;
      const double r = b.radius;
      const double hz = 0.5 * b.height;
      const magicreach::Mat3 R = frameFromAxes(b.axes);
      const magicreach::Vec3 axis_u = R.col(2);
      const magicreach::Vec3 c_top = b.center + axis_u * hz;
      const magicreach::Vec3 c_bot = b.center - axis_u * hz;
      for (int i = 0; i < kSeg; ++i) {
        const double a0 = 2.0 * magicreach::kPi * i / kSeg;
        const double a1 = 2.0 * magicreach::kPi * (i + 1) / kSeg;
        const magicreach::Vec3 off0 = R * magicreach::Vec3(r * std::cos(a0), r * std::sin(a0), 0.0);
        const magicreach::Vec3 off1 = R * magicreach::Vec3(r * std::cos(a1), r * std::sin(a1), 0.0);
        const magicreach::Vec3 t0 = c_top + off0;
        const magicreach::Vec3 t1 = c_top + off1;
        const magicreach::Vec3 b0 = c_bot + off0;
        const magicreach::Vec3 b1 = c_bot + off1;
        addTri(b0, b1, t1);
        addTri(b0, t1, t0);
        addTri(c_top, t0, t1);
        addTri(c_bot, b1, b0);
        addEdge(t0, t1);
        addEdge(b0, b1);
        if (i % 7 == 0) addEdge(b0, t0);
      }
      label_z_top = b.center.z() + std::abs(R(2, 2)) * hz + std::hypot(R(2, 0), R(2, 1)) * r + 0.07;
    } else if (b.shape == magicreach::BubbleShape::Cuboid) {
      const magicreach::Vec3 hs = 0.5 * b.size;
      const magicreach::Mat3 R = frameFromAxes(b.axes);
      const magicreach::Vec3 c[8] = {
          b.center + R * magicreach::Vec3(-hs.x(), -hs.y(), -hs.z()),
          b.center + R * magicreach::Vec3(+hs.x(), -hs.y(), -hs.z()),
          b.center + R * magicreach::Vec3(+hs.x(), +hs.y(), -hs.z()),
          b.center + R * magicreach::Vec3(-hs.x(), +hs.y(), -hs.z()),
          b.center + R * magicreach::Vec3(-hs.x(), -hs.y(), +hs.z()),
          b.center + R * magicreach::Vec3(+hs.x(), -hs.y(), +hs.z()),
          b.center + R * magicreach::Vec3(+hs.x(), +hs.y(), +hs.z()),
          b.center + R * magicreach::Vec3(-hs.x(), +hs.y(), +hs.z()),
      };
      constexpr int kFaces[6][4] = {
          {0, 3, 2, 1}, {4, 5, 6, 7},
          {0, 1, 5, 4}, {2, 3, 7, 6},
          {0, 4, 7, 3}, {1, 2, 6, 5},
      };
      for (const auto& f : kFaces) {
        addTri(c[f[0]], c[f[1]], c[f[2]]);
        addTri(c[f[0]], c[f[2]], c[f[3]]);
      }
      constexpr int kBoxEdges[12][2] = {
          {0, 1}, {1, 2}, {2, 3}, {3, 0},
          {4, 5}, {5, 6}, {6, 7}, {7, 4},
          {0, 4}, {1, 5}, {2, 6}, {3, 7},
      };
      for (const auto& e : kBoxEdges) addEdge(c[e[0]], c[e[1]]);
      double max_z = b.center.z();
      for (const auto& pt : c) max_z = std::max(max_z, pt.z());
      label_z_top = max_z + 0.07;
    }

    if (!surf.points.empty()) arr.markers.push_back(std::move(surf));
    if (!wire.points.empty()) arr.markers.push_back(std::move(wire));

    auto lbl = baseMarker("inscribed_shape", 4, visualization_msgs::msg::Marker::TEXT_VIEW_FACING);
    lbl.pose.position = toPt(magicreach::Vec3(b.center.x(), b.center.y(), label_z_top));
    lbl.scale.z = 0.042;
    lbl.color = rgba(0.45f, 0.98f, 0.78f, 0.98f);
    char buf[128];
    std::snprintf(buf, sizeof(buf), "%s · %.1f L (%s)",
                  b.label.c_str(), b.volume_liters, b.dimensions_label.c_str());
    lbl.text = buf;
    arr.markers.push_back(std::move(lbl));
  }

  // 1b. Kinematic Singularity Zones (crimson spheres where 6-DOF SVD isotropy drops below threshold)
  if (include_workspace_envelope && !analysis.samples.empty()) {
    std::vector<size_t> sing_idx;
    sing_idx.reserve(analysis.samples.size() / 4);
    for (size_t i = 0; i < analysis.samples.size(); ++i) {
      const auto& s = analysis.samples[i];
      if (!s.dexterous && s.collision_free && passesSliceSlab(s.position, slice, 0.10)) {
        sing_idx.push_back(i);
      }
    }
    if (!sing_idx.empty()) {
      auto sm = baseMarker("singularities", 15, visualization_msgs::msg::Marker::SPHERE_LIST);
      sm.scale.x = sm.scale.y = sm.scale.z = 0.026;
      const size_t stride = sing_idx.size() > 380 ? (sing_idx.size() / 380) : 1;
      for (size_t k = 0; k < sing_idx.size(); k += stride) {
        const auto& s = analysis.samples[sing_idx[k]];
        sm.points.push_back(toPt(s.position));
        // Deeper crimson for severe singularities (isotropy < 0.03), bright orange-red near boundary
        const float sev = s.isotropy < 0.035 ? 1.0f : 0.0f;
        sm.colors.push_back(rgba(0.96f, sev > 0.5f ? 0.18f : 0.42f, sev > 0.5f ? 0.28f : 0.16f, 0.88f));
      }
      arr.markers.push_back(std::move(sm));
    }
  }

  // 1c. Cross-Section Slice Plane outline when XY / XZ / YZ cutaway is active
  if (include_workspace_envelope && slice.axis != "none" && !slice.axis.empty()) {
    auto sp = baseMarker("slice_plane", 18, visualization_msgs::msg::Marker::LINE_STRIP);
    sp.scale.x = 0.005;
    sp.color = rgba(0.22f, 0.74f, 0.97f, 0.75f);
    const double R = std::max(0.85, analysis.metrics.max_reach_radius_m * 1.15);
    const double p = slice.position;
    if (slice.axis == "xy") {
      sp.points = {toPt({-R, -R, p}), toPt({R, -R, p}), toPt({R, R, p}), toPt({-R, R, p}), toPt({-R, -R, p})};
    } else if (slice.axis == "xz") {
      sp.points = {toPt({-R, p, -0.2}), toPt({R, p, -0.2}), toPt({R, p, R + 0.35}), toPt({-R, p, R + 0.35}), toPt({-R, p, -0.2})};
    } else if (slice.axis == "yz") {
      sp.points = {toPt({p, -R, -0.2}), toPt({p, R, -0.2}), toPt({p, R, R + 0.35}), toPt({p, -R, R + 0.35}), toPt({p, -R, -0.2})};
    }
    arr.markers.push_back(std::move(sp));
  }

  // 2. Target Grid Probes (SPHERE_LIST: green pass / amber constraint fail / red unreachable)
  if (include_workspace_envelope && !analysis.target_grid.empty()) {
    auto gm = baseMarker("target_grid", 40, visualization_msgs::msg::Marker::SPHERE_LIST);
    gm.scale.x = gm.scale.y = gm.scale.z = 0.022;
    for (const auto& g : analysis.target_grid) {
      gm.points.push_back(toPt(g.position));
      if (g.useful) gm.colors.push_back(rgba(0.13f, 0.77f, 0.37f, 0.90f));
      else if (g.reachable) gm.colors.push_back(rgba(0.96f, 0.62f, 0.04f, 0.85f));
      else gm.colors.push_back(rgba(0.94f, 0.27f, 0.27f, 0.80f));
    }
    arr.markers.push_back(std::move(gm));
  }

  (void)live_fk;
  (void)live_ell;
  return arr;
}

visualization_msgs::msg::MarkerArray buildLiveGizmosMsg(
    const magicreach::TaskConstraints& task,
    const magicreach::ForwardKinematicsState& live_fk,
    const magicreach::ManipulabilityEllipsoid& live_ell,
    const std::string& frame_id,
    const rclcpp::Time& stamp) {
  auto arr = buildClearMarkersMsg(frame_id, stamp);

  auto baseMarker = [&](const std::string& ns, int32_t id, int32_t type) {
    visualization_msgs::msg::Marker m;
    m.header.stamp = stamp;
    m.header.frame_id = frame_id;
    m.ns = ns;
    m.id = id;
    m.type = type;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.orientation.w = 1.0;
    return m;
  };

  // 1. Live Yoshikawa Manipulability Ellipsoid at TCP (yellow translucent ellipsoid)
  if (live_ell.radii.x() > 1e-4) {
    auto em = baseMarker("ellipsoid", 10, visualization_msgs::msg::Marker::SPHERE);
    em.pose.position = toPt(live_fk.tcp_position);
    magicreach::Mat3 R;
    R.col(0) = live_ell.axes[0]; R.col(1) = live_ell.axes[1]; R.col(2) = live_ell.axes[2];
    if (R.determinant() < 0.0) R.col(2) = -R.col(2);
    const Eigen::Quaterniond q(R);
    em.pose.orientation.x = q.x(); em.pose.orientation.y = q.y();
    em.pose.orientation.z = q.z(); em.pose.orientation.w = q.w();
    const double vis_scale = 0.16 / std::max(0.2, live_ell.radii.x());
    em.scale.x = std::max(0.012, 2.0 * live_ell.radii.x() * vis_scale);
    em.scale.y = std::max(0.012, 2.0 * live_ell.radii.y() * vis_scale);
    em.scale.z = std::max(0.012, 2.0 * live_ell.radii.z() * vis_scale);
    em.color = rgba(0.98f, 0.80f, 0.08f, 0.38f);
    arr.markers.push_back(std::move(em));
  }

  // 2. Direct 3D Approach Cone Gizmo at TCP
  if (auto app_ax = task.approach.targetAxis()) {
    const magicreach::Vec3 dir = app_ax->normalized();
    const magicreach::Vec3 ref = (std::abs(dir.x()) < 0.85) ? magicreach::Vec3::UnitX() : magicreach::Vec3::UnitY();
    const magicreach::Vec3 u = ref.cross(dir).normalized();
    const magicreach::Vec3 v = dir.cross(u).normalized();
    const double cone_len = 0.16;
    const double cone_r = cone_len * std::tan(std::clamp(task.approach.max_tilt_deg, 5.0, 80.0) * magicreach::kDeg2Rad);
    const magicreach::Vec3 apex = live_fk.tcp_position;
    const magicreach::Vec3 base_c = apex + dir * cone_len;

    auto cm = baseMarker("approach_cone", 20, visualization_msgs::msg::Marker::LINE_LIST);
    cm.scale.x = 0.004;
    cm.color = rgba(0.96f, 0.62f, 0.04f, 0.88f);
    constexpr int kSegs = 24;
    for (int i = 0; i < kSegs; ++i) {
      const double a0 = (2.0 * magicreach::kPi * i) / kSegs;
      const double a1 = (2.0 * magicreach::kPi * (i + 1)) / kSegs;
      const magicreach::Vec3 p0 = base_c + cone_r * (std::cos(a0) * u + std::sin(a0) * v);
      const magicreach::Vec3 p1 = base_c + cone_r * (std::cos(a1) * u + std::sin(a1) * v);
      cm.points.push_back(toPt(p0));
      cm.points.push_back(toPt(p1));
      if (i % 4 == 0) {
        cm.points.push_back(toPt(apex));
        cm.points.push_back(toPt(p0));
      }
    }
    arr.markers.push_back(std::move(cm));
  }

  // 3. Direct 3D Helical Tool-Z Spin Spiral Gizmo around tool0 +Z
  if (task.required_tool_z_spin_deg > 0.0) {
    const magicreach::Vec3 z = live_fk.tool_axis.normalized();
    const magicreach::Vec3 ref = (std::abs(z.x()) < 0.85) ? magicreach::Vec3::UnitX() : magicreach::Vec3::UnitY();
    const magicreach::Vec3 u = ref.cross(z).normalized();
    const magicreach::Vec3 v = z.cross(u).normalized();
    const double total_rad = 2.0 * task.required_tool_z_spin_deg * magicreach::kDeg2Rad;
    const int steps = std::max(24, static_cast<int>(task.required_tool_z_spin_deg / 6.0));

    auto sm = baseMarker("spin_spiral", 30, visualization_msgs::msg::Marker::LINE_STRIP);
    sm.scale.x = 0.005;
    sm.color = rgba(0.22f, 0.74f, 0.97f, 0.95f);
    for (int i = 0; i <= steps; ++i) {
      const double t = static_cast<double>(i) / steps;
      const double ang = (t - 0.5) * total_rad;
      const double axial = (t - 0.5) * 0.11;
      const magicreach::Vec3 p = live_fk.tcp_position + z * axial + 0.045 * (std::cos(ang) * u + std::sin(ang) * v);
      sm.points.push_back(toPt(p));
    }
    arr.markers.push_back(std::move(sm));
  }

  // 4. Scene Obstacles (translucent keep-out boxes)
  int32_t oid = 100;
  for (const auto& o : task.obstacles) {
    auto om = baseMarker("obstacles", oid++, visualization_msgs::msg::Marker::CUBE);
    om.pose.position = toPt(o.center);
    om.scale.x = o.size.x(); om.scale.y = o.size.y(); om.scale.z = o.size.z();
    if (o.kind == "table") om.color = rgba(0.15f, 0.20f, 0.30f, 0.65f);
    else om.color = rgba(0.92f, 0.35f, 0.15f, 0.38f);
    arr.markers.push_back(std::move(om));
  }

  // 5. Live Oriented Target Grid / Work Zone graphic (distinct geometry per shape!)
  if (task.target_zone.shape != "none" && !task.target_zone.shape.empty()) {
    const auto& tz = task.target_zone;
    const magicreach::Mat3 Rz =
        (Eigen::AngleAxisd(tz.rpy.z(), magicreach::Vec3::UnitZ()) *
         Eigen::AngleAxisd(tz.rpy.y(), magicreach::Vec3::UnitY()) *
         Eigen::AngleAxisd(tz.rpy.x(), magicreach::Vec3::UnitX()))
            .toRotationMatrix();

    auto surf = baseMarker("target_zone_box", 49, visualization_msgs::msg::Marker::TRIANGLE_LIST);
    surf.scale.x = surf.scale.y = surf.scale.z = 1.0;
    surf.color = rgba(0.22f, 0.74f, 0.97f, tz.shape == "surface" ? 0.24f : 0.13f);

    auto wire = baseMarker("target_zone_box", 50, visualization_msgs::msg::Marker::LINE_LIST);
    wire.scale.x = 0.005;
    wire.color = rgba(0.32f, 0.82f, 1.0f, 0.92f);

    auto pushTriDouble = [&](const magicreach::Vec3& a, const magicreach::Vec3& b, const magicreach::Vec3& c) {
      const auto pa = toPt(a), pb = toPt(b), pc = toPt(c);
      surf.points.push_back(pa); surf.points.push_back(pb); surf.points.push_back(pc);
      surf.points.push_back(pa); surf.points.push_back(pc); surf.points.push_back(pb);
    };
    auto pushQuadDouble = [&](const magicreach::Vec3& a, const magicreach::Vec3& b,
                              const magicreach::Vec3& c, const magicreach::Vec3& d) {
      pushTriDouble(a, b, c);
      pushTriDouble(a, c, d);
    };

    if (tz.shape == "cylinder") {
      // Smooth 32-segment oriented Cylinder shell + top/bottom caps + circular rings & 8 ribs
      constexpr int kSeg = 32;
      const double r = 0.5 * tz.size.x();
      const double hz = 0.5 * tz.size.z();
      const magicreach::Vec3 c_top = tz.center + Rz * magicreach::Vec3(0, 0, hz);
      const magicreach::Vec3 c_bot = tz.center + Rz * magicreach::Vec3(0, 0, -hz);
      for (int i = 0; i < kSeg; ++i) {
        const double a0 = 2.0 * magicreach::kPi * i / kSeg;
        const double a1 = 2.0 * magicreach::kPi * (i + 1) / kSeg;
        const magicreach::Vec3 t0 = tz.center + Rz * magicreach::Vec3(r * std::cos(a0), r * std::sin(a0), hz);
        const magicreach::Vec3 t1 = tz.center + Rz * magicreach::Vec3(r * std::cos(a1), r * std::sin(a1), hz);
        const magicreach::Vec3 b0 = tz.center + Rz * magicreach::Vec3(r * std::cos(a0), r * std::sin(a0), -hz);
        const magicreach::Vec3 b1 = tz.center + Rz * magicreach::Vec3(r * std::cos(a1), r * std::sin(a1), -hz);
        pushQuadDouble(b0, b1, t1, t0);
        pushTriDouble(c_top, t0, t1);
        pushTriDouble(c_bot, b1, b0);
        wire.points.push_back(toPt(t0)); wire.points.push_back(toPt(t1));
        wire.points.push_back(toPt(b0)); wire.points.push_back(toPt(b1));
        if (i % 4 == 0) {
          wire.points.push_back(toPt(b0)); wire.points.push_back(toPt(t0));
        }
      }
    } else if (tz.shape == "surface") {
      // Flat oriented 2D Surface plane: translucent quad + crisp perimeter + 4x4 interior grid mesh
      const double hx = 0.5 * tz.size.x();
      const double hy = 0.5 * tz.size.y();
      const magicreach::Vec3 p00 = tz.center + Rz * magicreach::Vec3(-hx, -hy, 0.0);
      const magicreach::Vec3 p10 = tz.center + Rz * magicreach::Vec3(+hx, -hy, 0.0);
      const magicreach::Vec3 p11 = tz.center + Rz * magicreach::Vec3(+hx, +hy, 0.0);
      const magicreach::Vec3 p01 = tz.center + Rz * magicreach::Vec3(-hx, +hy, 0.0);
      pushQuadDouble(p00, p10, p11, p01);
      constexpr int kDiv = 4;
      for (int i = 0; i <= kDiv; ++i) {
        const double f = -1.0 + 2.0 * static_cast<double>(i) / kDiv;
        wire.points.push_back(toPt(tz.center + Rz * magicreach::Vec3(f * hx, -hy, 0.0)));
        wire.points.push_back(toPt(tz.center + Rz * magicreach::Vec3(f * hx, +hy, 0.0)));
        wire.points.push_back(toPt(tz.center + Rz * magicreach::Vec3(-hx, f * hy, 0.0)));
        wire.points.push_back(toPt(tz.center + Rz * magicreach::Vec3(+hx, f * hy, 0.0)));
      }
    } else {
      // Oriented 3D Box: translucent 6-face shell + crisp 12-edge wireframe
      const double hx = 0.5 * tz.size.x();
      const double hy = 0.5 * tz.size.y();
      const double hz = 0.5 * tz.size.z();
      const magicreach::Vec3 c[8] = {
          tz.center + Rz * magicreach::Vec3(-hx, -hy, -hz),
          tz.center + Rz * magicreach::Vec3(+hx, -hy, -hz),
          tz.center + Rz * magicreach::Vec3(+hx, +hy, -hz),
          tz.center + Rz * magicreach::Vec3(-hx, +hy, -hz),
          tz.center + Rz * magicreach::Vec3(-hx, -hy, +hz),
          tz.center + Rz * magicreach::Vec3(+hx, -hy, +hz),
          tz.center + Rz * magicreach::Vec3(+hx, +hy, +hz),
          tz.center + Rz * magicreach::Vec3(-hx, +hy, +hz),
      };
      constexpr int kFaces[6][4] = {
          {0, 1, 2, 3}, {4, 5, 6, 7},
          {0, 1, 5, 4}, {2, 3, 7, 6},
          {1, 2, 6, 5}, {3, 0, 4, 7},
      };
      for (const auto& f : kFaces) {
        pushQuadDouble(c[f[0]], c[f[1]], c[f[2]], c[f[3]]);
      }
      constexpr int kE[12][2] = {
          {0, 1}, {1, 2}, {2, 3}, {3, 0},
          {4, 5}, {5, 6}, {6, 7}, {7, 4},
          {0, 4}, {1, 5}, {2, 6}, {3, 7},
      };
      for (const auto& e : kE) {
        wire.points.push_back(toPt(c[e[0]]));
        wire.points.push_back(toPt(c[e[1]]));
      }
    }
    if (!surf.points.empty()) arr.markers.push_back(std::move(surf));
    arr.markers.push_back(std::move(wire));

    // RGB local orientation triad at Target Zone center so Roll/Pitch/Yaw orientation is unmistakable
    auto axes = baseMarker("target_zone_box", 51, visualization_msgs::msg::Marker::LINE_LIST);
    axes.scale.x = 0.006;
    axes.color = rgba(1.0f, 1.0f, 1.0f, 0.95f);
    const double al = std::clamp(std::min(tz.size.x(), tz.size.y()) * 0.45, 0.06, 0.16);
    const magicreach::Vec3 ax_x = tz.center + Rz * magicreach::Vec3(al, 0, 0);
    const magicreach::Vec3 ax_y = tz.center + Rz * magicreach::Vec3(0, al, 0);
    const magicreach::Vec3 ax_z = tz.center + Rz * magicreach::Vec3(0, 0, al);
    axes.points = {toPt(tz.center), toPt(ax_x), toPt(tz.center), toPt(ax_y), toPt(tz.center), toPt(ax_z)};
    axes.colors = {
        rgba(0.95f, 0.25f, 0.25f, 0.95f), rgba(0.95f, 0.25f, 0.25f, 0.95f),
        rgba(0.15f, 0.85f, 0.40f, 0.95f), rgba(0.15f, 0.85f, 0.40f, 0.95f),
        rgba(0.25f, 0.55f, 0.98f, 0.95f), rgba(0.25f, 0.55f, 0.98f, 0.95f),
    };
    arr.markers.push_back(std::move(axes));
  }

  return arr;
}

visualization_msgs::msg::MarkerArray buildClearMarkersMsg(
    const std::string& frame_id,
    const rclcpp::Time& stamp) {
  visualization_msgs::msg::MarkerArray arr;
  visualization_msgs::msg::Marker del;
  del.header.stamp = stamp;
  del.header.frame_id = frame_id;
  del.action = visualization_msgs::msg::Marker::DELETEALL;
  arr.markers.push_back(del);
  return arr;
}

visualization_msgs::msg::MarkerArray buildReplayMarkersMsg(
    const std::vector<magicreach::ContinuousVolumeTour>& tours,
    int active_volume_idx,
    int active_point_idx,
    const magicreach::Vec3& current_tcp,
    const std::string& frame_id,
    const rclcpp::Time& stamp) {
  auto arr = buildClearMarkersMsg(frame_id, stamp);
  if (tours.empty()) return arr;

  const std::array<std_msgs::msg::ColorRGBA, 4> palette = {
      rgba(0.06f, 0.84f, 0.56f, 0.92f),  // Vol #1 emerald
      rgba(0.22f, 0.74f, 0.97f, 0.92f),  // Vol #2 sky
      rgba(0.98f, 0.68f, 0.12f, 0.92f),  // Vol #3 amber
      rgba(0.91f, 0.47f, 0.98f, 0.92f),  // Vol #4 fuchsia
  };

  auto baseMarker = [&](const std::string& ns, int32_t id, int32_t type) {
    visualization_msgs::msg::Marker m;
    m.header.stamp = stamp;
    m.header.frame_id = frame_id;
    m.ns = ns;
    m.id = id;
    m.type = type;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.orientation.w = 1.0;
    return m;
  };

  // 1. Sampled points across every continuous volume (color-coded by volume)
  auto pts_marker = baseMarker("replay_points", 1, visualization_msgs::msg::Marker::SPHERE_LIST);
  pts_marker.scale.x = pts_marker.scale.y = pts_marker.scale.z = 0.032;
  for (size_t vi = 0; vi < tours.size(); ++vi) {
    auto col = palette[vi % palette.size()];
    if (static_cast<int>(vi) != active_volume_idx) col.a = 0.40f;
    for (const auto& p : tours[vi].positions) {
      pts_marker.points.push_back(toPt(p));
      pts_marker.colors.push_back(col);
    }
  }
  arr.markers.push_back(std::move(pts_marker));

  // 2. Active continuous volume tour path & active target highlight
  if (active_volume_idx >= 0 && active_volume_idx < static_cast<int>(tours.size())) {
    const auto& tour = tours[static_cast<size_t>(active_volume_idx)];
    const auto vcol = palette[static_cast<size_t>(active_volume_idx) % palette.size()];

    if (tour.positions.size() >= 2) {
      auto path_m = baseMarker("replay_path", 2, visualization_msgs::msg::Marker::LINE_STRIP);
      path_m.scale.x = 0.006;
      path_m.color = vcol;
      for (const auto& p : tour.positions) path_m.points.push_back(toPt(p));
      arr.markers.push_back(std::move(path_m));
    }

    if (active_point_idx >= 0 && active_point_idx < static_cast<int>(tour.positions.size())) {
      const auto& target_p = tour.positions[static_cast<size_t>(active_point_idx)];
      auto tgt = baseMarker("replay_active", 3, visualization_msgs::msg::Marker::SPHERE);
      tgt.pose.position = toPt(target_p);
      tgt.scale.x = tgt.scale.y = tgt.scale.z = 0.056;
      tgt.color = rgba(1.0f, 0.96f, 0.35f, 0.95f);
      arr.markers.push_back(std::move(tgt));

      auto lbl = baseMarker("replay_label", 4, visualization_msgs::msg::Marker::TEXT_VIEW_FACING);
      lbl.pose.position = toPt(target_p + magicreach::Vec3(0.0, 0.0, 0.09));
      lbl.scale.z = 0.044;
      lbl.color = rgba(1.0f, 0.98f, 0.85f, 0.98f);
      lbl.text = "Vol #" + std::to_string(tour.volume_id) + " · Pose " +
                 std::to_string(active_point_idx + 1) + "/" +
                 std::to_string(tour.positions.size());
      arr.markers.push_back(std::move(lbl));
    }

    // Live TCP connector bead
    auto tcp_m = baseMarker("replay_tcp", 5, visualization_msgs::msg::Marker::SPHERE);
    tcp_m.pose.position = toPt(current_tcp);
    tcp_m.scale.x = tcp_m.scale.y = tcp_m.scale.z = 0.036;
    tcp_m.color = rgba(0.22f, 0.95f, 0.98f, 0.92f);
    arr.markers.push_back(std::move(tcp_m));
  }

  return arr;
}

sensor_msgs::msg::JointState buildJointStateMsg(
    const magicreach::IKinematicsModel& model,
    const Eigen::VectorXd& q,
    const Eigen::VectorXd& torques_nm,
    const rclcpp::Time& stamp) {
  sensor_msgs::msg::JointState js;
  js.header.stamp = stamp;
  const auto joints = model.joints();
  js.name.reserve(joints.size());
  js.position.reserve(joints.size());
  js.effort.reserve(joints.size());
  for (size_t i = 0; i < joints.size(); ++i) {
    js.name.push_back(joints[i].name);
    js.position.push_back(i < static_cast<size_t>(q.size()) ? q[static_cast<Eigen::Index>(i)] : 0.0);
    js.effort.push_back(i < static_cast<size_t>(torques_nm.size()) ? torques_nm[static_cast<Eigen::Index>(i)] : 0.0);
  }
  return js;
}

std::vector<geometry_msgs::msg::TransformStamped> buildAllLinkTransforms(
    const magicreach::PinocchioModel& model,
    const Eigen::VectorXd& q,
    const magicreach::MountConfig& mount,
    const std::string& world_frame,
    const rclcpp::Time& stamp) {
  const auto poses = model.computeAllBodyPosesWorld(q, mount);
  std::vector<geometry_msgs::msg::TransformStamped> tfs;
  tfs.reserve(poses.size());
  for (const auto& [link_name, T] : poses) {
    if (link_name == "universe" || link_name == world_frame) continue;
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = stamp;
    tf.header.frame_id = world_frame;
    tf.child_frame_id = link_name;
    tf.transform.translation.x = T.translation().x();
    tf.transform.translation.y = T.translation().y();
    tf.transform.translation.z = T.translation().z();
    const Eigen::Quaterniond quat(T.linear());
    tf.transform.rotation.x = quat.x();
    tf.transform.rotation.y = quat.y();
    tf.transform.rotation.z = quat.z();
    tf.transform.rotation.w = quat.w();
    tfs.push_back(std::move(tf));
  }
  return tfs;
}

visualization_msgs::msg::InteractiveMarker buildObstacleInteractiveMarker(
    const magicreach::ObstacleBox& obs,
    const std::string& frame_id) {
  visualization_msgs::msg::InteractiveMarker im;
  im.header.frame_id = frame_id;
  im.name = obs.id;
  im.description = obs.label;
  im.scale = static_cast<float>(std::max({0.25, obs.size.x(), obs.size.y(), obs.size.z()}) * 0.65);
  im.pose.position = toPt(obs.center);
  im.pose.orientation.w = 1.0;

  visualization_msgs::msg::Marker box;
  box.type = visualization_msgs::msg::Marker::CUBE;
  box.scale.x = obs.size.x();
  box.scale.y = obs.size.y();
  box.scale.z = obs.size.z();
  box.color = (obs.kind == "table") ? rgba(0.18f, 0.25f, 0.38f, 0.55f)
                                    : rgba(0.95f, 0.45f, 0.15f, 0.45f);

  visualization_msgs::msg::InteractiveMarkerControl box_ctrl;
  box_ctrl.always_visible = true;
  box_ctrl.interaction_mode = visualization_msgs::msg::InteractiveMarkerControl::MOVE_3D;
  box_ctrl.markers.push_back(box);
  im.controls.push_back(std::move(box_ctrl));

  auto addAxis = [&](const std::string& name, double ox, double oy, double oz, double ow) {
    visualization_msgs::msg::InteractiveMarkerControl c;
    c.name = name;
    c.orientation.x = ox; c.orientation.y = oy; c.orientation.z = oz; c.orientation.w = ow;
    c.interaction_mode = visualization_msgs::msg::InteractiveMarkerControl::MOVE_AXIS;
    im.controls.push_back(std::move(c));
  };
  addAxis("move_x", 1, 0, 0, 1);
  addAxis("move_y", 0, 0, 1, 1);
  addAxis("move_z", 0, 1, 0, 1);
  return im;
}

visualization_msgs::msg::InteractiveMarker buildWorkpieceInteractiveMarker(
    const std::string& label,
    const magicreach::Vec3& position,
    const magicreach::Vec3& rpy,
    const std::string& frame_id) {
  visualization_msgs::msg::InteractiveMarker im;
  im.header.frame_id = frame_id;
  im.name = "workpiece";
  im.description = label;
  im.scale = 0.22f;
  im.pose.position = toPt(position);
  const Eigen::Quaterniond q(
      Eigen::AngleAxisd(rpy.z(), magicreach::Vec3::UnitZ()) *
      Eigen::AngleAxisd(rpy.y(), magicreach::Vec3::UnitY()) *
      Eigen::AngleAxisd(rpy.x(), magicreach::Vec3::UnitX()));
  im.pose.orientation.x = q.x();
  im.pose.orientation.y = q.y();
  im.pose.orientation.z = q.z();
  im.pose.orientation.w = q.w();

  visualization_msgs::msg::Marker grab;
  grab.type = visualization_msgs::msg::Marker::SPHERE;
  grab.scale.x = 0.052;
  grab.scale.y = 0.052;
  grab.scale.z = 0.052;
  grab.color = rgba(0.13f, 0.83f, 0.93f, 0.72f);

  visualization_msgs::msg::InteractiveMarkerControl move3d_ctrl;
  move3d_ctrl.name = "move_3d";
  move3d_ctrl.always_visible = true;
  move3d_ctrl.interaction_mode = visualization_msgs::msg::InteractiveMarkerControl::MOVE_3D;
  move3d_ctrl.markers.push_back(std::move(grab));
  im.controls.push_back(std::move(move3d_ctrl));

  // Sleek custom arrow markers along local +X and -X (prevents chunky autocomplete geometry)
  auto addMoveAxis = [&](const std::string& name, double ox, double oy, double oz, double ow,
                         float r, float g, float b) {
    visualization_msgs::msg::InteractiveMarkerControl c;
    c.name = name;
    c.always_visible = true;
    c.orientation.x = ox;
    c.orientation.y = oy;
    c.orientation.z = oz;
    c.orientation.w = ow;
    c.interaction_mode = visualization_msgs::msg::InteractiveMarkerControl::MOVE_AXIS;

    for (double sign : {1.0, -1.0}) {
      visualization_msgs::msg::Marker arrow;
      arrow.type = visualization_msgs::msg::Marker::ARROW;
      arrow.scale.x = 0.012;
      arrow.scale.y = 0.028;
      arrow.scale.z = 0.042;
      arrow.color = rgba(r, g, b, 0.92f);
      geometry_msgs::msg::Point p0, p1;
      p0.x = sign * 0.04;
      p1.x = sign * 0.22;
      arrow.points.push_back(p0);
      arrow.points.push_back(p1);
      c.markers.push_back(std::move(arrow));
    }
    im.controls.push_back(std::move(c));
  };

  // Slim pickable flat triangle-ring in local Y-Z plane (replaces giant striped bands)
  auto addRotateAxis = [&](const std::string& name, double ox, double oy, double oz, double ow,
                           float r, float g, float b) {
    visualization_msgs::msg::InteractiveMarkerControl c;
    c.name = name;
    c.always_visible = true;
    c.orientation.x = ox;
    c.orientation.y = oy;
    c.orientation.z = oz;
    c.orientation.w = ow;
    c.interaction_mode = visualization_msgs::msg::InteractiveMarkerControl::ROTATE_AXIS;

    visualization_msgs::msg::Marker ring;
    ring.type = visualization_msgs::msg::Marker::TRIANGLE_LIST;
    ring.scale.x = 1.0;
    ring.scale.y = 1.0;
    ring.scale.z = 1.0;
    ring.color = rgba(r, g, b, 0.72f);
    constexpr int kSeg = 40;
    constexpr double r_in = 0.165;
    constexpr double r_out = 0.178;
    for (int i = 0; i < kSeg; ++i) {
      const double a0 = (2.0 * magicreach::kPi * i) / kSeg;
      const double a1 = (2.0 * magicreach::kPi * (i + 1)) / kSeg;
      geometry_msgs::msg::Point p00, p01, p10, p11;
      p00.y = r_in * std::cos(a0);  p00.z = r_in * std::sin(a0);
      p01.y = r_out * std::cos(a0); p01.z = r_out * std::sin(a0);
      p10.y = r_in * std::cos(a1);  p10.z = r_in * std::sin(a1);
      p11.y = r_out * std::cos(a1); p11.z = r_out * std::sin(a1);
      ring.points.push_back(p00); ring.points.push_back(p01); ring.points.push_back(p11);
      ring.points.push_back(p00); ring.points.push_back(p11); ring.points.push_back(p10);
      ring.points.push_back(p00); ring.points.push_back(p11); ring.points.push_back(p01);
      ring.points.push_back(p00); ring.points.push_back(p10); ring.points.push_back(p11);
    }
    c.markers.push_back(std::move(ring));
    im.controls.push_back(std::move(c));
  };

  addMoveAxis("move_x", 1, 0, 0, 1, 0.94f, 0.30f, 0.30f);
  addMoveAxis("move_y", 0, 0, 1, 1, 0.20f, 0.85f, 0.45f);
  addMoveAxis("move_z", 0, 1, 0, 1, 0.25f, 0.58f, 0.98f);
  addRotateAxis("rotate_x", 1, 0, 0, 1, 0.94f, 0.30f, 0.30f);
  addRotateAxis("rotate_y", 0, 0, 1, 1, 0.20f, 0.85f, 0.45f);
  addRotateAxis("rotate_z", 0, 1, 0, 1, 0.25f, 0.58f, 0.98f);
  return im;
}

visualization_msgs::msg::MarkerArray buildWorkpieceHeatmapMarkers(
    const magicreach::WorkpieceReachResult& wp,
    const std::string& frame_id,
    const rclcpp::Time& stamp) {
  visualization_msgs::msg::MarkerArray arr;
  visualization_msgs::msg::Marker del;
  del.header.stamp = stamp;
  del.header.frame_id = frame_id;
  del.action = visualization_msgs::msg::Marker::DELETEALL;
  arr.markers.push_back(del);

  const auto& mesh = wp.transformed_mesh;
  if (mesh.triangles.empty() || mesh.vertices.empty()) return arr;

  visualization_msgs::msg::Marker surf;
  surf.header.stamp = stamp;
  surf.header.frame_id = frame_id;
  surf.ns = "workpiece_mesh";
  surf.id = 1;
  surf.type = visualization_msgs::msg::Marker::TRIANGLE_LIST;
  surf.action = visualization_msgs::msg::Marker::ADD;
  surf.pose.orientation.w = 1.0;
  surf.scale.x = 1.0;
  surf.scale.y = 1.0;
  surf.scale.z = 1.0;
  surf.color = rgba(1.0f, 1.0f, 1.0f, 0.94f);
  surf.points.reserve(mesh.triangles.size() * 3);
  surf.colors.reserve(mesh.triangles.size() * 3);

  const bool has_vc = wp.vertex_colors.size() == mesh.vertices.size();
  for (const auto& tri : mesh.triangles) {
    for (int k = 0; k < 3; ++k) {
      const uint32_t vi = tri[static_cast<size_t>(k)];
      if (vi >= mesh.vertices.size()) continue;
      surf.points.push_back(toPt(mesh.vertices[vi]));
      if (has_vc) {
        const auto& c = wp.vertex_colors[vi];
        surf.colors.push_back(rgba(c[0], c[1], c[2], 0.94f));
      } else {
        surf.colors.push_back(rgba(0.10f, 0.78f, 0.45f, 0.92f));
      }
    }
  }
  arr.markers.push_back(std::move(surf));

  // Sampled surface normal lines (green=feasible, amber=reachable/blocked, red=unreachable)
  visualization_msgs::msg::Marker norms;
  norms.header.stamp = stamp;
  norms.header.frame_id = frame_id;
  norms.ns = "workpiece_normals";
  norms.id = 2;
  norms.type = visualization_msgs::msg::Marker::LINE_LIST;
  norms.action = visualization_msgs::msg::Marker::ADD;
  norms.pose.orientation.w = 1.0;
  norms.scale.x = 0.004;
  norms.color = rgba(1.0f, 1.0f, 1.0f, 0.85f);

  const size_t stride = wp.targets.size() > 80 ? (wp.targets.size() / 80) : 1;
  for (size_t i = 0; i < wp.targets.size(); i += stride) {
    const auto& t = wp.targets[i];
    const auto col = t.feasible
                         ? rgba(0.10f, 0.88f, 0.50f, 0.92f)
                         : (t.reachable ? rgba(0.98f, 0.65f, 0.12f, 0.92f)
                                        : rgba(0.95f, 0.25f, 0.28f, 0.92f));
    norms.points.push_back(toPt(t.position));
    norms.points.push_back(toPt(t.position + t.normal * 0.045));
    norms.colors.push_back(col);
    norms.colors.push_back(col);
  }
  arr.markers.push_back(std::move(norms));
  return arr;
}

visualization_msgs::msg::MarkerArray buildBasePlacementMarkers(
    const magicreach::BasePlacementResult& bp,
    const std::string& frame_id,
    const rclcpp::Time& stamp) {
  visualization_msgs::msg::MarkerArray arr;
  visualization_msgs::msg::Marker del;
  del.header.stamp = stamp;
  del.header.frame_id = frame_id;
  del.action = visualization_msgs::msg::Marker::DELETEALL;
  arr.markers.push_back(del);

  if (bp.cells.empty()) return arr;

  const double tile_sz = std::max(0.05, bp.cell_size_m * 0.88);
  visualization_msgs::msg::Marker tiles;
  tiles.header.stamp = stamp;
  tiles.header.frame_id = frame_id;
  tiles.ns = "base_heatmap";
  tiles.id = 1;
  tiles.type = visualization_msgs::msg::Marker::CUBE_LIST;
  tiles.action = visualization_msgs::msg::Marker::ADD;
  tiles.pose.orientation.w = 1.0;
  tiles.scale.x = tile_sz;
  tiles.scale.y = tile_sz;
  tiles.scale.z = 0.014;
  tiles.color = rgba(1.0f, 1.0f, 1.0f, 0.85f);

  for (const auto& cell : bp.cells) {
    if (!cell.valid || cell.coverage_pct <= 0.1) continue;
    const double frac = std::clamp(cell.coverage_pct / 100.0, 0.0, 1.0);
    const auto rgb = magicreach::reachScoreToRgb(frac * 0.78 + cell.mean_reach_score * 0.22, true);
    geometry_msgs::msg::Point p;
    p.x = cell.x;
    p.y = cell.y;
    p.z = cell.z + 0.008;
    tiles.points.push_back(p);
    tiles.colors.push_back(rgba(rgb[0], rgb[1], rgb[2], static_cast<float>(0.32 + 0.45 * frac)));
  }
  arr.markers.push_back(std::move(tiles));

  // Optimal base ring marker (cyan) + label
  visualization_msgs::msg::Marker ring;
  ring.header.stamp = stamp;
  ring.header.frame_id = frame_id;
  ring.ns = "base_optimal";
  ring.id = 2;
  ring.type = visualization_msgs::msg::Marker::LINE_STRIP;
  ring.action = visualization_msgs::msg::Marker::ADD;
  ring.pose.orientation.w = 1.0;
  ring.scale.x = 0.012;
  ring.color = rgba(0.13f, 0.83f, 0.93f, 0.98f);
  const double r_ring = std::max(0.08, tile_sz * 0.72);
  constexpr int kSeg = 28;
  for (int i = 0; i <= kSeg; ++i) {
    const double a = (2.0 * magicreach::kPi * i) / kSeg;
    ring.points.push_back(toPt(magicreach::Vec3(
        bp.best_position.x() + r_ring * std::cos(a),
        bp.best_position.y() + r_ring * std::sin(a),
        bp.best_position.z() + 0.025)));
  }
  arr.markers.push_back(std::move(ring));

  visualization_msgs::msg::Marker lbl;
  lbl.header.stamp = stamp;
  lbl.header.frame_id = frame_id;
  lbl.ns = "base_optimal";
  lbl.id = 3;
  lbl.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
  lbl.action = visualization_msgs::msg::Marker::ADD;
  lbl.pose.position = toPt(bp.best_position + magicreach::Vec3(0.0, 0.0, 0.14));
  lbl.pose.orientation.w = 1.0;
  lbl.scale.z = 0.055;
  lbl.color = rgba(0.13f, 0.83f, 0.93f, 1.0f);
  char buf[96];
  std::snprintf(buf, sizeof(buf), "Optimal Base %.0f%%", bp.best_coverage_pct);
  lbl.text = buf;
  arr.markers.push_back(std::move(lbl));
  return arr;
}

}  // namespace magicreach_ros
