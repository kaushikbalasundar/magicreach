#pragma once

#include "magicreach/core/ports.hpp"

namespace magicreach {

/**
 * Coal (FCL) backed 3D collision checker for both:
 *   1. Link-vs-link and distal-link-vs-base-housing capsule self-collision
 *   2. Link-vs-scene-obstacle box collision
 * Uses coal::Capsule, coal::Box, coal::Sphere, and coal::collide().
 */
class CoalCollisionChecker final : public ICollisionChecker {
 public:
  CoalCollisionChecker() = default;

  [[nodiscard]] CollisionResult checkSelfCollision(
      const ForwardKinematicsState& fk) const override;

  [[nodiscard]] CollisionResult checkAllCollisions(
      const ForwardKinematicsState& fk,
      std::span<const ObstacleBox> obstacles,
      double link_radius = 0.025,
      double required_clearance_m = 0.0) const override;
};

}  // namespace magicreach
