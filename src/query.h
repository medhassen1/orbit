#pragma once

#include <cstdint>
#include <vector>

#include "aabb.h"
#include "body.h"

namespace orbit {

// Where a ray first meets a body.
struct RayHit {
  int body = -1;
  double fraction = 0.0;  // along the ray: 0 at the start point, 1 at the end point
  Vec2 point;             // world-space hit position
  Vec2 normal;            // outward surface normal at the hit; for a ray that starts inside, the reverse of the ray direction
  bool startedInside = false;
};

// Which hits a ray cast returns.
enum class RayMode {
  Closest,  // at most one hit: the nearest
  Any,      // at most one hit: whichever is found first (cheapest, for line-of-sight checks)
  All,      // every body the ray meets, nearest first
};

// Restricts what a query can see.
struct QueryFilter {
  std::uint32_t mask = 0xFFFFFFFFu;  // only bodies whose category overlaps these bits are considered
  bool includeSensors = false;       // sensors detect overlaps but are not solid, so rays pass through them by default
  bool includeStatic = true;
  int ignoreBody = -1;               // e.g. the body that fired the ray
};

// Ray against one body's shape. Returns false on a miss or when the hit lies
// beyond `maxFraction`.
bool rayCastBody(const Body& body, Vec2 from, Vec2 to, double maxFraction, RayHit& hit);

// Ray against one shape placed at `xf`; the hit's body field is left unset.
bool rayCastShape(const Shape& shape, const Transform& xf, Vec2 from, Vec2 to, double maxFraction, RayHit& hit);

}  // namespace orbit
