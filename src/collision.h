#pragma once

#include "body.h"

namespace orbit {

struct Contact {
  Vec2 point;               // world-space contact position
  double penetration = 0.0; // overlap depth along the normal, >= 0
};

// Contact manifold between two bodies. The normal points from a to b.
struct Manifold {
  int a = -1;
  int b = -1;
  Vec2 normal{0, 0};
  Contact contacts[2];
  int count = 0;
};

// Narrowphase dispatch. Returns true and fills the manifold when the bodies overlap.
bool collide(const Body& a, const Body& b, Manifold& m);

bool collideCircles(const Body& a, const Body& b, Manifold& m);
// poly must hold a polygon and circle a circle; the normal points from poly to circle.
bool collidePolygonCircle(const Body& poly, const Body& circle, Manifold& m);
// Separating axis test with reference/incident face clipping.
bool collidePolygons(const Body& a, const Body& b, Manifold& m);

}  // namespace orbit
