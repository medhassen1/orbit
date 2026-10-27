#pragma once

#include <cstdint>
#include <vector>

#include "body.h"

namespace orbit {

// Contacts are reported slightly before shapes touch so resting bodies never
// lose contact between steps. The solver lets such "speculative" contacts
// close their remaining gap but not cross it.
constexpr double kContactMargin = 0.02;

struct Contact {
  Vec2 point;                // world-space contact position
  double penetration = 0.0;  // overlap depth along the normal; negative = gap within the margin
  // Names the geometric feature that produced the point (which face is the
  // reference, which vertex or clip plane made it), so the same physical contact
  // keeps the same id from step to step. The solver uses it to match cached impulses.
  std::uint32_t id = 0;
};

// Contact manifold between two bodies. The normal points from a to b.
struct Manifold {
  int a = -1;
  int b = -1;
  Vec2 normal{0, 0};
  Contact contacts[2];
  int count = 0;
  // Which part of each body the contact is on; 0 for ordinary bodies (see Body::fixtures).
  int fixtureA = 0;
  int fixtureB = 0;
  // Surface properties of the two shapes that touch, combined: friction is the geometric
  // mean, restitution the larger. Filled in by collideBodies (and left 0 by collide).
  double friction = 0.0;
  double restitution = 0.0;
};

// Narrowphase dispatch for two single shapes. Returns true and fills the manifold when
// they overlap. Friction and restitution are left for the caller.
bool collide(const Body& a, const Body& b, Manifold& m);

// Collides two whole bodies, part by part for compound bodies, and appends one manifold
// per touching pair of parts (cleared first). Fills in the fixture ids and the
// combined friction and restitution of the parts that touch.
void collideBodies(const Body& a, const Body& b, std::vector<Manifold>& out);

bool collideCircles(const Body& a, const Body& b, Manifold& m);
// poly must hold a polygon and circle a circle; the normal points from poly to circle.
bool collidePolygonCircle(const Body& poly, const Body& circle, Manifold& m);
// Separating axis test with reference/incident face clipping.
bool collidePolygons(const Body& a, const Body& b, Manifold& m);

}  // namespace orbit
