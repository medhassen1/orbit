#include "collision.h"

#include <limits>

namespace orbit {

bool collideCircles(const Body& a, const Body& b, Manifold& m) {
  const double ra = a.shape.radius();
  const double rb = b.shape.radius();
  const Vec2 d = b.position - a.position;
  const double r = ra + rb;
  const double distSq = lengthSq(d);
  if (distSq >= r * r) return false;

  m.a = a.id;
  m.b = b.id;
  m.count = 1;
  const double dist = std::sqrt(distSq);
  if (dist < kEpsilon) {
    // Concentric: pick an arbitrary but fixed axis so the result is deterministic.
    m.normal = {1, 0};
    m.contacts[0] = {a.position, r};
  } else {
    m.normal = d / dist;
    m.contacts[0] = {a.position + m.normal * ra, r - dist};
  }
  return true;
}
