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

bool collidePolygonCircle(const Body& poly, const Body& circle, Manifold& m) {
  const std::vector<Vec2>& verts = poly.shape.vertices();
  const std::vector<Vec2>& norms = poly.shape.normals();
  const std::size_t n = verts.size();
  const double r = circle.shape.radius();

  // Work in the polygon's local frame.
  const Vec2 center = poly.rot.applyInv(circle.position - poly.position);

  // Face with the greatest signed distance to the circle centre.
  double separation = -std::numeric_limits<double>::max();
  std::size_t face = 0;
  for (std::size_t i = 0; i < n; ++i) {
    double s = dot(norms[i], center - verts[i]);
    if (s > r) return false;
    if (s > separation) {
      separation = s;
      face = i;
    }
  }

  const Vec2 v1 = verts[face];
  const Vec2 v2 = verts[(face + 1) % n];
  Vec2 localNormal;
  double penetration;

  if (separation < kEpsilon) {
    // Centre is inside the polygon: push out through the nearest face.
    localNormal = norms[face];
    penetration = r - separation;
  } else {
    const double d1 = dot(center - v1, v2 - v1);
    const double d2 = dot(center - v2, v1 - v2);
    if (d1 <= 0.0) {
      // Closest feature is vertex v1.
      Vec2 d = center - v1;
      if (lengthSq(d) > r * r) return false;
      double dist = length(d);
      localNormal = d / dist;
      penetration = r - dist;
    } else if (d2 <= 0.0) {
      Vec2 d = center - v2;
      if (lengthSq(d) > r * r) return false;
      double dist = length(d);
      localNormal = d / dist;
      penetration = r - dist;
    } else {
      localNormal = norms[face];
      penetration = r - separation;
    }
  }

  m.a = poly.id;
  m.b = circle.id;
  m.count = 1;
  m.normal = poly.rot.apply(localNormal);
  m.contacts[0] = {circle.position - m.normal * r, penetration};
  return true;
}
