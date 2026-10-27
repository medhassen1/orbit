#include "query.h"

#include <algorithm>
#include <cmath>

#include "collision.h"
#include "world.h"

namespace orbit {

namespace {

constexpr double kRayEps = 1e-12;

// First entry of the segment p + t d (t in [0, maxT]) into a disc at the origin.
bool rayCircle(double radius, Vec2 p, Vec2 d, double maxT, double& t, Vec2& normal) {
  const double a = dot(d, d);
  if (a < kRayEps) return false;
  const double b = dot(p, d);
  const double c = dot(p, p) - radius * radius;
  const double disc = b * b - a * c;
  if (disc < 0.0) return false;
  const double root = std::sqrt(disc);
  const double t0 = (-b - root) / a;  // entry
  if (t0 < 0.0 || t0 > maxT) return false;
  t = t0;
  normal = normalized(p + d * t0);
  return true;
}

// Entry of a local-frame segment into a polygon grown by its radius.
bool rayPolygon(const Shape& s, Vec2 p, Vec2 d, double maxT, double& tOut, Vec2& normal) {
  const std::vector<Vec2>& v = s.vertices();
  const std::vector<Vec2>& n = s.normals();
  const std::size_t count = v.size();
  const double r = s.radius();
  double best = maxT + 1.0;
  bool found = false;
  auto consider = [&](double t, Vec2 nrm) {
    if (t >= 0.0 && t <= maxT && t < best) {
      best = t;
      normal = nrm;
      found = true;
    }
  };
  // Entering through a side: the face plane pushed out by the radius, within the face's span.
  for (std::size_t i = 0; i < count; ++i) {
    const double denom = dot(n[i], d);
    if (denom >= -kRayEps) continue;  // moving away from, or along, this face
    const double t = (r - dot(n[i], p - v[i])) / denom;
    if (t < 0.0 || t > maxT) continue;
    const Vec2 q = p + d * t;
    const Vec2 edge = v[(i + 1) % count] - v[i];
    const double len = length(edge);
    const double along = dot(q - v[i], edge) / len;
    if (along >= -1e-9 && along <= len + 1e-9) consider(t, n[i]);
  }
  // Entering through a rounded corner: the circle around the vertex, within the corner's wedge.
  if (r > 0.0) {
    for (std::size_t i = 0; i < count; ++i) {
      const Vec2 prev = n[(i + count - 1) % count];
      const Vec2 next = n[i];
      double t;
      Vec2 nrm;
      if (!rayCircle(r, p - v[i], d, maxT, t, nrm)) continue;
      if (cross(prev, nrm) >= -1e-9 && cross(nrm, next) >= -1e-9) consider(t, nrm);
    }
  }
  tOut = best;
  return found;
}

}  // namespace

bool rayCastShape(const Shape& shape, const Transform& xf, Vec2 from, Vec2 to, double maxFraction, RayHit& hit) {
  const Vec2 d = to - from;
  const double len = length(d);
  if (len < kRayEps) return false;
  const Vec2 pLocal = xf.q.applyInv(from - xf.p);
  const Vec2 dLocal = xf.q.applyInv(d);
  if (shape.containsLocal(pLocal)) {
    hit.fraction = 0.0;
    hit.point = from;
    hit.normal = d / -len;
    hit.startedInside = true;
    return true;
  }
  double t = 0.0;
  Vec2 nLocal;
  const bool ok = shape.type() == ShapeType::Circle ? rayCircle(shape.radius(), pLocal, dLocal, maxFraction, t, nLocal)
                                                    : rayPolygon(shape, pLocal, dLocal, maxFraction, t, nLocal);
  if (!ok) return false;
  hit.fraction = t;
  hit.point = from + d * t;
  hit.normal = xf.q.apply(nLocal);
  hit.startedInside = false;
  return true;
}

bool rayCastBody(const Body& body, Vec2 from, Vec2 to, double maxFraction, RayHit& hit) {
  bool found = false;
  double limit = maxFraction;
  for (int i = 0; i < body.fixtureCount(); ++i) {
    RayHit h;
    if (!rayCastShape(body.fixtureShape(i), body.fixtureTransform(i), from, to, limit, h)) continue;
    // Nearest part wins; a ray that starts inside any part hits at fraction 0.
    if (!found || h.fraction < hit.fraction) hit = h;
    found = true;
    limit = hit.fraction;
  }
  if (found) hit.body = body.id;
  return found;
}

namespace {

bool visible(const Body& b, const QueryFilter& f) {
  if (b.id == f.ignoreBody) return false;
  if (b.sensor && !f.includeSensors) return false;
  if (!f.includeStatic && !b.isMovable()) return false;
  return (b.filter.category & f.mask) != 0;
}

}  // namespace

std::vector<RayHit> World::rayCast(Vec2 from, Vec2 to, RayMode mode, const QueryFilter& filter) const {
  std::vector<RayHit> hits;
  double limit = 1.0;
  for (const Body& b : bodies_) {
    if (!visible(b, filter)) continue;
    RayHit h;
    if (!rayCastBody(b, from, to, limit, h)) continue;
    if (mode == RayMode::Any) return {h};
    hits.push_back(h);
    if (mode == RayMode::Closest) limit = h.fraction;  // later bodies only count if nearer
  }
  std::sort(hits.begin(), hits.end(), [](const RayHit& a, const RayHit& b) {
    return a.fraction != b.fraction ? a.fraction < b.fraction : a.body < b.body;
  });
  if (mode == RayMode::Closest && hits.size() > 1) hits.resize(1);
  return hits;
}

bool World::rayCastClosest(Vec2 from, Vec2 to, RayHit& hit, const QueryFilter& filter) const {
  const std::vector<RayHit> hits = rayCast(from, to, RayMode::Closest, filter);
  if (hits.empty()) return false;
  hit = hits[0];
  return true;
}

std::vector<int> World::queryAABB(const AABB& box, const QueryFilter& filter) const {
  std::vector<int> out;
  for (const Body& b : bodies_) {
    if (visible(b, filter) && b.aabb().overlaps(box)) out.push_back(b.id);
  }
  return out;
}

std::vector<int> World::queryPoint(Vec2 p, const QueryFilter& filter) const {
  std::vector<int> out;
  for (const Body& b : bodies_) {
    if (visible(b, filter) && b.contains(p)) out.push_back(b.id);
  }
  return out;
}

std::vector<int> World::queryCircle(Vec2 center, double radius, const QueryFilter& filter) const {
  std::vector<int> out;
  BodyDef def;
  def.position = center;
  def.isStatic = true;
  Body probe = Body::create(Shape::circle(radius), def);
  probe.id = -1;
  const AABB box = probe.aabb();
  std::vector<Manifold> found;
  for (const Body& b : bodies_) {
    if (!visible(b, filter) || !b.aabb().overlaps(box)) continue;
    collideBodies(probe, b, found);
    // Contacts include a speculative margin; a query wants true overlap only.
    bool overlapping = false;
    for (const Manifold& m : found) {
      for (int i = 0; i < m.count; ++i) overlapping = overlapping || m.contacts[i].penetration > 0.0;
    }
    if (overlapping) out.push_back(b.id);
  }
  return out;
}

}  // namespace orbit
