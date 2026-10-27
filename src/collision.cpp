#include "collision.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace orbit {

bool collideCircles(const Body& a, const Body& b, Manifold& m) {
  const double ra = a.shape.radius();
  const double rb = b.shape.radius();
  const Vec2 d = b.position - a.position;
  const double r = ra + rb;
  const double distSq = lengthSq(d);
  if (distSq >= (r + kContactMargin) * (r + kContactMargin)) return false;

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
  const double circleRadius = circle.shape.radius();
  const double r = circleRadius + poly.shape.radius();  // the polygon's rounded skin counts as extra circle radius

  // Work in the polygon's local frame.
  const Vec2 center = poly.rot.applyInv(circle.position - poly.position);

  // Face with the greatest signed distance to the circle centre.
  double separation = -std::numeric_limits<double>::max();
  std::size_t face = 0;
  for (std::size_t i = 0; i < n; ++i) {
    double s = dot(norms[i], center - verts[i]);
    if (s > r + kContactMargin) return false;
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
      if (lengthSq(d) > (r + kContactMargin) * (r + kContactMargin)) return false;
      double dist = length(d);
      localNormal = d / dist;
      penetration = r - dist;
    } else if (d2 <= 0.0) {
      Vec2 d = center - v2;
      if (lengthSq(d) > (r + kContactMargin) * (r + kContactMargin)) return false;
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
  m.contacts[0] = {circle.position - m.normal * circleRadius, penetration};
  return true;
}

namespace {

// Greatest separation of any face of A against polygon B. Positive means a
// separating axis exists; the returned face index belongs to A.
double findLeastPenetration(int& faceIndex, const Body& A, const Body& B) {
  const std::vector<Vec2>& av = A.shape.vertices();
  const std::vector<Vec2>& an = A.shape.normals();
  double best = -std::numeric_limits<double>::max();
  faceIndex = 0;
  for (std::size_t i = 0; i < av.size(); ++i) {
    const Vec2 nB = B.rot.applyInv(A.rot.apply(an[i]));
    const Vec2 s = B.shape.support(-nB);
    const Vec2 vB = B.rot.applyInv(A.rot.apply(av[i]) + A.position - B.position);
    const double d = dot(nB, s - vB);
    if (d > best) {
      best = d;
      faceIndex = static_cast<int>(i);
    }
  }
  return best;
}

// Edge of the incident polygon most anti-parallel to the reference face.
void findIncidentFace(Vec2 v[2], std::uint32_t ids[2], const Body& ref, const Body& inc, int referenceIndex) {
  const Vec2 refNormal = inc.rot.applyInv(ref.rot.apply(ref.shape.normals()[static_cast<std::size_t>(referenceIndex)]));
  const std::vector<Vec2>& iv = inc.shape.vertices();
  const std::vector<Vec2>& in = inc.shape.normals();
  std::size_t incident = 0;
  double minDot = std::numeric_limits<double>::max();
  for (std::size_t i = 0; i < in.size(); ++i) {
    double d = dot(refNormal, in[i]);
    if (d < minDot) {
      minDot = d;
      incident = i;
    }
  }
  v[0] = inc.rot.apply(iv[incident]) + inc.position;
  v[1] = inc.rot.apply(iv[(incident + 1) % iv.size()]) + inc.position;
  ids[0] = static_cast<std::uint32_t>(incident);
  ids[1] = static_cast<std::uint32_t>((incident + 1) % iv.size());
}

// Points this far outside a side plane are still kept. Aligned boxes put
// corners exactly on the plane, and rounding noise must not drop them.
constexpr double kClipTolerance = 1e-7;

// Clip the segment face[0..1] against the half-plane dot(n, p) <= c. Each point
// keeps the id of the vertex it came from; a point made by clipping gets the id
// of the plane that cut it.
int clipSegment(Vec2 n, double c, Vec2 face[2], std::uint32_t ids[2], std::uint32_t planeId) {
  int sp = 0;
  Vec2 out[2] = {face[0], face[1]};
  std::uint32_t outIds[2] = {ids[0], ids[1]};
  const double d1 = dot(n, face[0]) - c;
  const double d2 = dot(n, face[1]) - c;
  if (d1 <= kClipTolerance) {
    outIds[sp] = ids[0];
    out[sp++] = face[0];
  }
  if (d2 <= kClipTolerance) {
    outIds[sp] = ids[1];
    out[sp++] = face[1];
  }
  if (sp < 2 && d1 * d2 < 0.0) {
    const double alpha = d1 / (d1 - d2);
    outIds[sp] = planeId;
    out[sp++] = face[0] + (face[1] - face[0]) * alpha;
  }
  face[0] = out[0];
  face[1] = out[1];
  ids[0] = outIds[0];
  ids[1] = outIds[1];
  return sp;
}

// Prefer polygon A as the reference unless B is clearly better; this keeps
// the choice stable frame to frame and avoids contact flicker.
bool biasGreater(double a, double b) { return a >= b * 0.95 + a * 0.01; }

}  // namespace

bool collidePolygons(const Body& a, const Body& b, Manifold& m) {
  // Rounded corners: the shapes touch when their cores are within the sum of the radii.
  const double ra = a.shape.radius();
  const double rb = b.shape.radius();
  const double skin = ra + rb;
  int faceA = 0, faceB = 0;
  const double penA = findLeastPenetration(faceA, a, b);
  if (penA >= kContactMargin + skin) return false;
  const double penB = findLeastPenetration(faceB, b, a);
  if (penB >= kContactMargin + skin) return false;

  const Body* ref;
  const Body* inc;
  int referenceIndex;
  bool flip;
  if (biasGreater(penB, penA)) {
    ref = &b;
    inc = &a;
    referenceIndex = faceB;
    flip = true;
  } else {
    ref = &a;
    inc = &b;
    referenceIndex = faceA;
    flip = false;
  }
  const double refRadius = flip ? rb : ra;
  const double incRadius = flip ? ra : rb;

  Vec2 incidentFace[2];
  std::uint32_t pointIds[2];
  findIncidentFace(incidentFace, pointIds, *ref, *inc, referenceIndex);

  const std::vector<Vec2>& rv = ref->shape.vertices();
  const std::size_t i1 = static_cast<std::size_t>(referenceIndex);
  const std::size_t i2 = (i1 + 1) % rv.size();
  const Vec2 v1 = ref->rot.apply(rv[i1]) + ref->position;
  const Vec2 v2 = ref->rot.apply(rv[i2]) + ref->position;

  const Vec2 sideNormal = normalized(v2 - v1);
  const Vec2 refFaceNormal(sideNormal.y, -sideNormal.x);
  const double refC = dot(refFaceNormal, v1);
  const double negSide = -dot(sideNormal, v1);
  const double posSide = dot(sideNormal, v2);
  const std::uint32_t faceId = (flip ? 0x40000000u : 0u) | (static_cast<std::uint32_t>(referenceIndex) << 12);

  // The incident edge is clipped to the span of the reference edge. When it lies entirely
  // beyond one end, the closest features are two corners; with sharp polygons the other
  // faces' axes already reject such a pair, but rounded corners still touch there, along
  // the line between the two corner centres.
  const Vec2 incidentBefore[2] = {incidentFace[0], incidentFace[1]};
  const std::uint32_t idsBefore[2] = {pointIds[0], pointIds[1]};
  const bool clipped = clipSegment(-sideNormal, negSide, incidentFace, pointIds, 0x100) == 2 &&
                       clipSegment(sideNormal, posSide, incidentFace, pointIds, 0x200) == 2;
  if (!clipped) {
    if (skin <= 0.0 || std::max(penA, penB) <= 0.0) return false;
    const double lo = dot(sideNormal, v1);
    const double u0 = dot(sideNormal, incidentBefore[0]);
    const double u1 = dot(sideNormal, incidentBefore[1]);
    const bool beyondStart = std::max(u0, u1) < lo + 1e-9;
    const Vec2 pr = beyondStart ? v1 : v2;
    const int k = distanceSq(pr, incidentBefore[0]) <= distanceSq(pr, incidentBefore[1]) ? 0 : 1;
    const Vec2 pi = incidentBefore[k];
    const Vec2 d = pi - pr;
    const double dist = length(d);
    if (dist > skin + kContactMargin) return false;
    const Vec2 n = dist > kEpsilon ? d / dist : refFaceNormal;
    const std::uint32_t refVertex = static_cast<std::uint32_t>(beyondStart ? i1 : i2);
    m.a = a.id;
    m.b = b.id;
    m.normal = flip ? -n : n;
    m.count = 1;
    const Vec2 point = (pr + pi + n * (refRadius - incRadius)) * 0.5;
    m.contacts[0] = {point, skin - dist, 0x10000000u | (flip ? 0x40000000u : 0u) | (refVertex << 12) | idsBefore[k]};
    return true;
  }

  m.a = a.id;
  m.b = b.id;
  m.normal = flip ? -refFaceNormal : refFaceNormal;
  m.count = 0;
  for (int i = 0; i < 2; ++i) {
    const double coreSeparation = dot(refFaceNormal, incidentFace[i]) - refC;
    const double separation = coreSeparation - skin;
    if (separation > kContactMargin) continue;
    // With rounded corners the surfaces, not the cores, meet: put the contact point halfway between them.
    const Vec2 point = skin > 0.0 ? incidentFace[i] - refFaceNormal * (0.5 * (coreSeparation + incRadius - refRadius)) : incidentFace[i];
    m.contacts[m.count++] = {point, -separation, faceId | pointIds[i]};
  }
  return m.count > 0;
}

bool collide(const Body& a, const Body& b, Manifold& m) {
  const bool ac = a.shape.type() == ShapeType::Circle;
  const bool bc = b.shape.type() == ShapeType::Circle;
  if (ac && bc) return collideCircles(a, b, m);
  if (!ac && !bc) return collidePolygons(a, b, m);
  if (ac) {
    // Circle first: collide with swapped roles, then flip so the normal still runs a -> b.
    if (!collidePolygonCircle(b, a, m)) return false;
    m.a = a.id;
    m.b = b.id;
    m.normal = -m.normal;
    return true;
  }
  return collidePolygonCircle(a, b, m);
}

}  // namespace orbit

namespace orbit {

namespace {

// A stand-in body for one part of a compound: the part's shape at the part's pose.
Body partView(const Body& body, int index) {
  Body v;
  v.id = body.id;
  const Fixture& f = body.fixtures[static_cast<std::size_t>(index)];
  const Transform xf = body.fixtureTransform(index);
  v.shape = f.shape;
  v.position = xf.p;
  v.rot = xf.q;
  v.angle = xf.q.angle();
  v.friction = f.friction;
  v.restitution = f.restitution;
  return v;
}

}  // namespace

void collideBodies(const Body& a, const Body& b, std::vector<Manifold>& out) {
  out.clear();
  if (!a.isCompound() && !b.isCompound()) {
    Manifold m;
    if (!collide(a, b, m)) return;
    m.friction = std::sqrt(a.friction * b.friction);
    m.restitution = std::max(a.restitution, b.restitution);
    out.push_back(m);
    return;
  }
  const int na = a.fixtureCount();
  const int nb = b.fixtureCount();
  // Views of the compound's parts are built once, not once per pair.
  std::vector<Body> viewsA, viewsB;
  if (a.isCompound()) {
    for (int i = 0; i < na; ++i) viewsA.push_back(partView(a, i));
  }
  if (b.isCompound()) {
    for (int j = 0; j < nb; ++j) viewsB.push_back(partView(b, j));
  }
  for (int i = 0; i < na; ++i) {
    const Body* pa = a.isCompound() ? &viewsA[static_cast<std::size_t>(i)] : &a;
    const AABB boxA = pa->aabb().expanded(kContactMargin);
    for (int j = 0; j < nb; ++j) {
      const Body* pb = b.isCompound() ? &viewsB[static_cast<std::size_t>(j)] : &b;
      if (!boxA.overlaps(pb->aabb())) continue;
      Manifold m;
      if (!collide(*pa, *pb, m)) continue;
      m.a = a.id;
      m.b = b.id;
      m.fixtureA = i;
      m.fixtureB = j;
      m.friction = std::sqrt(pa->friction * pb->friction);
      m.restitution = std::max(pa->restitution, pb->restitution);
      out.push_back(m);
    }
  }
}

}  // namespace orbit
