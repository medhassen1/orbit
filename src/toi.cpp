#include "toi.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "rot.h"

namespace orbit {

namespace {

constexpr int kMaxToiIterations = 40;

// Distance from circle centre `c` (in the polygon's local frame) to the polygon,
// positive outside and negative inside, and the direction from polygon to circle.
double polygonPointDistance(const Shape& poly, Vec2 c, Vec2& dirLocal) {
  const std::vector<Vec2>& v = poly.vertices();
  const std::vector<Vec2>& n = poly.normals();
  const std::size_t count = v.size();
  double best = -std::numeric_limits<double>::max();
  std::size_t face = 0;
  for (std::size_t i = 0; i < count; ++i) {
    const double s = dot(n[i], c - v[i]);
    if (s > best) {
      best = s;
      face = i;
    }
  }
  if (best <= 0.0) {
    dirLocal = n[face];
    return best;
  }
  const Vec2 v1 = v[face];
  const Vec2 v2 = v[(face + 1) % count];
  if (dot(c - v1, v2 - v1) <= 0.0) {
    dirLocal = normalized(c - v1);
    return distance(c, v1);
  }
  if (dot(c - v2, v1 - v2) <= 0.0) {
    dirLocal = normalized(c - v2);
    return distance(c, v2);
  }
  dirLocal = n[face];
  return best;
}

// Gap between a polygon and a circle; axis runs from polygon to circle.
double polygonCircleSeparation(const Shape& poly, Vec2 pp, double ap, const Shape& circle, Vec2 pc, Vec2& axis) {
  const Rot r(ap);
  Vec2 dirLocal;
  const double d = polygonPointDistance(poly, r.applyInv(pc - pp), dirLocal);
  axis = r.apply(dirLocal);
  return d - circle.radius() - poly.radius();
}

// Largest separation over the faces of `a`, measured against polygon `b`.
double faceSeparation(const Shape& a, Vec2 pa, const Rot& ra, const Shape& b, Vec2 pb, const Rot& rb, Vec2& axis) {
  const std::vector<Vec2>& av = a.vertices();
  const std::vector<Vec2>& an = a.normals();
  double best = -std::numeric_limits<double>::max();
  for (std::size_t i = 0; i < av.size(); ++i) {
    const Vec2 nWorld = ra.apply(an[i]);
    const Vec2 nB = rb.applyInv(nWorld);
    const Vec2 support = b.support(-nB);
    const Vec2 sWorld = pb + rb.apply(support);
    const Vec2 vWorld = pa + ra.apply(av[i]);
    const double s = dot(nWorld, sWorld - vWorld);
    if (s > best) {
      best = s;
      axis = nWorld;
    }
  }
  return best;
}

// For a pair that already touches: finds the first time during the step at which
// the shapes would sink deeper than `allowance`, which a fast spin or a glancing
// blow can do even though the contact solver zeroes the speed at the touching point.
TimeOfImpact touchingSweep(const Shape& a, const Sweep& sa, const Shape& b, const Sweep& sb, double allowance) {
  constexpr int kSamples = 8;
  constexpr int kBisections = 24;
  TimeOfImpact out;
  Vec2 axis;
  auto gapAt = [&](double t) {
    return shapeSeparation(a, sa.positionAt(t), sa.angleAt(t), b, sb.positionAt(t), sb.angleAt(t), axis);
  };
  if (gapAt(0.0) < -allowance) return out;  // already deep: contact resolution owns this
  double lo = 0.0;
  for (int k = 1; k <= kSamples; ++k) {
    const double t = static_cast<double>(k) / kSamples;
    ++out.iterations;
    if (gapAt(t) >= -allowance) {
      lo = t;
      continue;
    }
    double hi = t;
    for (int i = 0; i < kBisections; ++i) {
      const double mid = 0.5 * (lo + hi);
      if (gapAt(mid) >= -allowance) lo = mid;
      else hi = mid;
    }
    out.hit = true;
    out.t = lo;
    return out;
  }
  return out;
}

}  // namespace

double shapeSeparation(const Shape& a, Vec2 pa, double angleA, const Shape& b, Vec2 pb, double angleB, Vec2& axis) {
  const bool ac = a.type() == ShapeType::Circle;
  const bool bc = b.type() == ShapeType::Circle;
  if (ac && bc) {
    const Vec2 d = pb - pa;
    const double dist = length(d);
    axis = dist > kEpsilon ? d / dist : Vec2(1, 0);
    return dist - a.radius() - b.radius();
  }
  if (!ac && bc) return polygonCircleSeparation(a, pa, angleA, b, pb, axis);
  if (ac && !bc) {
    const double s = polygonCircleSeparation(b, pb, angleB, a, pa, axis);
    axis = -axis;
    return s;
  }
  const Rot ra(angleA);
  const Rot rb(angleB);
  Vec2 axisA, axisB;
  const double sa = faceSeparation(a, pa, ra, b, pb, rb, axisA);
  const double sb = faceSeparation(b, pb, rb, a, pa, ra, axisB);
  // Rounded corners push the surfaces out by their radii. (The face axes give a lower
  // bound on the distance between the cores, so near a rounded corner this errs on
  // the side of a smaller gap, which the sweep treats as safe.)
  const double skin = a.radius() + b.radius();
  if (sa >= sb) {
    axis = axisA;
    return sa - skin;
  }
  axis = -axisB;
  return sb - skin;
}

TimeOfImpact timeOfImpact(const Shape& a, const Sweep& sa, const Shape& b, const Sweep& sb, double target) {
  TimeOfImpact out;
  const double tolerance = 0.1 * target;
  const double rotationBound = std::fabs(sa.angularVelocity) * a.boundingRadius() + std::fabs(sb.angularVelocity) * b.boundingRadius();
  double t = 0.0;
  for (int it = 0; it < kMaxToiIterations; ++it) {
    out.iterations = it + 1;
    Vec2 axis;
    const double gap = shapeSeparation(a, sa.positionAt(t), sa.angleAt(t), b, sb.positionAt(t), sb.angleAt(t), axis);
    if (gap <= target + tolerance) {
      if (it == 0) {
        const double allowance = clampValue(0.5 * std::min(a.coreRadius(), b.coreRadius()), 0.01, 0.05);
        return touchingSweep(a, sa, b, sb, allowance);
      }
      out.hit = true;
      out.t = t;
      return out;
    }
    const double closing = std::max(0.0, dot(sa.velocity - sb.velocity, axis));
    const double speed = (closing + rotationBound) * sa.dt;  // metres the gap can shrink in the whole step
    if (speed <= 1e-12) return out;
    t += (gap - target) / speed;
    if (t >= 1.0) return out;
  }
  // Out of iterations: t is still safe (the gap there is at least `target`), so clamp to it.
  out.hit = true;
  out.t = t;
  return out;
}

}  // namespace orbit
