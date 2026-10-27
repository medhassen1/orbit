#include "shape.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "rot.h"

namespace orbit {

Shape Shape::circle(double radius) {
  if (!(radius > 0.0)) throw std::invalid_argument("circle radius must be positive");
  Shape s;
  s.type_ = ShapeType::Circle;
  s.radius_ = radius;
  s.area_ = kPi * radius * radius;
  s.inertiaPerDensity_ = 0.5 * kPi * radius * radius * radius * radius;
  s.boundingRadius_ = radius;
  s.coreRadius_ = radius;
  return s;
}

Shape Shape::box(double width, double height) {
  if (!(width > 0.0) || !(height > 0.0)) throw std::invalid_argument("box dimensions must be positive");
  double hx = width * 0.5, hy = height * 0.5;
  return polygon({{-hx, -hy}, {hx, -hy}, {hx, hy}, {-hx, hy}});
}

namespace {

// Andrew's monotone chain; returns counter-clockwise hull without collinear points.
std::vector<Vec2> convexHull(std::vector<Vec2> pts) {
  std::sort(pts.begin(), pts.end(), [](Vec2 a, Vec2 b) { return a.x < b.x || (a.x == b.x && a.y < b.y); });
  pts.erase(std::unique(pts.begin(), pts.end()), pts.end());
  if (pts.size() < 3) return pts;
  std::vector<Vec2> hull(2 * pts.size());
  std::size_t k = 0;
  for (std::size_t i = 0; i < pts.size(); ++i) {
    while (k >= 2 && cross(hull[k - 1] - hull[k - 2], pts[i] - hull[k - 2]) <= kEpsilon) --k;
    hull[k++] = pts[i];
  }
  for (std::size_t i = pts.size() - 1, t = k + 1; i > 0; --i) {
    while (k >= t && cross(hull[k - 1] - hull[k - 2], pts[i - 1] - hull[k - 2]) <= kEpsilon) --k;
    hull[k++] = pts[i - 1];
  }
  hull.resize(k - 1);
  return hull;
}

}  // namespace

Shape Shape::polygon(const std::vector<Vec2>& points, double radius) {
  if (!(radius >= 0.0) || !std::isfinite(radius)) throw std::invalid_argument("polygon radius must not be negative");
  std::vector<Vec2> hull = convexHull(points);
  if (hull.size() < 3) throw std::invalid_argument("polygon needs at least three non-collinear points");
  if (static_cast<int>(hull.size()) > kMaxPolygonVertices) throw std::invalid_argument("polygon has too many vertices");
  Shape s;
  s.type_ = ShapeType::Polygon;
  s.vertices_ = std::move(hull);
  s.finishPolygon(radius);
  return s;
}

Shape Shape::roundedBox(double width, double height, double radius) {
  if (!(width > 0.0) || !(height > 0.0)) throw std::invalid_argument("box dimensions must be positive");
  if (!(radius > 0.0)) throw std::invalid_argument("rounded box radius must be positive");
  if (radius > 0.5 * std::min(width, height) + 1e-12) throw std::invalid_argument("rounded box radius is larger than half its shorter side");
  const double cw = width - 2.0 * radius;
  const double ch = height - 2.0 * radius;
  const double eps = 1e-9 * std::max(width, height);
  if (cw <= eps && ch <= eps) return circle(radius);
  if (ch <= eps) return capsule(cw, radius);
  if (cw <= eps) {
    // Taller than wide: a vertical capsule is a horizontal one turned a quarter turn.
    Shape s = capsule(ch, radius);
    for (Vec2& v : s.vertices_) v = {-v.y, v.x};
    for (Vec2& n : s.normals_) n = {-n.y, n.x};
    return s;
  }
  return polygon({{-cw / 2, -ch / 2}, {cw / 2, -ch / 2}, {cw / 2, ch / 2}, {-cw / 2, ch / 2}}, radius);
}

Shape Shape::capsule(double length, double radius) {
  if (!(length > 0.0)) throw std::invalid_argument("capsule length must be positive");
  if (!(radius > 0.0)) throw std::invalid_argument("capsule radius must be positive");
  Shape s;
  s.type_ = ShapeType::Polygon;
  s.vertices_ = {{-0.5 * length, 0.0}, {0.5 * length, 0.0}};
  s.finishPolygon(radius);
  return s;
}

void Shape::finishPolygon(double radius) {
  const std::size_t n = vertices_.size();
  // Area and centroid via a triangle fan from the first vertex. (A two-vertex
  // core is a segment with no area; its centre is the midpoint.)
  Vec2 origin = vertices_[0];
  double area = 0.0;
  Vec2 centroid{0, 0};
  if (n == 2) {
    centroid = (vertices_[0] + vertices_[1]) * 0.5;
  } else {
    for (std::size_t i = 1; i + 1 < n; ++i) {
      Vec2 e1 = vertices_[i] - origin;
      Vec2 e2 = vertices_[i + 1] - origin;
      double tri = 0.5 * cross(e1, e2);
      area += tri;
      centroid += (e1 + e2) * (tri / 3.0);
    }
    centroid = centroid / area + origin;
  }
  area_ = area;
  centroidOffset_ = centroid;
  for (Vec2& v : vertices_) v -= centroid;

  // Second moment of area about the centroid (unit density).
  double inertia = 0.0;
  if (n >= 3) {
    for (std::size_t i = 0; i < n; ++i) {
      Vec2 p = vertices_[i];
      Vec2 q = vertices_[(i + 1) % n];
      double d = cross(p, q);
      double intx2 = p.x * p.x + q.x * p.x + q.x * q.x;
      double inty2 = p.y * p.y + q.y * p.y + q.y * q.y;
      inertia += (0.25 / 3.0) * d * (intx2 + inty2);
    }
  }
  inertiaPerDensity_ = inertia;

  normals_.resize(n);
  for (std::size_t i = 0; i < n; ++i) {
    Vec2 edge = vertices_[(i + 1) % n] - vertices_[i];
    normals_[i] = normalized(Vec2(edge.y, -edge.x));
  }
  radius_ = radius;
  if (radius > 0.0) addSkin(area, inertia);

  boundingRadius_ = 0.0;
  coreRadius_ = std::numeric_limits<double>::max();
  for (std::size_t i = 0; i < n; ++i) {
    boundingRadius_ = std::max(boundingRadius_, length(vertices_[i]));
    coreRadius_ = std::min(coreRadius_, dot(normals_[i], vertices_[i]));
  }
  boundingRadius_ += radius_;
  coreRadius_ += radius_;
}

// Adds the band of width `radius_` around the core: a rectangle along every edge
// and a circular sector at every corner. Area, centroid and inertia of the whole
// shape are accumulated about the core centroid, then the vertices are recentred
// on the new centre of mass (the band is not spread evenly, so it moves).
void Shape::addSkin(double coreArea, double coreInertia) {
  const std::size_t n = vertices_.size();
  const double r = radius_;
  double total = coreArea;
  Vec2 moment{0, 0};              // area-weighted sum of centroids; the core's is at the origin
  double inertiaAboutOrigin = coreInertia;

  for (std::size_t i = 0; i < n; ++i) {
    const Vec2 p = vertices_[i];
    const Vec2 q = vertices_[(i + 1) % n];
    const double len = length(q - p);
    const Vec2 c = (p + q) * 0.5 + normals_[i] * (0.5 * r);
    const double a = len * r;
    total += a;
    moment += c * a;
    inertiaAboutOrigin += a * (len * len + r * r) / 12.0 + a * lengthSq(c);
  }
  for (std::size_t i = 0; i < n; ++i) {
    const Vec2 prev = normals_[(i + n - 1) % n];
    const Vec2 next = normals_[i];
    const double theta = std::atan2(std::fabs(cross(prev, next)), dot(prev, next));  // exterior angle in [0, pi]
    if (theta <= 0.0) continue;
    const double a = 0.5 * theta * r * r;
    const Vec2 bisector = Rot(0.5 * theta).apply(prev);
    const double d = 4.0 * r * std::sin(0.5 * theta) / (3.0 * theta);  // apex to sector centroid
    const Vec2 c = vertices_[i] + bisector * d;
    const double aboutApex = 0.25 * theta * r * r * r * r;
    const double aboutCentroid = aboutApex - a * d * d;
    total += a;
    moment += c * a;
    inertiaAboutOrigin += aboutCentroid + a * lengthSq(c);
  }

  const Vec2 centre = moment / total;
  area_ = total;
  inertiaPerDensity_ = inertiaAboutOrigin - total * lengthSq(centre);
  centroidOffset_ += centre;
  for (Vec2& v : vertices_) v -= centre;
}

AABB Shape::computeAABB(const Transform& xf) const {
  if (type_ == ShapeType::Circle) return AABB::fromCircle(xf.p, radius_);
  Vec2 lo = xf.apply(vertices_[0]);
  Vec2 hi = lo;
  for (std::size_t i = 1; i < vertices_.size(); ++i) {
    Vec2 w = xf.apply(vertices_[i]);
    lo = minVec(lo, w);
    hi = maxVec(hi, w);
  }
  return AABB(lo, hi).expanded(radius_);
}

int Shape::supportIndex(Vec2 dir) const {
  int best = 0;
  double bestDot = dot(vertices_[0], dir);
  for (std::size_t i = 1; i < vertices_.size(); ++i) {
    double d = dot(vertices_[i], dir);
    if (d > bestDot) {
      bestDot = d;
      best = static_cast<int>(i);
    }
  }
  return best;
}

std::vector<Vec2> Shape::outline(int arcSegmentsPerQuarter) const {
  if (type_ == ShapeType::Circle) {
    const int n = std::max(8, 4 * arcSegmentsPerQuarter);
    std::vector<Vec2> pts;
    for (int i = 0; i < n; ++i) pts.push_back(Rot(2.0 * kPi * i / n).apply({radius_, 0.0}));
    return pts;
  }
  if (radius_ <= 0.0) return vertices_;
  const std::size_t n = vertices_.size();
  std::vector<Vec2> pts;
  for (std::size_t i = 0; i < n; ++i) {
    // Arc around vertex i, from the previous edge's normal to this edge's normal.
    const Vec2 prev = normals_[(i + n - 1) % n];
    const Vec2 next = normals_[i];
    const double theta = std::atan2(std::fabs(cross(prev, next)), dot(prev, next));
    const int steps = std::max(1, static_cast<int>(std::ceil(theta / (0.5 * kPi) * arcSegmentsPerQuarter)));
    for (int k = 0; k <= steps; ++k) {
      const double a = theta * static_cast<double>(k) / steps;
      pts.push_back(vertices_[i] + Rot(a).apply(prev) * radius_);
    }
  }
  return pts;
}

bool Shape::containsLocal(Vec2 p) const {
  if (type_ == ShapeType::Circle) return lengthSq(p) <= radius_ * radius_;
  bool insideCore = true;
  for (std::size_t i = 0; i < vertices_.size(); ++i) {
    if (dot(normals_[i], p - vertices_[i]) > 0.0) {
      insideCore = false;
      break;
    }
  }
  if (insideCore && vertices_.size() >= 3) return true;
  if (radius_ <= 0.0) return false;
  // Within `radius_` of the core boundary.
  double best = std::numeric_limits<double>::max();
  for (std::size_t i = 0; i < vertices_.size(); ++i) {
    const Vec2 a = vertices_[i];
    const Vec2 b = vertices_[(i + 1) % vertices_.size()];
    const Vec2 ab = b - a;
    const double t = clampValue(dot(p - a, ab) / lengthSq(ab), 0.0, 1.0);
    best = std::min(best, distance(p, a + ab * t));
  }
  return best <= radius_;
}

}  // namespace orbit
