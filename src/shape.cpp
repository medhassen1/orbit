#include "shape.h"

#include <algorithm>
#include <limits>
#include <stdexcept>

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

Shape Shape::polygon(const std::vector<Vec2>& points) {
  std::vector<Vec2> hull = convexHull(points);
  if (hull.size() < 3) throw std::invalid_argument("polygon needs at least three non-collinear points");
  if (static_cast<int>(hull.size()) > kMaxPolygonVertices) throw std::invalid_argument("polygon has too many vertices");
  Shape s;
  s.type_ = ShapeType::Polygon;
  s.vertices_ = std::move(hull);
  s.finishPolygon();
  return s;
}

void Shape::finishPolygon() {
  // Area and centroid via a triangle fan from the first vertex.
  Vec2 origin = vertices_[0];
  double area = 0.0;
  Vec2 centroid{0, 0};
  for (std::size_t i = 1; i + 1 < vertices_.size(); ++i) {
    Vec2 e1 = vertices_[i] - origin;
    Vec2 e2 = vertices_[i + 1] - origin;
    double tri = 0.5 * cross(e1, e2);
    area += tri;
    centroid += (e1 + e2) * (tri / 3.0);
  }
  centroid = centroid / area + origin;
  area_ = area;
  centroidOffset_ = centroid;
  for (Vec2& v : vertices_) v -= centroid;

  // Second moment of area about the centroid (unit density).
  double inertia = 0.0;
  for (std::size_t i = 0; i < vertices_.size(); ++i) {
    Vec2 p = vertices_[i];
    Vec2 q = vertices_[(i + 1) % vertices_.size()];
    double d = cross(p, q);
    double intx2 = p.x * p.x + q.x * p.x + q.x * q.x;
    double inty2 = p.y * p.y + q.y * p.y + q.y * q.y;
    inertia += (0.25 / 3.0) * d * (intx2 + inty2);
  }
  inertiaPerDensity_ = inertia;

  normals_.resize(vertices_.size());
  boundingRadius_ = 0.0;
  coreRadius_ = std::numeric_limits<double>::max();
  for (std::size_t i = 0; i < vertices_.size(); ++i) {
    Vec2 edge = vertices_[(i + 1) % vertices_.size()] - vertices_[i];
    normals_[i] = normalized(Vec2(edge.y, -edge.x));
    boundingRadius_ = std::max(boundingRadius_, length(vertices_[i]));
    coreRadius_ = std::min(coreRadius_, dot(normals_[i], vertices_[i]));
  }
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
  return {lo, hi};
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

bool Shape::containsLocal(Vec2 p) const {
  if (type_ == ShapeType::Circle) return lengthSq(p) <= radius_ * radius_;
  for (std::size_t i = 0; i < vertices_.size(); ++i) {
    if (dot(normals_[i], p - vertices_[i]) > 0.0) return false;
  }
  return true;
}

}  // namespace orbit
