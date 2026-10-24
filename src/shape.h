#pragma once

#include <vector>

#include "aabb.h"
#include "transform.h"
#include "vec2.h"

namespace orbit {

enum class ShapeType { Circle, Polygon };

constexpr int kMaxPolygonVertices = 64;

// Collision geometry in the body's local frame. Polygon vertices are stored
// counter-clockwise and centred on the polygon's centroid, so the body origin
// is always the centre of mass.
class Shape {
 public:
  static Shape circle(double radius);
  static Shape box(double width, double height);
  // Builds the convex hull of the points. Throws std::invalid_argument when
  // fewer than three non-collinear points remain or there are too many.
  static Shape polygon(const std::vector<Vec2>& points);

  ShapeType type() const { return type_; }
  double radius() const { return radius_; }
  const std::vector<Vec2>& vertices() const { return vertices_; }
  const std::vector<Vec2>& normals() const { return normals_; }
  int vertexCount() const { return static_cast<int>(vertices_.size()); }

  // Offset from the original polygon input frame to the centroid. The body
  // must be placed at position + rot * centroidOffset to keep the geometry
  // where the author drew it. Zero for circles and boxes.
  Vec2 centroidOffset() const { return centroidOffset_; }

  double area() const { return area_; }
  // Moment of inertia about the centre of mass for unit density.
  double inertiaPerDensity() const { return inertiaPerDensity_; }
  // Radius of the smallest circle about the origin containing the shape.
  double boundingRadius() const { return boundingRadius_; }
  // Radius of the largest circle about the origin that fits inside the shape.
  // A body that moves further than this in one step can skip past thin obstacles.
  double coreRadius() const { return coreRadius_; }

  AABB computeAABB(const Transform& xf) const;

  // Index and position of the polygon vertex furthest along a local direction.
  int supportIndex(Vec2 dir) const;
  Vec2 support(Vec2 dir) const { return vertices_[static_cast<std::size_t>(supportIndex(dir))]; }

  // True when a point in the local frame is inside the shape.
  bool containsLocal(Vec2 p) const;

 private:
  ShapeType type_ = ShapeType::Circle;
  double radius_ = 0.0;
  std::vector<Vec2> vertices_;
  std::vector<Vec2> normals_;
  Vec2 centroidOffset_;
  double area_ = 0.0;
  double inertiaPerDensity_ = 0.0;
  double boundingRadius_ = 0.0;
  double coreRadius_ = 0.0;

  void finishPolygon();
};

}  // namespace orbit
