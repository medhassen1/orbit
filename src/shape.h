#pragma once

#include <vector>

#include "aabb.h"
#include "transform.h"
#include "vec2.h"

namespace orbit {

enum class ShapeType { Circle, Polygon };

constexpr int kMaxPolygonVertices = 64;

// Collision geometry in the body's local frame. Polygon vertices are stored
// counter-clockwise and centred on the shape's centre of mass, so the body
// origin is always the centre of mass.
//
// A polygon may have a radius: the shape is then the polygon grown outward by that
// distance, which rounds every corner. A "capsule" is a two-vertex polygon (a
// segment) with a radius.
class Shape {
 public:
  static Shape circle(double radius);
  static Shape box(double width, double height);
  // Builds the convex hull of the points, grown outward by `radius` (0 keeps sharp
  // corners). Throws std::invalid_argument when fewer than three non-collinear
  // points remain, there are too many, or the radius is negative.
  static Shape polygon(const std::vector<Vec2>& points, double radius = 0.0);
  // A box whose outer size is width x height and whose corners are rounded by
  // `radius`, which may be at most half the shorter side.
  static Shape roundedBox(double width, double height, double radius);
  // A segment of the given length along the local x axis, grown by `radius`: a
  // stadium, `length + 2 radius` long and `2 radius` thick.
  static Shape capsule(double length, double radius);

  ShapeType type() const { return type_; }
  // Circle radius, or the rounding radius of a polygon (0 for sharp corners).
  double radius() const { return radius_; }
  bool isRounded() const { return type_ == ShapeType::Polygon && radius_ > 0.0; }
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

  // The outline as a counter-clockwise polyline in the local frame, for drawing.
  // Rounded corners are approximated by `arcSegmentsPerQuarter` segments per quarter turn.
  std::vector<Vec2> outline(int arcSegmentsPerQuarter = 4) const;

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

  void finishPolygon(double radius);
  void addSkin(double coreArea, double coreInertia);
};

}  // namespace orbit
