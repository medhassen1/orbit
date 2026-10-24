#include <stdexcept>

#include "shape.h"
#include "test.h"

using namespace orbit;

TEST(shape_circle_properties) {
  Shape c = Shape::circle(2.0);
  CHECK(c.type() == ShapeType::Circle);
  CHECK_NEAR(c.area(), kPi * 4.0, 1e-12);
  CHECK_NEAR(c.inertiaPerDensity(), 0.5 * kPi * 16.0, 1e-12);
  CHECK_NEAR(c.boundingRadius(), 2.0, 1e-12);
  CHECK_THROWS(Shape::circle(0.0));
  CHECK_THROWS(Shape::circle(-1.0));
}

TEST(shape_box_mass_properties) {
  Shape b = Shape::box(2.0, 4.0);
  CHECK(b.type() == ShapeType::Polygon);
  CHECK_EQ(b.vertexCount(), 4);
  CHECK_NEAR(b.area(), 8.0, 1e-12);
  // I = area * (w^2 + h^2) / 12
  CHECK_NEAR(b.inertiaPerDensity(), 8.0 * (4.0 + 16.0) / 12.0, 1e-12);
  CHECK_NEAR(b.boundingRadius(), std::sqrt(1.0 + 4.0), 1e-12);
  CHECK_NEAR(b.centroidOffset().x, 0.0, 1e-12);
  CHECK_THROWS(Shape::box(0.0, 1.0));
}

TEST(shape_polygon_vertices_are_ccw_with_outward_normals) {
  Shape b = Shape::box(2.0, 2.0);
  for (int i = 0; i < b.vertexCount(); ++i) {
    Vec2 v = b.vertices()[static_cast<std::size_t>(i)];
    Vec2 n = b.normals()[static_cast<std::size_t>(i)];
    CHECK(dot(v, n) > 0.0);  // normal points away from the centroid
    CHECK_NEAR(length(n), 1.0, 1e-12);
  }
}

TEST(shape_polygon_hull_drops_interior_and_collinear_points) {
  Shape p = Shape::polygon({{0, 0}, {4, 0}, {4, 4}, {0, 4}, {2, 2}, {2, 0}, {0, 0}});
  CHECK_EQ(p.vertexCount(), 4);
  CHECK_NEAR(p.area(), 16.0, 1e-12);
  CHECK_NEAR(p.centroidOffset().x, 2.0, 1e-12);
  CHECK_NEAR(p.centroidOffset().y, 2.0, 1e-12);
  // vertices were recentred on the centroid
  CHECK_NEAR(p.vertices()[0].x + p.vertices()[2].x, 0.0, 1e-12);
}

TEST(shape_polygon_clockwise_input_is_fixed) {
  Shape p = Shape::polygon({{0, 0}, {0, 2}, {2, 2}, {2, 0}});
  CHECK(p.area() > 0.0);
  for (int i = 0; i < p.vertexCount(); ++i) {
    CHECK(dot(p.vertices()[static_cast<std::size_t>(i)], p.normals()[static_cast<std::size_t>(i)]) > 0.0);
  }
}

TEST(shape_triangle_centroid_and_area) {
  Shape t = Shape::polygon({{0, 0}, {3, 0}, {0, 3}});
  CHECK_EQ(t.vertexCount(), 3);
  CHECK_NEAR(t.area(), 4.5, 1e-12);
  CHECK_NEAR(t.centroidOffset().x, 1.0, 1e-12);
  CHECK_NEAR(t.centroidOffset().y, 1.0, 1e-12);
  // right triangle legs a,b: I about centroid = a*b*(a^2+b^2)/36
  CHECK_NEAR(t.inertiaPerDensity(), 3.0 * 3.0 * 18.0 / 36.0, 1e-9);
}

TEST(shape_polygon_rejects_degenerate_input) {
  CHECK_THROWS(Shape::polygon({{0, 0}, {1, 1}}));
  CHECK_THROWS(Shape::polygon({{0, 0}, {1, 1}, {2, 2}}));
  CHECK_THROWS(Shape::polygon({{1, 1}, {1, 1}, {1, 1}}));
  std::vector<Vec2> many;
  for (int i = 0; i < 100; ++i) many.push_back({std::cos(i * 0.0628), std::sin(i * 0.0628)});
  CHECK_THROWS(Shape::polygon(many));
}

TEST(shape_support_and_contains) {
  Shape b = Shape::box(2.0, 2.0);
  Vec2 s = b.support({1, 1});
  CHECK(s == Vec2(1, 1));
  s = b.support({-1, -1});
  CHECK(s == Vec2(-1, -1));
  CHECK(b.containsLocal({0.9, -0.9}));
  CHECK(!b.containsLocal({1.1, 0}));
  Shape c = Shape::circle(1.0);
  CHECK(c.containsLocal({0.7, 0.7}));
  CHECK(!c.containsLocal({0.8, 0.8}));
}

TEST(shape_aabb) {
  Shape b = Shape::box(2.0, 2.0);
  AABB a = b.computeAABB(Transform({10, 5}, 0.0));
  CHECK_NEAR(a.lo.x, 9.0, 1e-12);
  CHECK_NEAR(a.hi.y, 6.0, 1e-12);
  AABB r = b.computeAABB(Transform({0, 0}, kPi / 4));
  CHECK_NEAR(r.hi.x, std::sqrt(2.0), 1e-12);
  Shape c = Shape::circle(1.5);
  AABB ca = c.computeAABB(Transform({1, 1}, 1.0));
  CHECK_NEAR(ca.lo.x, -0.5, 1e-12);
}

TEST(shape_core_radius_is_the_inscribed_radius) {
  CHECK_NEAR(Shape::circle(0.7).coreRadius(), 0.7, 1e-12);
  CHECK_NEAR(Shape::box(4, 2).coreRadius(), 1.0, 1e-12);
  CHECK_NEAR(Shape::box(1, 1).coreRadius(), 0.5, 1e-12);
  // A thin triangle: the inscribed circle about the centroid is small.
  const Shape tri = Shape::polygon({{0, 0}, {6, 0}, {0, 0.3}});
  CHECK(tri.coreRadius() > 0.0);
  CHECK(tri.coreRadius() < tri.boundingRadius());
}
