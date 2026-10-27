#include <cmath>

#include "test.h"
#include "body.h"
#include "shape.h"

using namespace orbit;

namespace {

// Brute-force area, centroid and inertia about the origin of a shape's local-frame region.
struct Moments {
  double area = 0.0;
  Vec2 centroid;
  double inertiaAboutOrigin = 0.0;
};

Moments integrate(const Shape& s, double step) {
  const double r = s.boundingRadius();
  Moments m;
  Vec2 sum{0, 0};
  for (double y = -r; y <= r; y += step) {
    for (double x = -r; x <= r; x += step) {
      const Vec2 p(x + 0.5 * step, y + 0.5 * step);
      if (!s.containsLocal(p)) continue;
      m.area += step * step;
      sum += p * (step * step);
      m.inertiaAboutOrigin += lengthSq(p) * step * step;
    }
  }
  m.centroid = sum / m.area;
  return m;
}

}  // namespace

TEST(rounded_box_area_is_core_plus_band_plus_corners) {
  const double w = 2.0, h = 1.0, r = 0.3;
  const Shape s = Shape::polygon({{-1, -0.5}, {1, -0.5}, {1, 0.5}, {-1, 0.5}}, r);
  CHECK_NEAR(s.area(), w * h + 2.0 * r * (w + h) + kPi * r * r, 1e-12);
  CHECK(s.isRounded());
  CHECK_NEAR(s.radius(), r, 0.0);
}

TEST(capsule_area_and_extent) {
  const Shape s = Shape::capsule(2.0, 0.5);
  CHECK_NEAR(s.area(), 2.0 * 0.5 * 2.0 + kPi * 0.25, 1e-12);
  CHECK(s.vertexCount() == 2);
  const AABB box = s.computeAABB(Transform());
  CHECK_NEAR(box.hi.x, 1.5, 1e-12);
  CHECK_NEAR(box.lo.x, -1.5, 1e-12);
  CHECK_NEAR(box.hi.y, 0.5, 1e-12);
  CHECK_NEAR(s.boundingRadius(), 1.5, 1e-12);
  CHECK_NEAR(s.coreRadius(), 0.5, 1e-12);
}

TEST(rounded_shapes_match_numerical_integration) {
  const Shape shapes[] = {
      Shape::polygon({{0, 0}, {4, 0}, {1, 2}}, 0.5),                       // lopsided triangle
      Shape::polygon({{0, 0}, {3, 0}, {3, 1}, {2, 2}, {0, 1}}, 0.25),      // pentagon
      Shape::capsule(3.0, 0.4),
      Shape::roundedBox(2.0, 1.2, 0.4),
  };
  for (const Shape& s : shapes) {
    const Moments m = integrate(s, 0.01);
    CHECK_NEAR(m.area / s.area(), 1.0, 0.004);
    CHECK_NEAR(m.centroid.x, 0.0, 0.01);  // the shape is centred on its own centre of mass
    CHECK_NEAR(m.centroid.y, 0.0, 0.01);
    CHECK_NEAR(m.inertiaAboutOrigin / s.inertiaPerDensity(), 1.0, 0.006);
  }
}

TEST(rounding_moves_the_centre_of_mass_of_an_uneven_polygon) {
  const std::vector<Vec2> tri = {{0, 0}, {4, 0}, {1, 2}};
  const Shape sharp = Shape::polygon(tri);
  const Shape round = Shape::polygon(tri, 0.8);
  CHECK(lengthSq(sharp.centroidOffset() - round.centroidOffset()) > 1e-4);
}

TEST(rounded_box_keeps_its_outer_size) {
  const Shape s = Shape::roundedBox(2.0, 1.0, 0.25);
  const AABB box = s.computeAABB(Transform());
  CHECK_NEAR(box.hi.x - box.lo.x, 2.0, 1e-12);
  CHECK_NEAR(box.hi.y - box.lo.y, 1.0, 1e-12);
  CHECK(s.vertexCount() == 4);
  CHECK_NEAR(s.area(), 2.0 * 1.0 - (4.0 - kPi) * 0.25 * 0.25, 1e-12);
}

TEST(rounded_box_with_maximal_radius_degenerates_to_capsule_or_circle) {
  const Shape cap = Shape::roundedBox(3.0, 1.0, 0.5);
  CHECK(cap.vertexCount() == 2);
  CHECK_NEAR(cap.area(), 2.0 * 0.5 * 2.0 + kPi * 0.25, 1e-12);
  const Shape tall = Shape::roundedBox(1.0, 3.0, 0.5);
  CHECK(tall.vertexCount() == 2);
  const AABB tb = tall.computeAABB(Transform());
  CHECK_NEAR(tb.hi.y - tb.lo.y, 3.0, 1e-12);
  CHECK_NEAR(tb.hi.x - tb.lo.x, 1.0, 1e-12);
  const Shape disc = Shape::roundedBox(1.0, 1.0, 0.5);
  CHECK(disc.type() == ShapeType::Circle);
  CHECK_NEAR(disc.radius(), 0.5, 1e-12);
}

TEST(containment_follows_the_rounded_outline) {
  const Shape s = Shape::polygon({{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}, 0.5);
  CHECK(s.containsLocal({0, 0}));
  CHECK(s.containsLocal({1.4, 0}));         // within the band beside a face
  CHECK(!s.containsLocal({1.6, 0}));
  CHECK(s.containsLocal({1.3, 1.3}));       // inside the corner arc: distance from (1,1) is 0.42
  CHECK(!s.containsLocal({1.45, 1.45}));    // inside the square corner but outside the arc
  const Shape cap = Shape::capsule(2.0, 0.5);
  CHECK(cap.containsLocal({1.4, 0}));
  CHECK(!cap.containsLocal({1.6, 0}));
  CHECK(cap.containsLocal({0.5, 0.45}));
  CHECK(!cap.containsLocal({0.5, 0.55}));
}

TEST(rounded_shape_arguments_are_validated) {
  const std::vector<Vec2> tri = {{0, 0}, {1, 0}, {0, 1}};
  CHECK_THROWS(Shape::polygon(tri, -0.1));
  CHECK_THROWS(Shape::polygon(tri, std::nan("")));
  CHECK_THROWS(Shape::capsule(0.0, 1.0));
  CHECK_THROWS(Shape::capsule(1.0, 0.0));
  CHECK_THROWS(Shape::roundedBox(1.0, 1.0, 0.0));
  CHECK_THROWS(Shape::roundedBox(1.0, 1.0, 0.6));
  CHECK_THROWS(Shape::roundedBox(0.0, 1.0, 0.1));
}

TEST(a_rounded_body_is_placed_so_the_drawn_geometry_stays_put) {
  const std::vector<Vec2> tri = {{0, 0}, {4, 0}, {1, 2}};
  const Shape s = Shape::polygon(tri, 0.5);
  BodyDef d;
  d.position = {10, 5};
  const Body b = Body::create(s, d);
  // The first triangle corner, grown by the radius, must still be the lowest-left reach of the shape.
  const AABB box = b.aabb();
  CHECK_NEAR(box.lo.x, 10.0 - 0.5, 1e-9);
  CHECK_NEAR(box.lo.y, 5.0 - 0.5, 1e-9);
  CHECK_NEAR(box.hi.x, 14.5, 1e-9);
  CHECK(b.mass > 0.0);
  CHECK(b.contains({10, 5}));
}
