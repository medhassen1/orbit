#include "collision.h"
#include "test.h"

using namespace orbit;

namespace {

Body makeCircle(int id, double x, double y, double r) {
  BodyDef d;
  d.position = {x, y};
  Body b = Body::create(Shape::circle(r), d);
  b.id = id;
  return b;
}

Body makeBox(int id, double x, double y, double w, double h, double angle = 0.0) {
  BodyDef d;
  d.position = {x, y};
  d.angle = angle;
  Body b = Body::create(Shape::box(w, h), d);
  b.id = id;
  return b;
}

}  // namespace

TEST(collide_circles_overlapping) {
  Body a = makeCircle(0, 0, 0, 1), b = makeCircle(1, 1.5, 0, 1);
  Manifold m;
  CHECK(collideCircles(a, b, m));
  CHECK_EQ(m.count, 1);
  CHECK_NEAR(m.normal.x, 1.0, 1e-12);
  CHECK_NEAR(m.contacts[0].penetration, 0.5, 1e-12);
  CHECK_NEAR(m.contacts[0].point.x, 1.0, 1e-12);
  CHECK_EQ(m.a, 0);
  CHECK_EQ(m.b, 1);
}

TEST(collide_circles_separated_and_touching) {
  Body a = makeCircle(0, 0, 0, 1), b = makeCircle(1, 2.5, 0, 1);
  Manifold m;
  CHECK(!collideCircles(a, b, m));
  // Exactly touching is a speculative contact with zero overlap.
  Body c = makeCircle(2, 2.0, 0, 1);
  CHECK(collideCircles(a, c, m));
  CHECK_NEAR(m.contacts[0].penetration, 0.0, 1e-12);
}

TEST(collide_circles_speculative_margin) {
  Body a = makeCircle(0, 0, 0, 1);
  Manifold m;
  Body inside = makeCircle(1, 2.0 + kContactMargin * 0.5, 0, 1);
  CHECK(collideCircles(a, inside, m));
  CHECK_NEAR(m.contacts[0].penetration, -kContactMargin * 0.5, 1e-12);  // negative = gap
  Body outside = makeCircle(2, 2.0 + kContactMargin * 1.5, 0, 1);
  CHECK(!collideCircles(a, outside, m));
}

TEST(collide_boxes_speculative_margin) {
  Body a = makeBox(0, 0, 0, 2, 2);
  Manifold m;
  Body gap = makeBox(1, 0, 2.0 + kContactMargin * 0.5, 2, 2);
  CHECK(collidePolygons(a, gap, m));
  CHECK_EQ(m.count, 2);
  CHECK_NEAR(m.contacts[0].penetration, -kContactMargin * 0.5, 1e-9);
  Body far = makeBox(2, 0, 2.0 + kContactMargin * 1.5, 2, 2);
  CHECK(!collidePolygons(a, far, m));
}

TEST(collide_circles_concentric_is_deterministic) {
  Body a = makeCircle(0, 3, 3, 1), b = makeCircle(1, 3, 3, 2);
  Manifold m;
  CHECK(collideCircles(a, b, m));
  CHECK(m.normal == Vec2(1, 0));
  CHECK_NEAR(m.contacts[0].penetration, 3.0, 1e-12);
}

TEST(collide_polygon_circle_face_region) {
  Body box = makeBox(0, 0, 0, 2, 2);
  Body c = makeCircle(1, 0, 1.4, 0.5);  // above the top face, 0.1 deep
  Manifold m;
  CHECK(collidePolygonCircle(box, c, m));
  CHECK_NEAR(m.normal.x, 0.0, 1e-12);
  CHECK_NEAR(m.normal.y, 1.0, 1e-12);
  CHECK_NEAR(m.contacts[0].penetration, 0.1, 1e-12);
  CHECK_NEAR(m.contacts[0].point.y, 0.9, 1e-12);
}

TEST(collide_polygon_circle_vertex_region) {
  Body box = makeBox(0, 0, 0, 2, 2);
  Body c = makeCircle(1, 1.3, 1.3, 0.5);  // diagonal from the corner (1,1)
  Manifold m;
  CHECK(collidePolygonCircle(box, c, m));
  CHECK_NEAR(m.normal.x, std::sqrt(0.5), 1e-9);
  CHECK_NEAR(m.normal.y, std::sqrt(0.5), 1e-9);
  CHECK_NEAR(m.contacts[0].penetration, 0.5 - std::sqrt(0.18), 1e-9);
  Body far = makeCircle(2, 1.5, 1.5, 0.5);  // corner distance 0.707 > 0.5
  CHECK(!collidePolygonCircle(box, far, m));
}

TEST(collide_polygon_circle_centre_inside) {
  Body box = makeBox(0, 0, 0, 2, 2);
  Body c = makeCircle(1, 0.8, 0.0, 0.5);  // centre inside, nearest face is +x
  Manifold m;
  CHECK(collidePolygonCircle(box, c, m));
  CHECK_NEAR(m.normal.x, 1.0, 1e-12);
  CHECK_NEAR(m.contacts[0].penetration, 0.5 + 0.2, 1e-12);
}

TEST(collide_dispatch_circle_first_flips_normal) {
  Body box = makeBox(1, 0, 0, 2, 2);
  Body c = makeCircle(0, 0, 1.4, 0.5);
  Manifold m;
  CHECK(collide(c, box, m));
  CHECK_EQ(m.a, 0);
  CHECK_EQ(m.b, 1);
  CHECK_NEAR(m.normal.y, -1.0, 1e-12);  // from the circle (above) down to the box
}

TEST(collide_boxes_face_to_face_gives_two_contacts) {
  Body a = makeBox(0, 0, 0, 2, 2), b = makeBox(1, 0, 1.9, 2, 2);
  Manifold m;
  CHECK(collidePolygons(a, b, m));
  CHECK_EQ(m.count, 2);
  CHECK_NEAR(m.normal.x, 0.0, 1e-12);
  CHECK_NEAR(m.normal.y, 1.0, 1e-12);
  for (int i = 0; i < 2; ++i) CHECK_NEAR(m.contacts[i].penetration, 0.1, 1e-9);
  double xs = m.contacts[0].point.x + m.contacts[1].point.x;
  CHECK_NEAR(xs, 0.0, 1e-9);  // symmetric corners
}

TEST(collide_boxes_normal_points_from_a_to_b_both_orders) {
  Body a = makeBox(0, 0, 0, 2, 2), b = makeBox(1, 1.8, 0.1, 2, 2);
  Manifold ab, ba;
  CHECK(collide(a, b, ab));
  CHECK(collide(b, a, ba));
  CHECK(ab.normal.x > 0.9);
  CHECK(ba.normal.x < -0.9);
  CHECK_NEAR(ab.contacts[0].penetration, 0.2, 1e-9);
}

TEST(collide_boxes_separated) {
  Body a = makeBox(0, 0, 0, 2, 2), b = makeBox(1, 0, 2.1, 2, 2);
  Manifold m;
  CHECK(!collidePolygons(a, b, m));
  Body rotated = makeBox(2, 3.0, 0, 2, 2, kPi / 4);  // corner reaches x = 3 - 1.414
  CHECK(!collidePolygons(a, rotated, m));
  Body closer = makeBox(3, 2.3, 0, 2, 2, kPi / 4);  // corner at x = 0.886 < 1
  CHECK(collidePolygons(a, closer, m));
}

TEST(collide_rotated_box_on_box_corner_contact) {
  Body ground = makeBox(0, 0, 0, 10, 2);
  Body tilted = makeBox(1, 0, 1.0 + std::sqrt(2.0) - 0.05, 2, 2, kPi / 4);  // diamond tip dips 0.05
  Manifold m;
  CHECK(collidePolygons(ground, tilted, m));
  CHECK_EQ(m.count, 1);
  CHECK_NEAR(m.normal.y, 1.0, 1e-9);
  CHECK_NEAR(m.contacts[0].penetration, 0.05, 1e-9);
  CHECK_NEAR(m.contacts[0].point.y, 0.95, 1e-9);
}

TEST(collide_triangle_and_box) {
  BodyDef d;
  d.position = {0, 1.2};
  Body tri = Body::create(Shape::polygon({{-1, 0}, {1, 0}, {0, 2}}), d);
  tri.id = 1;
  Body floor = makeBox(0, 0, 0, 6, 2);
  Manifold m;
  // triangle base is at y = 1.2 + 0 - centroid offset; compute overlap numerically
  bool hit = collide(floor, tri, m);
  double baseY = tri.position.y + tri.shape.vertices()[0].y;
  CHECK(hit == (baseY < 1.0));
}
