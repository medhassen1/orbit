#include <cmath>

#include "collision.h"
#include "test.h"
#include "world.h"

using namespace orbit;

namespace {

Body make(int id, const Shape& s, Vec2 pos, double angle = 0.0) {
  BodyDef d;
  d.position = pos;
  d.angle = angle;
  Body b = Body::create(s, d);
  b.id = id;
  return b;
}

}  // namespace

TEST(capsule_resting_on_a_circle_touches_along_its_flank) {
  const Body cap = make(0, Shape::capsule(2.0, 0.5), {0, 0});
  const Body ball = make(1, Shape::circle(0.25), {0.3, 0.7});  // surfaces 0.05 apart-overlapping: 0.5 + 0.25 = 0.75 > 0.7
  Manifold m;
  CHECK(collide(cap, ball, m));
  CHECK(m.count == 1);
  CHECK_NEAR(m.normal.x, 0.0, 1e-9);
  CHECK_NEAR(m.normal.y, 1.0, 1e-9);
  CHECK_NEAR(m.contacts[0].penetration, 0.05, 1e-9);
}

TEST(capsule_end_cap_pushes_along_the_line_to_the_cap_centre) {
  const Body cap = make(0, Shape::capsule(2.0, 0.5), {0, 0});
  const Body ball = make(1, Shape::circle(0.5), {1.8, 0.6});  // beyond the right end centre (1,0)
  Manifold m;
  CHECK(collide(cap, ball, m));
  const Vec2 expected = normalized(Vec2(0.8, 0.6));
  CHECK_NEAR(m.normal.x, expected.x, 1e-9);
  CHECK_NEAR(m.normal.y, expected.y, 1e-9);
  CHECK_NEAR(m.contacts[0].penetration, 1.0 - 1.0, 1e-9);  // distance 1.0 equals the radii sum
}

TEST(circle_first_argument_flips_the_normal) {
  const Body cap = make(0, Shape::capsule(2.0, 0.5), {0, 0});
  const Body ball = make(1, Shape::circle(0.25), {0.3, 0.7});
  Manifold ab, ba;
  CHECK(collide(cap, ball, ab));
  CHECK(collide(ball, cap, ba));
  CHECK_NEAR(ab.normal.y, -ba.normal.y, 1e-9);
  CHECK(ba.a == 1 && ba.b == 0);
}

TEST(rounded_boxes_meeting_corner_to_corner_push_along_the_corner_line) {
  const Shape s = Shape::roundedBox(2.0, 2.0, 0.5);  // core 1x1
  // Corner centres at (0.5, 0.5) and, for B, (1.6, 1.4) - 0.5*(cos,sin)...
  const Body a = make(0, s, {0, 0});
  const double gap = 0.2;  // core-corner distance = 1 - 0.2 = 0.8 < skin 1.0
  const Vec2 dir = normalized(Vec2(1, 1));
  const Vec2 cornerA = Vec2(0.5, 0.5);
  const Vec2 cornerB = cornerA + dir * (1.0 - gap);
  const Body b = make(1, s, cornerB + Vec2(0.5, 0.5));  // B's lower-left core corner is at cornerB
  Manifold m;
  CHECK(collide(a, b, m));
  CHECK(m.count == 1);
  CHECK_NEAR(m.normal.x, dir.x, 1e-9);
  CHECK_NEAR(m.normal.y, dir.y, 1e-9);
  CHECK_NEAR(m.contacts[0].penetration, gap, 1e-9);
  // The contact point is halfway between the two rounded surfaces, on the corner line.
  const Vec2 mid = (cornerA + cornerB) * 0.5;
  CHECK_NEAR(m.contacts[0].point.x, mid.x, 1e-9);
  CHECK_NEAR(m.contacts[0].point.y, mid.y, 1e-9);
}

TEST(sharp_corners_would_have_reported_a_face_normal_instead) {
  // The same layout with sharp boxes overlaps along a face, never along the diagonal.
  const Shape s = Shape::box(1.0, 1.0);
  const Body a = make(0, s, {0, 0});
  const Body b = make(1, s, {0.9, 0.9});
  Manifold m;
  CHECK(collide(a, b, m));
  CHECK(std::fabs(m.normal.x) < 1e-9 || std::fabs(m.normal.y) < 1e-9);
}

TEST(rounded_corners_that_just_miss_do_not_collide) {
  const Shape s = Shape::roundedBox(2.0, 2.0, 0.5);
  const Body a = make(0, s, {0, 0});
  const Vec2 dir = normalized(Vec2(1, 1));
  const Body b = make(1, s, Vec2(1, 1) * 0.5 + dir * (1.0 + kContactMargin + 0.01) + Vec2(0.5, 0.5));
  Manifold m;
  CHECK(!collide(a, b, m));
}

TEST(rounded_box_flat_on_a_box_has_two_contacts_at_the_outer_surface) {
  const Body ground = make(0, Shape::box(10.0, 1.0), {0, -0.5});
  const Body block = make(1, Shape::roundedBox(2.0, 1.0, 0.25), {0, 0.5 - 0.02});  // sinks 0.02
  Manifold m;
  CHECK(collide(ground, block, m));
  CHECK(m.count == 2);
  CHECK_NEAR(m.normal.y, 1.0, 1e-9);
  for (int i = 0; i < m.count; ++i) {
    CHECK_NEAR(m.contacts[i].penetration, 0.02, 1e-9);
    // Halfway between the ground surface (y = 0) and the block bottom (y = -0.02).
    CHECK_NEAR(m.contacts[i].point.y, -0.01, 1e-9);
  }
  // The flat bottom of the rounded box spans the core width (2 - 2*0.25 = 1.5), not the outer width.
  CHECK(std::fabs(m.contacts[0].point.x - m.contacts[1].point.x) <= 1.5 + 1e-9);
}

TEST(collision_normals_are_antisymmetric_for_rounded_pairs) {
  const Shape s = Shape::roundedBox(2.0, 1.0, 0.3);
  const Body a = make(0, s, {0, 0}, 0.3);
  const Body b = make(1, Shape::capsule(1.5, 0.3), {1.5, 0.4}, -0.5);
  Manifold ab, ba;
  const bool x = collide(a, b, ab);
  const bool y = collide(b, a, ba);
  CHECK(x == y);
  if (x && y) {
    CHECK_NEAR(ab.normal.x, -ba.normal.x, 1e-6);
    CHECK_NEAR(ab.normal.y, -ba.normal.y, 1e-6);
    CHECK_NEAR(ab.contacts[0].penetration, ba.contacts[0].penetration, 1e-6);
  }
}

TEST(crossed_capsules_collide_through_their_cores) {
  const Body a = make(0, Shape::capsule(2.0, 0.2), {0, 0});
  const Body b = make(1, Shape::capsule(2.0, 0.2), {0, 0.3}, kPi / 2);
  Manifold m;
  CHECK(collide(a, b, m));
  CHECK(m.count >= 1);
}

TEST(a_capsule_dropped_on_the_floor_lies_flat_at_its_radius) {
  World w;
  BodyDef g;
  g.isStatic = true;
  g.position = {0, -0.5};
  w.addBody(Shape::box(30, 1), g);
  BodyDef d;
  d.position = {0, 1.5};
  d.angle = 0.6;
  const int cap = w.addBody(Shape::capsule(2.0, 0.4), d);
  for (int i = 0; i < 400; ++i) w.step();
  CHECK_NEAR(w.body(cap).position.y, 0.4, 0.01);
  CHECK(std::fabs(std::remainder(w.body(cap).angle, kPi)) < 0.02);
  CHECK(w.isAsleep(cap));
}

TEST(a_stack_of_rounded_boxes_stands) {
  World w;
  BodyDef g;
  g.isStatic = true;
  g.position = {0, -0.5};
  w.addBody(Shape::box(30, 1), g);
  const Shape s = Shape::roundedBox(1.0, 0.6, 0.15);
  for (int i = 0; i < 8; ++i) {
    BodyDef d;
    d.position = {0, 0.3 + 0.6 * i + 0.001 * i};
    w.addBody(s, d);
  }
  for (int i = 0; i < 600; ++i) w.step();
  for (int i = 0; i < 8; ++i) {
    CHECK_NEAR(w.body(i + 1).position.x, 0.0, 0.01);
    CHECK_NEAR(w.body(i + 1).position.y, 0.3 + 0.6 * i, 0.03);
  }
}

TEST(a_rounded_box_rolls_over_its_corner_without_gaining_energy) {
  World w;
  BodyDef g;
  g.isStatic = true;
  g.position = {0, -0.5};
  g.friction = 0.8;
  w.addBody(Shape::box(30, 1), g);
  BodyDef d;
  d.position = {0, 2.0};
  d.angle = kPi / 4 + 0.15;  // dropped nearly on a corner, so it has to tip over
  d.restitution = 0.0;
  const int b = w.addBody(Shape::roundedBox(1.0, 1.0, 0.2), d);
  double maxEnergyGain = 0.0;
  const double e0 = w.totalEnergy();
  for (int i = 0; i < 500; ++i) {
    w.step();
    maxEnergyGain = std::max(maxEnergyGain, w.totalEnergy() - e0);
  }
  CHECK(maxEnergyGain < 0.05);  // never above the starting energy except for solver noise
  CHECK_NEAR(w.body(b).position.y, 0.5, 0.03);
}

TEST(rounded_pairs_are_deterministic) {
  auto run = [] {
    World w;
    BodyDef g;
    g.isStatic = true;
    g.position = {0, -0.5};
    w.addBody(Shape::box(30, 1), g);
    for (int i = 0; i < 6; ++i) {
      BodyDef d;
      d.position = {0.2 * i, 1.0 + 1.1 * i};
      d.angle = 0.4 * i;
      w.addBody(i % 2 ? Shape::capsule(1.0, 0.3) : Shape::roundedBox(1.0, 0.8, 0.2), d);
    }
    for (int i = 0; i < 300; ++i) w.step();
    return w.checksum();
  };
  CHECK(run() == run());
}
