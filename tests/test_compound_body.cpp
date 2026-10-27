#include <cmath>

#include "test.h"
#include "world.h"

using namespace orbit;

namespace {

FixtureDef part(const Shape& s, Vec2 offset, double density = 1.0, double angle = 0.0) {
  FixtureDef f;
  f.shape = s;
  f.offset = offset;
  f.angle = angle;
  f.density = density;
  return f;
}

}  // namespace

TEST(two_boxes_side_by_side_share_a_centre_of_mass_between_them) {
  // Each box is 1 x 1 and drawn centred on its own origin, at x = 0 and x = 2.
  const Body b = Body::createCompound({part(Shape::box(1, 1), {0, 0}), part(Shape::box(1, 1), {2, 0})}, BodyDef());
  CHECK(b.isCompound() && b.fixtureCount() == 2);
  CHECK_NEAR(b.mass, 2.0, 1e-12);
  CHECK_NEAR(b.position.x, 1.0, 1e-12);
  CHECK_NEAR(b.fixtures[0].localPos.x, -1.0, 1e-12);
  CHECK_NEAR(b.fixtures[1].localPos.x, 1.0, 1e-12);
  // Parallel axis theorem: each box adds m d^2 to its own 1/6.
  CHECK_NEAR(b.inertia, 2.0 * (1.0 / 6.0 + 1.0 * 1.0), 1e-12);
  CHECK_NEAR(b.invMass, 0.5, 1e-12);
}

TEST(a_t_shape_balances_where_the_hand_calculation_says) {
  // Bar 4 x 1 centred at the origin (area 4) and a stem 1 x 3 hanging below it (area 3):
  // the stem's centre is at y = -2. COM y = (4*0 + 3*-2) / 7.
  const Body b = Body::createCompound({part(Shape::box(4, 1), {0, 0}), part(Shape::box(1, 3), {0, -2})}, BodyDef());
  CHECK_NEAR(b.mass, 7.0, 1e-12);
  CHECK_NEAR(b.position.y, -6.0 / 7.0, 1e-12);
  CHECK_NEAR(b.position.x, 0.0, 1e-12);
  const double bar = 4.0 * (16.0 + 1.0) / 12.0 + 4.0 * std::pow(6.0 / 7.0, 2);
  const double stem = 3.0 * (1.0 + 9.0) / 12.0 + 3.0 * std::pow(2.0 - 6.0 / 7.0, 2);
  CHECK_NEAR(b.inertia, bar + stem, 1e-9);
}

TEST(part_densities_weight_the_centre_of_mass) {
  const Body b = Body::createCompound({part(Shape::box(1, 1), {0, 0}, 1.0), part(Shape::box(1, 1), {2, 0}, 3.0)}, BodyDef());
  CHECK_NEAR(b.mass, 4.0, 1e-12);
  CHECK_NEAR(b.position.x, 1.5, 1e-12);  // (1*0 + 3*2) / 4
  CHECK_NEAR(b.density, 2.0, 1e-12);
}

TEST(the_drawn_geometry_stays_where_it_was_defined) {
  BodyDef d;
  d.position = {10, 5};
  d.angle = kPi / 2;
  // A part drawn 2 m along the compound's x axis; rotating the frame by 90 degrees puts it 2 m up.
  const Body b = Body::createCompound({part(Shape::box(1, 1), {0, 0}), part(Shape::box(1, 1), {2, 0})}, d);
  const Vec2 c0 = b.fixtureTransform(0).p;
  const Vec2 c1 = b.fixtureTransform(1).p;
  CHECK_NEAR(c0.x, 10.0, 1e-9);
  CHECK_NEAR(c0.y, 5.0, 1e-9);
  CHECK_NEAR(c1.x, 10.0, 1e-9);
  CHECK_NEAR(c1.y, 7.0, 1e-9);
  CHECK_NEAR(b.fixtureTransform(1).q.angle(), kPi / 2, 1e-9);
}

TEST(a_part_with_its_own_angle_adds_to_the_body_angle) {
  BodyDef d;
  d.angle = 0.3;
  const Body b = Body::createCompound({part(Shape::box(2, 1), {0, 0}, 1.0, 0.5)}, d);
  CHECK_NEAR(b.fixtureTransform(0).q.angle(), 0.8, 1e-12);
  CHECK_NEAR(b.fixtures[0].localAngle, 0.5, 0.0);
}

TEST(compound_bounds_and_containment_cover_all_parts) {
  const Body b = Body::createCompound({part(Shape::box(2, 2), {0, 0}), part(Shape::circle(1.0), {5, 0})}, BodyDef());
  const AABB box = b.aabb();
  CHECK_NEAR(box.hi.x - box.lo.x, 7.0, 1e-9);  // from the box's left edge to the circle's right edge
  CHECK(b.contains({0.5, 0.5}));
  CHECK(b.contains({5.5, 0.0}));
  CHECK(!b.contains({2.5, 0.0}));  // the gap between the parts
  const double reach0 = length(b.fixtures[0].localPos) + std::sqrt(2.0);  // the box's far corner
  const double reach1 = length(b.fixtures[1].localPos) + 1.0;             // the circle's far side
  CHECK_NEAR(b.boundingRadius(), std::max(reach0, reach1), 1e-9);
  CHECK_NEAR(b.coreRadius(), 1.0, 1e-9);
}

TEST(static_and_kinematic_compounds_have_no_mass) {
  BodyDef s;
  s.isStatic = true;
  s.position = {3, 0};
  const Body fixed = Body::createCompound({part(Shape::box(2, 2), {0, 0}), part(Shape::box(2, 2), {4, 0})}, s);
  CHECK(fixed.isStatic && fixed.invMass == 0.0 && fixed.invInertia == 0.0);
  CHECK_NEAR(fixed.position.x, 5.0, 1e-12);  // origin at the area-weighted centre of the parts
  BodyDef k;
  k.kinematic = true;
  k.velocity = {1, 0};
  const Body mover = Body::createCompound({part(Shape::box(2, 2), {0, 0})}, k);
  CHECK(mover.kinematic && !mover.isStatic && mover.invMass == 0.0);
  CHECK(mover.velocity == Vec2(1, 0));
  // Zero density everywhere also means static.
  const Body zero = Body::createCompound({part(Shape::box(1, 1), {0, 0}, 0.0)}, BodyDef());
  CHECK(zero.isStatic);
}

TEST(a_massless_part_adds_shape_but_no_weight) {
  const Body b = Body::createCompound({part(Shape::box(1, 1), {0, 0}, 2.0), part(Shape::box(1, 1), {3, 0}, 0.0)}, BodyDef());
  CHECK_NEAR(b.mass, 2.0, 1e-12);
  CHECK_NEAR(b.position.x, 0.0, 1e-12);
  CHECK(b.contains(b.fixtureTransform(1).p));
}

TEST(fixed_rotation_compound_cannot_turn) {
  BodyDef d;
  d.fixedRotation = true;
  d.angularVelocity = 4.0;
  const Body b = Body::createCompound({part(Shape::box(1, 1), {0, 0}), part(Shape::box(1, 1), {2, 0})}, d);
  CHECK(b.invInertia == 0.0 && b.invMass > 0.0);
  CHECK(b.angularVelocity == 0.0);
}

TEST(compound_arguments_are_validated) {
  CHECK_THROWS(Body::createCompound({}, BodyDef()));
}

TEST(a_single_part_compound_matches_the_plain_body) {
  const Shape s = Shape::polygon({{0, 0}, {3, 0}, {1, 2}}, 0.2);
  BodyDef d;
  d.position = {4, 2};
  d.angle = 0.7;
  const Body plain = Body::create(s, d);
  const Body comp = Body::createCompound({part(s, {0, 0})}, d);
  CHECK_NEAR(comp.mass, plain.mass, 1e-12);
  CHECK_NEAR(comp.inertia, plain.inertia, 1e-12);
  CHECK_NEAR(comp.position.x, plain.position.x, 1e-12);
  CHECK_NEAR(comp.position.y, plain.position.y, 1e-12);
  CHECK_NEAR(comp.aabb().hi.x, plain.aabb().hi.x, 1e-12);
}
