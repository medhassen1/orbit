#include "body.h"
#include "test.h"

using namespace orbit;

TEST(body_mass_from_density) {
  BodyDef d;
  d.density = 2.0;
  Body b = Body::create(Shape::box(1.0, 2.0), d);
  CHECK_NEAR(b.mass, 4.0, 1e-12);
  CHECK_NEAR(b.invMass, 0.25, 1e-12);
  CHECK_NEAR(b.inertia, 4.0 * (1.0 + 4.0) / 12.0, 1e-12);
  CHECK(b.isDynamic());
}

TEST(body_static_has_zero_inverse_mass_and_no_velocity) {
  BodyDef d;
  d.isStatic = true;
  d.velocity = {3, 4};
  d.angularVelocity = 2.0;
  Body b = Body::create(Shape::box(10, 1), d);
  CHECK_NEAR(b.invMass, 0.0, 0);
  CHECK_NEAR(b.invInertia, 0.0, 0);
  CHECK(b.velocity == Vec2(0, 0));
  CHECK_NEAR(b.angularVelocity, 0.0, 0);
  CHECK(!b.isDynamic());
}

TEST(body_zero_density_becomes_static) {
  BodyDef d;
  d.density = 0.0;
  Body b = Body::create(Shape::circle(1.0), d);
  CHECK(b.isStatic);
  CHECK_NEAR(b.invMass, 0.0, 0);
}

TEST(body_polygon_origin_is_kept_in_place) {
  BodyDef d;
  d.position = {10, 0};
  Body b = Body::create(Shape::polygon({{0, 0}, {2, 0}, {2, 2}, {0, 2}}), d);
  // geometry drawn from (0,0) to (2,2) relative to the requested origin
  CHECK_NEAR(b.position.x, 11.0, 1e-12);
  CHECK_NEAR(b.position.y, 1.0, 1e-12);
  CHECK(b.contains({10.5, 0.5}));
  CHECK(!b.contains({9.5, 0.5}));
}

TEST(body_velocity_at_point) {
  BodyDef d;
  d.velocity = {1, 0};
  d.angularVelocity = 2.0;
  Body b = Body::create(Shape::circle(1.0), d);
  Vec2 v = b.velocityAt({1, 0});  // r = (1,0): w x r = (0, 2)
  CHECK_NEAR(v.x, 1.0, 1e-12);
  CHECK_NEAR(v.y, 2.0, 1e-12);
}

TEST(body_impulse_changes_momentum_and_spin) {
  BodyDef d;
  Body b = Body::create(Shape::box(2, 2), d);
  b.applyImpulseAt({0, 4}, b.position + Vec2(1, 0));
  CHECK_NEAR(b.velocity.y, 4.0 / b.mass, 1e-12);
  CHECK_NEAR(b.angularVelocity, 1.0 * 4.0 / b.inertia, 1e-12);
  b.applyForceAt({0, 2}, b.position + Vec2(-1, 0));
  CHECK_NEAR(b.force.y, 2.0, 1e-12);
  CHECK_NEAR(b.torque, -2.0, 1e-12);
  b.applyForce({1, 0});
  b.applyTorque(0.5);
  CHECK_NEAR(b.force.x, 1.0, 1e-12);
  CHECK_NEAR(b.torque, -1.5, 1e-12);
}

TEST(body_energy_and_momentum) {
  BodyDef d;
  d.position = {0, 5};
  d.velocity = {3, 4};
  d.angularVelocity = 2.0;
  Body b = Body::create(Shape::circle(1.0), d);
  double ke = 0.5 * b.mass * 25.0 + 0.5 * b.inertia * 4.0;
  CHECK_NEAR(b.kineticEnergy(), ke, 1e-12);
  CHECK_NEAR(b.potentialEnergy({0, -10}), b.mass * 10.0 * 5.0, 1e-12);
  CHECK_NEAR(b.momentum().x, 3.0 * b.mass, 1e-12);
  // L = r x p + I w = (0,5) x (3m, 4m) + I w = -15 m + I w
  CHECK_NEAR(b.angularMomentum(), -15.0 * b.mass + b.inertia * 2.0, 1e-12);
}

TEST(body_aabb_follows_rotation) {
  BodyDef d;
  d.position = {1, 1};
  Body b = Body::create(Shape::box(2, 2), d);
  b.setAngle(kPi / 4);
  AABB a = b.aabb();
  CHECK_NEAR(a.hi.x - a.lo.x, 2.0 * std::sqrt(2.0), 1e-9);
  CHECK_NEAR(b.rot.angle(), kPi / 4, 1e-12);
}

TEST(body_defaults_for_filter_sensor_and_sleep) {
  Body b = Body::create(Shape::circle(1.0), BodyDef{});
  CHECK(!b.sensor);
  CHECK(b.allowSleep);
  CHECK(b.awake);
  CHECK(b.sleepTime == 0.0);
  CHECK(b.sleepGroup == -1);
  CHECK(b.filter.category == 1u);
  CHECK(b.filter.mask == 0xFFFFFFFFu);
  CHECK(b.filter.group == 0);
}

TEST(body_create_copies_filter_sensor_and_sleep_flags) {
  BodyDef d;
  d.sensor = true;
  d.allowSleep = false;
  d.filter = {0x8, 0x3, -4};
  Body b = Body::create(Shape::box(1, 1), d);
  CHECK(b.sensor && !b.allowSleep);
  CHECK(b.filter.category == 0x8u && b.filter.mask == 0x3u && b.filter.group == -4);
}

TEST(body_local_world_conversion_round_trips) {
  BodyDef d;
  d.position = {3, -2};
  d.angle = 0.7;
  Body b = Body::create(Shape::box(2, 1), d);
  const Vec2 p{5.5, 1.25};
  CHECK(distance(b.toWorld(b.toLocal(p)), p) < 1e-12);
  CHECK(distance(b.toLocal(b.position), Vec2(0, 0)) < 1e-12);
  // The local x axis points along the body's heading.
  const Vec2 tip = b.toWorld({1, 0});
  CHECK_NEAR(tip.x, 3 + std::cos(0.7), 1e-12);
  CHECK_NEAR(tip.y, -2 + std::sin(0.7), 1e-12);
}

