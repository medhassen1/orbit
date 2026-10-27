#include <cmath>

#include "test.h"
#include "world.h"

using namespace orbit;

namespace {

int addKinematic(World& w, Vec2 pos, Vec2 vel, double hw = 3, double hh = 0.25) {
  BodyDef d;
  d.position = pos;
  d.velocity = vel;
  d.kinematic = true;
  d.friction = 0.8;
  return w.addBody(Shape::box(2 * hw, 2 * hh), d);
}

int addBox(World& w, Vec2 pos, double half = 0.25) {
  BodyDef d;
  d.position = pos;
  d.friction = 0.8;
  return w.addBody(Shape::box(2 * half, 2 * half), d);
}

}  // namespace

TEST(kinematic_body_has_infinite_mass_but_is_not_static) {
  World w;
  const int k = addKinematic(w, {0, 0}, {1, 0});
  const Body& b = w.body(k);
  CHECK(b.kinematic);
  CHECK(!b.isStatic);
  CHECK(!b.isDynamic());
  CHECK(b.isMovable());
  CHECK(b.invMass == 0.0 && b.invInertia == 0.0);
}

TEST(kinematic_body_moves_at_constant_velocity_and_ignores_gravity) {
  World w;
  const int k = addKinematic(w, {0, 5}, {2, 0.5});
  for (int i = 0; i < 60; ++i) w.step();
  CHECK_NEAR(w.body(k).position.x, 2.0, 1e-9);
  CHECK_NEAR(w.body(k).position.y, 5.5, 1e-9);
  CHECK_NEAR(w.body(k).velocity.y, 0.5, 1e-12);
}

TEST(kinematic_body_spins_at_constant_angular_velocity) {
  World w;
  BodyDef d;
  d.kinematic = true;
  d.angularVelocity = 1.5;
  const int k = w.addBody(Shape::box(2, 0.5), d);
  for (int i = 0; i < 60; ++i) w.step();
  CHECK_NEAR(w.body(k).angle, 1.5, 1e-9);
}

TEST(static_body_with_a_velocity_stays_put) {
  World w;
  BodyDef d;
  d.isStatic = true;
  d.velocity = {3, 0};
  const int s = w.addBody(Shape::box(2, 2), d);
  for (int i = 0; i < 30; ++i) w.step();
  CHECK(w.body(s).position == Vec2(0, 0));
}

TEST(dynamic_body_cannot_push_a_kinematic_body) {
  World w;
  const int k = addKinematic(w, {0, 0}, {0, 0}, 3, 0.25);
  const int ball = addBox(w, {0, 3});
  for (int i = 0; i < 240; ++i) w.step();
  CHECK_NEAR(w.body(k).position.y, 0.0, 1e-12);
  CHECK(w.body(ball).position.y > 0.2 && w.body(ball).position.y < 0.7);
}

TEST(a_moving_platform_carries_a_box_resting_on_it) {
  World w;
  addKinematic(w, {0, 0}, {1, 0}, 40, 0.25);
  const int box = addBox(w, {0, 0.5});
  for (int i = 0; i < 180; ++i) w.step();
  CHECK_NEAR(w.body(box).velocity.x, 1.0, 0.02);
  CHECK(w.body(box).position.x > 1.8);  // travelled with the platform
  CHECK_NEAR(w.body(box).position.y, 0.5, 0.02);
}

TEST(a_platform_hitting_a_ball_gives_it_momentum) {
  World w;
  w.settings.gravity = {0, 0};
  addKinematic(w, {-3, 0}, {4, 0}, 0.25, 2);
  BodyDef d;
  d.position = {0, 0};
  d.restitution = 0.0;
  const int ball = w.addBody(Shape::circle(0.5), d);
  for (int i = 0; i < 120; ++i) w.step();
  CHECK(w.body(ball).velocity.x > 3.5);
}

TEST(a_sleeping_body_wakes_when_the_platform_beneath_it_starts_moving) {
  World w;
  const int k = addKinematic(w, {0, 0}, {0, 0}, 40, 0.25);
  const int box = addBox(w, {0, 0.5});
  for (int i = 0; i < 120; ++i) w.step();
  CHECK(w.isAsleep(box));
  w.body(k).velocity = {1, 0};
  for (int i = 0; i < 30; ++i) w.step();
  CHECK(!w.isAsleep(box));
  CHECK(w.body(box).velocity.x > 0.5);
}

TEST(a_body_jointed_to_a_moving_kinematic_body_never_falls_asleep) {
  World w;
  w.settings.gravity = {0, 0};
  const int k = addKinematic(w, {0, 0}, {0.01, 0}, 0.25, 0.25);
  const int b = addBox(w, {2, 0});
  JointDef j;
  j.type = JointType::Distance;
  j.a = k;
  j.b = b;
  j.localAnchorA = {0, 0};
  j.localAnchorB = w.body(b).toLocal({0, 0});
  j.length = 2.0;
  w.addJoint(j);
  for (int i = 0; i < 180; ++i) w.step();
  CHECK(!w.isAsleep(b));
}

TEST(kinematic_drive_follows_a_sine_path_exactly) {
  World w;
  const int k = addKinematic(w, {0, 2}, {0, 0});
  Body& b = w.body(k);
  b.hasDrive = true;
  b.drive.origin = {0, 2};
  b.drive.amplitude = {3, 1};
  b.drive.period = 4.0;
  for (int i = 1; i <= 240; ++i) {
    w.step();
    const double t = i / 60.0;
    const double s = std::sin(2.0 * kPi * t / 4.0);
    CHECK_NEAR(b.position.x, 3.0 * s, 1e-9);
    CHECK_NEAR(b.position.y, 2.0 + 1.0 * s, 1e-9);
  }
}

TEST(kinematic_drive_stays_on_its_path_with_substeps) {
  World w;
  w.settings.substeps = 4;
  const int k = addKinematic(w, {0, 0}, {0, 0});
  Body& b = w.body(k);
  b.hasDrive = true;
  b.drive.origin = {0, 0};
  b.drive.amplitude = {2, 0};
  b.drive.period = 3.0;
  b.drive.angularSpeed = 0.5;
  for (int i = 0; i < 90; ++i) w.step();
  const double t = 90 / 60.0;
  CHECK_NEAR(b.position.x, 2.0 * std::sin(2.0 * kPi * t / 3.0), 1e-9);
  CHECK_NEAR(b.angle, 0.5 * t, 1e-9);
}

TEST(fixed_rotation_body_does_not_spin_when_hit_off_centre) {
  World w;
  w.settings.gravity = {0, 0};
  BodyDef d;
  d.fixedRotation = true;
  const int b = w.addBody(Shape::box(1, 1), d);
  CHECK(w.body(b).invInertia == 0.0);
  w.applyImpulseAt(b, {1, 0}, {0, 0.5});
  w.applyTorque(b, 5.0);
  for (int i = 0; i < 60; ++i) w.step();
  CHECK_NEAR(w.body(b).angularVelocity, 0.0, 1e-12);
  CHECK_NEAR(w.body(b).angle, 0.0, 1e-12);
  CHECK(w.body(b).velocity.x > 0.0);
}

TEST(gravity_scale_changes_how_a_body_falls) {
  World w;
  BodyDef d;
  d.position = {0, 100};
  d.gravityScale = 0.0;
  const int floating = w.addBody(Shape::circle(0.5), d);
  d.position = {5, 100};
  d.gravityScale = 0.5;
  const int slow = w.addBody(Shape::circle(0.5), d);
  d.position = {10, 0};
  d.gravityScale = -1.0;
  const int rising = w.addBody(Shape::circle(0.5), d);
  d.position = {15, 100};
  d.gravityScale = 1.0;
  const int normal = w.addBody(Shape::circle(0.5), d);
  for (int i = 0; i < 60; ++i) w.step();
  CHECK_NEAR(w.body(floating).position.y, 100.0, 1e-9);
  CHECK(w.body(rising).position.y > 4.0);
  const double fallSlow = 100.0 - w.body(slow).position.y;
  const double fallNormal = 100.0 - w.body(normal).position.y;
  CHECK_NEAR(fallSlow / fallNormal, 0.5, 0.01);
}

TEST(potential_energy_follows_the_gravity_scale) {
  World w;
  BodyDef d;
  d.position = {0, 10};
  d.gravityScale = 0.5;
  w.addBody(Shape::circle(0.5), d);
  const double e0 = w.totalEnergy();
  for (int i = 0; i < 30; ++i) w.step();
  CHECK_NEAR(w.totalEnergy(), e0, std::fabs(e0) * 0.02);
}

TEST(force_and_impulse_api_wakes_sleeping_bodies) {
  World w;
  BodyDef g;
  g.isStatic = true;
  g.position = {0, -0.5};
  w.addBody(Shape::box(40, 1), g);
  const int b = addBox(w, {0, 0.25});
  for (int i = 0; i < 120; ++i) w.step();
  CHECK(w.isAsleep(b));
  w.applyImpulse(b, {0.5, 0.0});
  CHECK(!w.isAsleep(b));
  CHECK_NEAR(w.body(b).velocity.x, 0.5 * w.body(b).invMass, 1e-9);
  for (int i = 0; i < 400; ++i) w.step();
  CHECK(w.isAsleep(b));
  w.applyForce(b, {0.0, 400.0});
  CHECK(!w.isAsleep(b));
  w.step();
  CHECK(w.body(b).velocity.y > 0.0);
}

TEST(force_api_ignores_static_and_kinematic_bodies) {
  World w;
  BodyDef s;
  s.isStatic = true;
  const int a = w.addBody(Shape::box(1, 1), s);
  const int k = addKinematic(w, {5, 0}, {0, 0});
  w.applyImpulse(a, {10, 0});
  w.applyForce(k, {10, 0});
  w.applyAngularImpulse(k, 3.0);
  CHECK(w.body(a).velocity == Vec2(0, 0));
  CHECK(w.body(k).velocity == Vec2(0, 0));
  CHECK(w.body(k).angularVelocity == 0.0);
}

TEST(angular_impulse_and_set_velocity) {
  World w;
  w.settings.gravity = {0, 0};
  const int b = addBox(w, {0, 0}, 0.5);
  w.applyAngularImpulse(b, 2.0);
  CHECK_NEAR(w.body(b).angularVelocity, 2.0 * w.body(b).invInertia, 1e-12);
  w.setVelocity(b, {1, 2}, 3.0);
  CHECK(w.body(b).velocity == Vec2(1, 2));
  CHECK_NEAR(w.body(b).angularVelocity, 3.0, 1e-12);
  const int k = addKinematic(w, {9, 9}, {0, 0});
  w.setVelocity(k, {1, 0}, 0.0);
  w.step();
  CHECK(w.body(k).position.x > 9.0);
}
