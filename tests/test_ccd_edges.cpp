#include <cmath>

#include "test.h"
#include "world.h"

using namespace orbit;

namespace {

World space() {
  World w;
  w.settings.gravity = {0, 0};
  return w;
}

int thinWall(World& w, Vec2 at, double angleDeg, double thickness = 0.05, double length = 60.0) {
  BodyDef d;
  d.isStatic = true;
  d.position = at;
  d.angle = angleDeg * kPi / 180.0;
  d.restitution = 0.0;
  return w.addBody(Shape::box(thickness, length), d);
}

}  // namespace

TEST(a_fast_circle_cannot_cross_a_tilted_thin_wall) {
  for (double angle : {15.0, 30.0, 60.0}) {
    World w = space();
    thinWall(w, {10, 0}, angle);
    BodyDef d;
    d.velocity = {500, 0};
    d.restitution = 0.0;
    const int ball = w.addBody(Shape::circle(0.1), d);
    for (int i = 0; i < 90; ++i) w.step();
    // The wall's normal side facing the ball: the ball's centre must stay on its starting side.
    const Vec2 n(std::cos(angle * kPi / 180.0), std::sin(angle * kPi / 180.0));
    CHECK(dot(w.body(ball).position - Vec2(10, 0), n) < 0.0);
  }
}

TEST(a_fast_box_cannot_cross_a_thin_wall_even_when_spinning) {
  World w = space();
  thinWall(w, {10, 0}, 0.0);
  BodyDef d;
  d.velocity = {700, 12};
  d.angularVelocity = 15.0;
  d.restitution = 0.0;
  const int box = w.addBody(Shape::box(0.4, 0.2), d);
  for (int i = 0; i < 90; ++i) {
    w.step();
    CHECK(w.body(box).position.x < 10.0);
  }
}

TEST(a_fast_pendulum_bob_cannot_swing_through_a_thin_wall) {
  World w = space();
  w.settings.gravity = {0, -9.81};
  BodyDef hook;
  hook.isStatic = true;
  hook.position = {0, 10};
  const int anchor = w.addBody(Shape::box(0.2, 0.2), hook);
  BodyDef bob;
  bob.position = {5, 10};
  bob.velocity = {0, -60};  // a violent swing
  bob.restitution = 0.0;
  const int b = w.addBody(Shape::circle(0.3), bob);
  JointDef j;
  j.type = JointType::Revolute;
  j.a = anchor;
  j.b = b;
  j.localAnchorA = {0, 0};
  j.localAnchorB = w.body(b).toLocal({0, 10});
  w.addJoint(j);
  // A thin horizontal shelf the bob's arc crosses at the bottom of the swing.
  BodyDef shelf;
  shelf.isStatic = true;
  shelf.position = {0, 6};
  shelf.restitution = 0.0;
  w.addBody(Shape::box(30, 0.05), shelf);
  for (int i = 0; i < 120; ++i) {
    w.step();
    CHECK(w.body(b).position.y > 5.9);
  }
}

TEST(two_bullets_aimed_at_each_other_do_not_pass_through_one_another) {
  World w = space();
  BodyDef a;
  a.position = {-10, 0};
  a.velocity = {600, 0};
  a.bullet = true;
  a.restitution = 0.0;
  const int left = w.addBody(Shape::circle(0.1), a);
  BodyDef b = a;
  b.position = {10, 0};
  b.velocity = {-600, 0};
  const int right = w.addBody(Shape::circle(0.1), b);
  for (int i = 0; i < 60; ++i) {
    w.step();
    CHECK(w.body(left).position.x < w.body(right).position.x + 1e-6);
  }
}

TEST(a_bullet_cannot_skip_over_a_fast_moving_plate_coming_the_other_way) {
  World w = space();
  BodyDef plate;
  plate.position = {20, 0};
  plate.velocity = {-300, 0};
  plate.restitution = 0.0;
  const int p = w.addBody(Shape::box(0.05, 6), plate);
  BodyDef shot;
  shot.position = {0, 0};
  shot.velocity = {500, 0};
  shot.bullet = true;
  shot.restitution = 0.0;
  const int s = w.addBody(Shape::circle(0.1), shot);
  for (int i = 0; i < 40; ++i) {
    w.step();
    CHECK(w.body(s).position.x <= w.body(p).position.x + 0.2);
  }
}

TEST(sweeping_ignores_bodies_the_collision_filter_forbids) {
  World w = space();
  BodyDef wall;
  wall.isStatic = true;
  wall.position = {10, 0};
  wall.filter.category = 2;
  const int wallId = w.addBody(Shape::box(0.05, 40), wall);
  BodyDef d;
  d.velocity = {600, 0};
  d.filter.mask = 1;  // does not collide with category 2
  const int ghost = w.addBody(Shape::circle(0.1), d);
  for (int i = 0; i < 30; ++i) w.step();
  CHECK(w.body(ghost).position.x > w.body(wallId).position.x + 1.0);
  CHECK_EQ(w.stats().ccdHits, 0);
}

TEST(jointed_bodies_are_not_swept_against_each_other) {
  World w = space();
  BodyDef a;
  a.position = {0, 0};
  a.velocity = {200, 0};
  const int ba = w.addBody(Shape::box(1, 1), a);
  BodyDef b;
  b.position = {1.5, 0};
  b.velocity = {200, 0};
  const int bb = w.addBody(Shape::box(1, 1), b);
  JointDef j;
  j.type = JointType::Weld;
  j.a = ba;
  j.b = bb;
  j.localAnchorA = w.body(ba).toLocal({0.75, 0});
  j.localAnchorB = w.body(bb).toLocal({0.75, 0});
  w.addJoint(j);
  for (int i = 0; i < 20; ++i) w.step();
  // The pair keeps flying together at the speed it started with.
  CHECK(w.body(ba).velocity.x > 150.0);
  CHECK(w.body(bb).position.x - w.body(ba).position.x > 1.0);
}
