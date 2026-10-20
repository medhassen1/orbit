#include <cmath>

#include "test.h"
#include "world.h"

using namespace orbit;

namespace {

int addGround(World& w) {
  BodyDef d;
  d.position = {0, -0.5};
  d.isStatic = true;
  d.friction = 0.7;
  return w.addBody(Shape::box(100, 1), d);
}

int addBox(World& w, Vec2 pos, double s = 1.0) {
  BodyDef d;
  d.position = pos;
  d.friction = 0.7;
  return w.addBody(Shape::box(s, s), d);
}

int addBall(World& w, Vec2 pos, double r = 0.5) {
  BodyDef d;
  d.position = pos;
  return w.addBody(Shape::circle(r), d);
}

void run(World& w, int steps) {
  for (int i = 0; i < steps; ++i) w.step();
}

}  // namespace

TEST(sleep_resting_box_falls_asleep_after_the_delay) {
  World w;
  addGround(w);
  const int box = addBox(w, {0, 0.5});
  run(w, 30);
  CHECK(!w.isAsleep(box));  // too early
  run(w, 120);
  CHECK(w.isAsleep(box));
  CHECK(w.body(box).velocity == Vec2(0, 0));
  CHECK(w.sleepingCount() == 1);
}

TEST(sleep_falling_body_stays_awake) {
  World w;
  const int ball = addBall(w, {0, 100});
  run(w, 90);
  CHECK(!w.isAsleep(ball));
  CHECK(w.body(ball).velocity.y < -5.0);
}

TEST(sleep_sleeping_bodies_do_not_move_or_cost_contacts) {
  World w;
  addGround(w);
  const int box = addBox(w, {0, 0.5});
  run(w, 150);
  CHECK(w.isAsleep(box));
  const Vec2 where = w.body(box).position;
  const auto sum = w.checksum();
  run(w, 100);
  CHECK(w.body(box).position == where);
  CHECK(w.checksum() == sum);
  CHECK(w.stats().manifolds == 0);
}

