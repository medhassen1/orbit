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

TEST(sleep_whole_stack_sleeps_together) {
  World w;
  addGround(w);
  const int a = addBox(w, {0, 0.5});
  const int b = addBox(w, {0, 1.5});
  const int c = addBox(w, {0, 2.5});
  long firstAsleep = -1;
  for (int i = 0; i < 400 && firstAsleep < 0; ++i) {
    w.step();
    if (w.isAsleep(a) || w.isAsleep(b) || w.isAsleep(c)) firstAsleep = w.stepCount();
  }
  CHECK(firstAsleep > 0);
  CHECK(w.isAsleep(a) && w.isAsleep(b) && w.isAsleep(c));  // one island, one fate
  CHECK(w.sleepingCount() == 3);
}

TEST(sleep_wakes_when_another_body_lands_on_it) {
  World w;
  addGround(w);
  const int box = addBox(w, {0, 0.5});
  run(w, 150);
  CHECK(w.isAsleep(box));
  const int ball = addBall(w, {0, 4.0}, 0.3);
  bool woke = false;
  for (int i = 0; i < 90; ++i) {
    w.step();
    woke = woke || !w.isAsleep(box);
  }
  CHECK(woke);                           // the landing ball woke the box
  CHECK(w.body(ball).position.y > 0.9);  // and it rests on top instead of falling through
}

TEST(sleep_contact_wakes_the_whole_sleeping_island) {
  World w;
  addGround(w);
  const int a = addBox(w, {0, 0.5});
  const int b = addBox(w, {0, 1.5});
  run(w, 200);
  CHECK(w.isAsleep(a) && w.isAsleep(b));
  const int ball = addBall(w, {0, 6}, 0.3);
  bool woke = false;
  for (int i = 0; i < 90; ++i) {
    w.step();
    if (!w.isAsleep(a) && !w.isAsleep(b)) woke = true;
    if (!w.isAsleep(a)) CHECK(!w.isAsleep(b));  // never one without the other
  }
  CHECK(woke);
  (void)ball;
}

TEST(sleep_force_wakes_a_sleeping_body) {
  World w;
  addGround(w);
  const int box = addBox(w, {0, 0.5});
  run(w, 150);
  CHECK(w.isAsleep(box));
  w.body(box).applyForce({500, 0});
  w.step();
  CHECK(!w.isAsleep(box));
  run(w, 10);
  CHECK(w.body(box).position.x > 0.0);
}

TEST(sleep_manual_wake_and_sleep) {
  World w;
  addGround(w);
  const int a = addBox(w, {0, 0.5});
  const int b = addBox(w, {5, 0.5});
  run(w, 150);
  CHECK(w.sleepingCount() == 2);
  w.wake(a);
  CHECK(!w.isAsleep(a) && w.isAsleep(b));  // islands wake independently
  w.sleep(a);
  CHECK(w.isAsleep(a));
  CHECK(w.body(a).velocity == Vec2(0, 0));
}

