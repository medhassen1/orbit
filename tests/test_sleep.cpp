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

TEST(sleep_can_be_disabled_per_body_and_per_world) {
  World w;
  addGround(w);
  const int stubborn = addBox(w, {0, 0.5});
  w.body(stubborn).allowSleep = false;
  const int other = addBox(w, {5, 0.5});
  run(w, 200);
  CHECK(!w.isAsleep(stubborn));
  CHECK(w.isAsleep(other));

  World never;
  never.settings.allowSleeping = false;
  addGround(never);
  const int box = addBox(never, {0, 0.5});
  run(never, 200);
  CHECK(!never.isAsleep(box));
}

TEST(sleep_island_with_one_moving_body_stays_awake) {
  World w;
  addGround(w);
  const int a = addBox(w, {0, 0.5});
  const int b = addBox(w, {1.0, 0.5});  // touching a
  w.body(b).velocity = {0, 0};
  w.body(b).allowSleep = false;
  run(w, 200);
  CHECK(!w.isAsleep(a));  // a's island includes b, which refuses to sleep
}

TEST(sleep_jointed_bodies_sleep_and_wake_together) {
  World w;
  BodyDef s;
  s.position = {0, 5};
  s.isStatic = true;
  const int pivot = w.addBody(Shape::box(0.2, 0.2), s);
  const int bob = addBall(w, {0, 3}, 0.2);  // hangs straight down: already at rest
  JointDef d;
  d.type = JointType::Distance;
  d.a = pivot;
  d.b = bob;
  d.length = 2.0;
  w.addJoint(d);
  run(w, 200);
  CHECK(w.isAsleep(bob));
  w.wake(bob);
  CHECK(!w.isAsleep(bob));
}

TEST(sleep_does_not_change_where_things_settle) {
  auto settle = [](bool sleeping) {
    World w;
    w.settings.allowSleeping = sleeping;
    addGround(w);
    for (int i = 0; i < 4; ++i) addBox(w, {0.05 * i, 0.5 + i * 1.0});
    run(w, 400);
    return w.body(4).position;
  };
  const Vec2 a = settle(true);
  const Vec2 b = settle(false);
  CHECK(distance(a, b) < 0.02);
}

TEST(sleep_stats_count_awake_bodies_and_islands) {
  World w;
  w.settings.allowSleeping = false;
  addGround(w);
  addBox(w, {0, 0.5});
  addBox(w, {0, 1.5});   // stacked on the first: same island
  addBox(w, {8, 0.5});   // alone
  addBall(w, {-8, 6});   // falling, alone
  run(w, 5);
  CHECK(w.stats().awake == 4);
  CHECK(w.stats().islands == 3);
}

TEST(sleep_stats_drop_to_zero_when_everything_sleeps) {
  World w;
  addGround(w);
  addBox(w, {0, 0.5});
  addBox(w, {4, 0.5});
  run(w, 200);
  CHECK(w.stats().awake == 0);
  CHECK(w.stats().islands == 0);
  CHECK(w.sleepingCount() == 2);
}

