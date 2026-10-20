#include <cmath>

#include "test.h"
#include "world.h"

using namespace orbit;

namespace {

int addSensor(World& w, Vec2 pos, double hw, double hh) {
  BodyDef d;
  d.position = pos;
  d.isStatic = true;
  d.sensor = true;
  return w.addBody(Shape::box(2 * hw, 2 * hh), d);
}

int addBall(World& w, Vec2 pos, double r = 0.25) {
  BodyDef d;
  d.position = pos;
  return w.addBody(Shape::circle(r), d);
}

}  // namespace

TEST(sensor_reports_begin_then_end_as_a_body_passes_through) {
  World w;
  const int zone = addSensor(w, {0, 5}, 2, 1);
  const int ball = addBall(w, {0, 9});
  for (int i = 0; i < 120; ++i) w.step();
  const auto& log = w.eventLog();
  CHECK(log.size() == 2);
  if (log.size() == 2) {
    CHECK(log[0].kind == SensorEvent::Kind::Begin);
    CHECK(log[1].kind == SensorEvent::Kind::End);
    CHECK(log[0].sensor == zone && log[0].other == ball);
    CHECK(log[1].sensor == zone && log[1].other == ball);
    CHECK(log[0].step < log[1].step);
  }
}

TEST(sensor_does_not_disturb_the_body_passing_through) {
  auto fall = [](bool withSensor) {
    World w;
    if (withSensor) addSensor(w, {0, 5}, 2, 1);
    const int ball = addBall(w, {0, 9});
    for (int i = 0; i < 90; ++i) w.step();
    return w.body(ball).position.y;
  };
  CHECK(fall(true) == fall(false));  // bit for bit
}

TEST(sensor_creates_no_contacts) {
  World w;
  addSensor(w, {0, 0}, 2, 2);
  addBall(w, {0, 0.2});
  w.settings.gravity = {0, 0};
  w.step();
  CHECK(w.manifolds().empty());
  CHECK(w.events().size() == 1);
}

TEST(sensor_events_cover_only_the_step_they_happen_in) {
  World w;
  addSensor(w, {0, 5}, 2, 1);
  addBall(w, {0, 7});
  std::size_t stepsWithEvents = 0;
  for (int i = 0; i < 120; ++i) {
    w.step();
    if (!w.events().empty()) ++stepsWithEvents;
  }
  CHECK(stepsWithEvents == 2);
  CHECK(w.eventLog().size() == 2);
}

TEST(sensor_callback_fires_for_every_event) {
  World w;
  addSensor(w, {0, 5}, 2, 1);
  addBall(w, {0, 7});
  addBall(w, {0.5, 8});
  int calls = 0;
  int begins = 0;
  w.onSensorEvent = [&](const SensorEvent& e) {
    ++calls;
    if (e.kind == SensorEvent::Kind::Begin) ++begins;
  };
  for (int i = 0; i < 150; ++i) w.step();
  CHECK(calls == static_cast<int>(w.eventLog().size()));
  CHECK(begins == 2);
  CHECK(calls == 4);
}

TEST(sensor_resting_body_inside_gives_one_begin_and_no_end) {
  World w;
  w.settings.gravity = {0, 0};
  addSensor(w, {0, 0}, 3, 3);
  addBall(w, {0, 0});
  for (int i = 0; i < 100; ++i) w.step();
  CHECK(w.eventLog().size() == 1);
  CHECK(w.eventLog()[0].kind == SensorEvent::Kind::Begin);
}

TEST(sensor_two_sensors_ignore_each_other) {
  World w;
  w.settings.gravity = {0, 0};
  addSensor(w, {0, 0}, 1, 1);
  BodyDef d;
  d.sensor = true;
  w.addBody(Shape::circle(0.5), d);
  w.step();
  CHECK(w.eventLog().empty());
}

TEST(sensor_still_sees_a_body_that_fell_asleep_inside_it) {
  World w;
  BodyDef g;
  g.position = {0, -0.5};
  g.isStatic = true;
  w.addBody(Shape::box(20, 1), g);
  addSensor(w, {0, 0.5}, 2, 0.4);
  const int ball = addBall(w, {0, 1.5}, 0.3);
  for (int i = 0; i < 200; ++i) w.step();
  CHECK(w.isAsleep(ball));
  CHECK(w.eventLog().size() == 1);  // still inside; sleeping does not end the overlap
}

TEST(filter_mask_lets_a_body_fall_through_ground) {
  World w;
  BodyDef g;
  g.position = {0, -0.5};
  g.isStatic = true;
  g.filter.category = 0x2;
  w.addBody(Shape::box(20, 1), g);
  BodyDef b;
  b.position = {0, 2};
  b.filter.category = 0x1;
  b.filter.mask = 0x1;  // ignores category 2
  const int ghost = w.addBody(Shape::circle(0.5), b);
  BodyDef c = b;
  c.position = {3, 2};
  c.filter.mask = 0xFFFFFFFFu;
  const int solid = w.addBody(Shape::circle(0.5), c);
  for (int i = 0; i < 180; ++i) w.step();
  CHECK(w.body(ghost).position.y < -3.0);
  CHECK(w.body(solid).position.y > 0.4);
}

TEST(filter_negative_group_makes_overlapping_bodies_pass_through) {
  World w;
  w.settings.gravity = {0, 0};
  BodyDef d;
  d.filter.group = -1;
  d.position = {0, 0};
  w.addBody(Shape::box(1, 1), d);
  d.position = {0.2, 0};
  w.addBody(Shape::box(1, 1), d);
  w.step();
  CHECK(w.manifolds().empty());
}

