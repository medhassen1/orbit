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

