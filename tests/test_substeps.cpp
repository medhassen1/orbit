#include "scene.h"
#include "test.h"
#include "world.h"

using namespace orbit;

namespace {

World dropWorld(int substeps) {
  World w;
  w.settings.substeps = substeps;
  BodyDef g;
  g.isStatic = true;
  g.position = {0, -0.5};
  w.addBody(Shape::box(20, 1), g);
  BodyDef d;
  d.position = {0, 5};
  d.restitution = 0.0;
  w.addBody(Shape::circle(0.5), d);
  return w;
}

}  // namespace

TEST(substeps_leave_the_step_length_and_clock_alone) {
  World w = dropWorld(4);
  const double dt = w.settings.dt;
  for (int i = 0; i < 30; ++i) w.step();
  CHECK_EQ(w.settings.dt, dt);
  CHECK_EQ(w.stepCount(), 30L);
  CHECK_NEAR(w.time(), 30.0 * dt, 1e-12);
}

TEST(substeps_cover_the_same_simulated_time) {
  // Free fall for half a second lands in nearly the same place however it is sliced.
  World one = dropWorld(1), four = dropWorld(4);
  for (int i = 0; i < 30; ++i) {
    one.step();
    four.step();
  }
  CHECK_NEAR(one.body(1).position.y, four.body(1).position.y, 0.06);
  CHECK_NEAR(four.body(1).velocity.y, -9.81 * 0.5, 0.2);
}

TEST(substeps_of_one_match_the_plain_step_bit_for_bit) {
  World a = dropWorld(1), b = dropWorld(1);
  b.settings.substeps = 0;  // anything below one means one
  for (int i = 0; i < 120; ++i) {
    a.step();
    b.step();
  }
  CHECK(a.checksum() == b.checksum());
}

TEST(substeps_are_deterministic) {
  auto run = [] {
    World w = dropWorld(3);
    for (int i = 0; i < 200; ++i) w.step();
    return w.checksum();
  };
  CHECK(run() == run());
}

TEST(substeps_report_summed_sweep_statistics) {
  World w;
  w.settings.gravity = {0, 0};
  w.settings.substeps = 4;
  BodyDef wall;
  wall.isStatic = true;
  wall.position = {10, 0};
  wall.restitution = 0.0;
  w.addBody(Shape::box(0.05, 40), wall);
  BodyDef d;
  d.velocity = {1200, 0};
  d.restitution = 0.0;
  w.addBody(Shape::circle(0.1), d);
  w.step();
  CHECK(w.stats().ccdBodies >= 1);
  CHECK(w.stats().ccdHits >= 1);
}

TEST(sensor_events_carry_the_outer_step_number) {
  World w;
  w.settings.substeps = 5;
  w.settings.gravity = {0, 0};
  BodyDef zone;
  zone.isStatic = true;
  zone.sensor = true;
  zone.position = {1, 0};
  w.addBody(Shape::box(1, 1), zone);
  BodyDef d;
  d.position = {-1, 0};
  d.velocity = {10, 0};
  w.addBody(Shape::circle(0.2), d);
  for (int i = 0; i < 20; ++i) w.step();
  CHECK(!w.eventLog().empty());
  CHECK(w.eventLog()[0].step < 20);
  CHECK(w.eventLog()[0].kind == SensorEvent::Kind::Begin);
}

TEST(scene_parses_substeps) {
  CHECK_EQ(parseScene("substeps 4\n").world.settings.substeps, 4);
  CHECK_EQ(parseScene("circle radius=1\n").world.settings.substeps, 1);
  for (const char* bad : {"substeps 0\n", "substeps 65\n", "substeps 2.5\n", "substeps\n"}) {
    bool threw = false;
    try {
      parseScene(bad);
    } catch (const SceneError&) {
      threw = true;
    }
    CHECK(threw);
  }
}
