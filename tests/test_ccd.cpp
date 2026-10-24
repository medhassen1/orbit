#include "scene.h"
#include "test.h"
#include "world.h"

using namespace orbit;

namespace {

World emptySpace() {
  World w;
  w.settings.gravity = {0, 0};
  return w;
}

int addWall(World& w, double x, double thickness) {
  BodyDef d;
  d.isStatic = true;
  d.position = {x, 0};
  d.restitution = 0.0;
  return w.addBody(Shape::box(thickness, 40), d);
}

}  // namespace

TEST(fast_circle_cannot_tunnel_through_a_thin_wall) {
  for (double speed : {30.0, 120.0, 600.0, 3000.0}) {
    World w = emptySpace();
    addWall(w, 10, 0.05);
    BodyDef d;
    d.velocity = {speed, 0};
    d.restitution = 0.0;
    const int ball = w.addBody(Shape::circle(0.1), d);
    for (int i = 0; i < 90; ++i) w.step();
    CHECK(w.body(ball).position.x < 10.0);
    CHECK(w.body(ball).position.x > 9.5);
  }
}

TEST(fast_polygons_cannot_tunnel_either) {
  World w = emptySpace();
  addWall(w, 10, 0.05);
  BodyDef d;
  d.velocity = {900, 15};
  d.angularVelocity = 8.0;
  d.restitution = 0.0;
  const int shard = w.addBody(Shape::polygon({{0, 0}, {0.6, 0}, {0.2, 0.4}}), d);
  for (int i = 0; i < 90; ++i) w.step();
  CHECK(w.body(shard).position.x < 10.0);
}

TEST(the_continuous_flag_switches_sweeping_off) {
  World w = emptySpace();
  w.settings.continuous = false;
  addWall(w, 10, 0.05);
  BodyDef d;
  d.velocity = {600, 0};
  const int ball = w.addBody(Shape::circle(0.1), d);
  for (int i = 0; i < 30; ++i) w.step();
  CHECK(w.body(ball).position.x > 10.0);  // it went straight through
  CHECK_EQ(w.stats().ccdBodies, 0);
}

TEST(only_bullets_are_swept_against_dynamic_bodies) {
  for (bool bullet : {false, true}) {
    World w = emptySpace();
    BodyDef plate;
    plate.position = {10, 0};
    plate.restitution = 0.0;
    const int target = w.addBody(Shape::box(0.05, 10), plate);
    BodyDef d;
    d.velocity = {900, 0};
    d.bullet = bullet;
    d.restitution = 0.0;
    const int shot = w.addBody(Shape::circle(0.05), d);
    for (int i = 0; i < 6; ++i) w.step();
    const bool through = w.body(shot).position.x > w.body(target).position.x + 0.5;
    CHECK(through != bullet);
  }
}

TEST(a_bullet_stops_at_the_plate_and_pushes_it) {
  World w = emptySpace();
  BodyDef plate;
  plate.position = {10, 0};
  plate.restitution = 0.0;
  plate.density = 0.2;
  const int target = w.addBody(Shape::box(0.05, 10), plate);
  BodyDef d;
  d.velocity = {900, 0};
  d.bullet = true;
  d.restitution = 0.0;
  d.density = 1.0;
  const int shot = w.addBody(Shape::circle(0.05), d);
  for (int i = 0; i < 12; ++i) w.step();
  CHECK(w.body(target).velocity.x > 1.0);
  CHECK(w.body(shot).position.x < w.body(target).position.x);
}

TEST(a_fast_fall_onto_the_floor_stops_on_the_floor) {
  World w;
  BodyDef floor;
  floor.isStatic = true;
  floor.position = {0, -0.025};
  floor.restitution = 0.0;
  w.addBody(Shape::box(100, 0.05), floor);
  BodyDef d;
  d.position = {0, 500};
  d.velocity = {0, -400};
  d.restitution = 0.0;
  const int ball = w.addBody(Shape::circle(0.2), d);
  for (int i = 0; i < 400; ++i) w.step();
  CHECK(w.body(ball).position.y > 0.19);
  CHECK(w.body(ball).position.y < 0.3);
  CHECK(w.body(ball).velocity.y > -0.5);
}

TEST(skimming_along_a_surface_is_not_slowed_by_sweeping) {
  World w;
  w.settings.gravity = {0, 0};
  BodyDef floor;
  floor.isStatic = true;
  floor.position = {0, -0.5};
  w.addBody(Shape::box(1000, 1), floor);
  BodyDef d;
  d.position = {0, 0.3};
  d.velocity = {200, 0};
  const int ball = w.addBody(Shape::circle(0.3), d);
  w.body(ball).friction = 0.0;
  for (int i = 0; i < 60; ++i) w.step();
  CHECK_NEAR(w.body(ball).position.x, 200.0, 1.0);
  CHECK_NEAR(w.body(ball).velocity.x, 200.0, 0.5);
}

TEST(slow_scenes_are_untouched_by_sweeping) {
  // Nothing in the stack scene moves fast, so sweeping must not change a single bit.
  auto run = [](bool continuous) {
    Scene s = loadSceneFile(std::string(ORBIT_SCENES_DIR) + "/stack.txt");
    s.world.settings.continuous = continuous;
    for (int i = 0; i < 200; ++i) s.world.step();
    return s.world.checksum();
  };
  CHECK(run(true) == run(false));
}

TEST(sweeping_reports_statistics_and_is_deterministic) {
  auto run = [] {
    World w = emptySpace();
    addWall(w, 10, 0.05);
    BodyDef d;
    d.velocity = {600, 0};
    w.addBody(Shape::circle(0.1), d);
    int bodies = 0, hits = 0;
    for (int i = 0; i < 40; ++i) {
      w.step();
      bodies += w.stats().ccdBodies;
      hits += w.stats().ccdHits;
    }
    return std::make_tuple(w.checksum(), bodies, hits);
  };
  const auto first = run();
  CHECK(first == run());
  CHECK(std::get<1>(first) > 0);
  CHECK(std::get<2>(first) > 0);
}

TEST(sleeping_and_sensor_bodies_are_never_swept) {
  World w = emptySpace();
  addWall(w, 10, 0.05);
  BodyDef d;
  d.velocity = {600, 0};
  d.sensor = true;
  const int ghost = w.addBody(Shape::circle(0.1), d);
  for (int i = 0; i < 30; ++i) w.step();
  CHECK(w.body(ghost).position.x > 10.0);  // a sensor passes through, as it should
  CHECK_EQ(w.stats().ccdBodies, 0);
}
