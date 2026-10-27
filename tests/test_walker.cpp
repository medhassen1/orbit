#include <cmath>

#include "scene.h"
#include "test.h"
#include "world.h"

using namespace orbit;

namespace {

void floor(World& w, double friction = 0.8) {
  BodyDef g;
  g.isStatic = true;
  g.position = {0, -0.5};
  g.friction = friction;
  g.restitution = 0.0;
  w.addBody(Shape::box(80, 1), g);
}

// A standing capsule: 0.8 m between the cap centres plus 0.3 m caps, so 1.4 m tall.
int addWalker(World& w, Vec2 pos, double speed, double accel = 30.0, double friction = 0.2) {
  BodyDef d;
  d.position = pos;
  d.angle = kPi / 2;
  d.fixedRotation = true;
  d.walks = true;
  d.walkSpeed = speed;
  d.walkAccel = accel;
  d.friction = friction;
  d.restitution = 0.0;
  return w.addBody(Shape::capsule(0.8, 0.3), d);
}

std::string parseError(const std::string& text) {
  try {
    parseScene(text);
  } catch (const SceneError& e) {
    return e.what();
  }
  return "";
}

}  // namespace

TEST(a_walker_reaches_its_target_speed) {
  World w;
  floor(w);
  const int c = addWalker(w, {0, 0.7}, 2.0);
  for (int i = 0; i < 60; ++i) w.step();
  CHECK_NEAR(w.body(c).velocity.x, 2.0, 0.1);  // friction takes a little back each step
  CHECK(w.body(c).position.x > 1.5);
  CHECK_NEAR(w.body(c).angle, kPi / 2, 1e-9);  // fixed rotation: it stays upright
}

TEST(walk_acceleration_limits_how_fast_the_speed_changes) {
  World w;
  floor(w);
  const int c = addWalker(w, {0, 0.7}, 4.0, 2.0, 0.0);  // frictionless, so only the walk limit matters
  for (int i = 0; i < 30; ++i) w.step();  // half a second at 2 m/s^2
  CHECK_NEAR(w.body(c).velocity.x, 1.0, 0.05);
}

TEST(a_walker_can_turn_around) {
  World w;
  floor(w);
  const int c = addWalker(w, {0, 0.7}, 2.0);
  for (int i = 0; i < 60; ++i) w.step();
  w.body(c).walkSpeed = -2.0;
  for (int i = 0; i < 60; ++i) w.step();
  CHECK_NEAR(w.body(c).velocity.x, -2.0, 0.1);
}

TEST(a_walker_stops_against_a_wall) {
  World w;
  floor(w);
  BodyDef wall;
  wall.isStatic = true;
  wall.position = {5.5, 2};
  w.addBody(Shape::box(1, 4), wall);
  const int c = addWalker(w, {0, 0.7}, 3.0);
  for (int i = 0; i < 240; ++i) w.step();
  CHECK(w.body(c).position.x < 5.0 - 0.3 + 0.03);  // wall face at x = 5, capsule radius 0.3
  CHECK(w.body(c).position.x > 4.5);
  CHECK(std::fabs(w.body(c).velocity.x) < 0.1);
}

TEST(a_walker_never_falls_asleep) {
  World w;
  floor(w);
  const int c = addWalker(w, {0, 0.7}, 0.0);
  for (int i = 0; i < 300; ++i) w.step();
  CHECK(!w.isAsleep(c));
  CHECK(!w.body(c).allowSleep);
}

TEST(a_round_bottomed_walker_climbs_a_low_step_but_not_a_high_one) {
  for (double height : {0.1, 0.5}) {
    World w;
    floor(w);
    BodyDef step;
    step.isStatic = true;
    step.position = {4.0, height / 2};
    w.addBody(Shape::box(2.0, height), step);  // top surface at y = height, from x = 3 to x = 5
    const int c = addWalker(w, {0, 0.7}, 2.0);
    for (int i = 0; i < 130; ++i) w.step();    // about 4 m of walking: halfway across the step if it can climb
    if (height < 0.2) {
      CHECK(w.body(c).position.x > 3.8);                       // up and over the edge
      CHECK_NEAR(w.body(c).position.y, height + 0.7, 0.03);    // standing on top of the step
    } else {
      CHECK(w.body(c).position.x < 3.0);                       // blocked by the face of the step
      CHECK_NEAR(w.body(c).position.y, 0.7, 0.03);
    }
  }
}

TEST(a_walker_standing_still_on_a_moving_platform_is_carried_along) {
  World w;
  BodyDef p;
  p.kinematic = true;
  p.velocity = {1.0, 0.0};
  p.position = {0, -0.25};
  p.friction = 0.8;
  w.addBody(Shape::box(80, 0.5), p);
  const int c = addWalker(w, {0, 0.7}, 1.0, 30.0, 0.8);  // wants to move at the platform's speed
  for (int i = 0; i < 240; ++i) w.step();
  CHECK_NEAR(w.body(c).position.x, 4.0, 0.3);
}

TEST(a_walker_climbs_a_gentle_slope_and_slips_down_a_steep_one) {
  for (double degrees : {10.0, 50.0}) {
    World w;
    const double a = degrees * kPi / 180.0;
    BodyDef ramp;
    ramp.isStatic = true;
    ramp.angle = a;
    ramp.friction = 0.6;
    ramp.restitution = 0.0;
    w.addBody(Shape::box(60, 1), ramp);
    // Start on the ramp surface, 3 m up the slope axis from the origin.
    const Vec2 start = Rot(a).apply({3.0, 0.5 + 0.7});
    const int c = addWalker(w, start, 1.5, 30.0, 0.6);
    // Aim the walker along the slope: its target is horizontal, so on a ramp it fights gravity only through friction.
    for (int i = 0; i < 180; ++i) w.step();
    if (degrees < 20.0) CHECK(w.body(c).position.x > start.x + 0.5);
    else CHECK(w.body(c).position.x < start.x + 0.5);
  }
}

TEST(scene_walkers_and_their_errors) {
  Scene s = parseScene("capsule length=0.8 radius=0.3 angle=90 fixedrotation walk=2.5 walkaccel=10 pos=0,1\n");
  const Body& b = s.world.body(0);
  CHECK(b.walks && b.walkSpeed == 2.5 && b.walkAccel == 10.0 && !b.allowSleep && b.fixedRotation);
  CHECK(parseError("circle radius=1 walkaccel=3\n").find("walkaccel= needs walk") != std::string::npos);
  CHECK(parseError("circle radius=1 walk=1 walkaccel=0\n").find("walkaccel must be positive") != std::string::npos);
  CHECK(parseError("circle radius=1 walk=1 static\n").find("only a dynamic body can walk") != std::string::npos);
  CHECK(parseError("circle radius=1 walk=1 kinematic\n").find("only a dynamic body can walk") != std::string::npos);
}
