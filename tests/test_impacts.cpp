#include <algorithm>
#include <cmath>

#include "scene.h"
#include "test.h"
#include "world.h"

using namespace orbit;

namespace {

World tightRow(int balls, bool sequential, double restitution = 1.0) {
  World w;
  w.settings.gravity = {0, 0};
  w.settings.sequentialImpacts = sequential;
  for (int i = 0; i < balls; ++i) {
    BodyDef d;
    d.position = {i * 1.0, 0};
    d.restitution = restitution;
    d.friction = 0.0;
    if (i == 0) d.velocity = {5, 0};
    w.addBody(Shape::circle(0.5), d);
  }
  return w;
}

}  // namespace

TEST(a_simultaneous_impact_conserves_energy_in_a_tight_row) {
  for (int n : {3, 4, 6}) {
    World w = tightRow(n, false);
    const double e0 = w.kineticEnergy();
    const Vec2 p0 = w.momentum();
    for (int i = 0; i < 240; ++i) w.step();
    CHECK_NEAR(w.kineticEnergy() / e0, 1.0, 0.02);
    CHECK_NEAR(w.momentum().x, p0.x, 1e-6);
    CHECK(w.body(0).velocity.x < 0.0);  // the striker rebounds, the rest travel as one clump
  }
}

TEST(a_row_of_touching_balls_never_gains_energy_while_resting_in_contact) {
  // Balls sitting still against each other must stay still: no step may kick them.
  World w = tightRow(5, false);
  w.body(0).velocity = {0, 0};
  for (int i = 0; i < 600; ++i) w.step();
  for (const Body& b : w.bodies()) CHECK(length(b.velocity) < 1e-6);
}

TEST(sequential_impacts_pass_the_blow_down_the_row) {
  for (int n : {3, 5, 8}) {
    World w = tightRow(n, true);
    const double e0 = w.kineticEnergy();
    for (int i = 0; i < 60; ++i) w.step();
    for (int i = 0; i + 1 < n; ++i) CHECK_NEAR(w.body(i).velocity.x, 0.0, 1e-9);
    CHECK_NEAR(w.body(n - 1).velocity.x, 5.0, 1e-9);
    CHECK_NEAR(w.kineticEnergy() / e0, 1.0, 1e-9);
  }
}

TEST(sequential_impacts_lose_energy_when_the_balls_are_not_elastic) {
  World w = tightRow(5, true, 0.5);
  const double e0 = w.kineticEnergy();
  const Vec2 p0 = w.momentum();
  double last = e0;
  for (int i = 0; i < 120; ++i) {
    w.step();
    CHECK(w.kineticEnergy() <= last + 1e-9);
    last = w.kineticEnergy();
  }
  CHECK(w.kineticEnergy() < 0.9 * e0);
  CHECK_NEAR(w.momentum().x, p0.x, 1e-6);
}

TEST(sequential_impacts_handle_unequal_masses) {
  // A heavy striker hitting a chain: momentum is conserved and nothing moves backwards faster than it should.
  World w;
  w.settings.gravity = {0, 0};
  w.settings.sequentialImpacts = true;
  BodyDef heavy;
  heavy.velocity = {4, 0};
  heavy.density = 8.0;
  heavy.restitution = 1.0;
  heavy.friction = 0.0;
  w.addBody(Shape::circle(0.5), heavy);
  for (int i = 1; i <= 3; ++i) {
    BodyDef d;
    d.position = {i * 1.0, 0};
    d.restitution = 1.0;
    d.friction = 0.0;
    w.addBody(Shape::circle(0.5), d);
  }
  const double e0 = w.kineticEnergy();
  const Vec2 p0 = w.momentum();
  for (int i = 0; i < 120; ++i) w.step();
  CHECK_NEAR(w.momentum().x, p0.x, 1e-6);
  CHECK(w.kineticEnergy() <= e0 + 1e-6);
  CHECK(w.kineticEnergy() > 0.9 * e0);
}

TEST(sequential_mode_keeps_a_ball_bounce_exact) {
  World w;
  w.settings.sequentialImpacts = true;
  BodyDef g;
  g.isStatic = true;
  g.position = {0, -0.5};
  g.restitution = 1.0;
  g.friction = 0.0;
  w.addBody(Shape::box(60, 1), g);
  BodyDef d;
  d.position = {0, 5.5};
  d.restitution = 1.0;
  d.friction = 0.0;
  const int ball = w.addBody(Shape::circle(0.5), d);
  bool bounced = false;
  double peak = 0.0, prev = 0.0;
  for (int s = 0; s < 5000 && !(bounced && w.body(ball).velocity.y < 0.0 && peak > 0.0); ++s) {
    w.step();
    const double vy = w.body(ball).velocity.y;
    if (!bounced && prev < -1.0 && vy > 0.0) bounced = true;
    if (bounced) peak = std::max(peak, w.body(ball).position.y - 0.5);
    prev = vy;
  }
  CHECK(bounced);
  CHECK_NEAR(peak / 5.0, 1.0, 0.01);
}

TEST(a_flat_box_landing_still_bounces_straight_up_in_sequential_mode) {
  // Two-point manifolds always use the simultaneous rule, so a flat landing does not start a spin.
  World w;
  w.settings.sequentialImpacts = true;
  BodyDef g;
  g.isStatic = true;
  g.position = {0, -0.5};
  g.restitution = 1.0;
  w.addBody(Shape::box(60, 1), g);
  BodyDef d;
  d.position = {0, 3.0};
  d.restitution = 1.0;
  const int box = w.addBody(Shape::box(1, 1), d);
  for (int i = 0; i < 90; ++i) w.step();
  CHECK(std::fabs(w.body(box).angularVelocity) < 1e-6);
  CHECK(w.body(box).velocity.y > -9.0);
}

TEST(the_tight_cradle_scene_sends_the_last_ball_off) {
  Scene s = loadSceneFile(std::string(ORBIT_SCENES_DIR) + "/cradle_tight.txt");
  CHECK(s.world.settings.sequentialImpacts);
  const int last = static_cast<int>(s.world.bodies().size()) - 1;
  for (int i = 0; i < 40; ++i) s.world.step();
  CHECK_NEAR(s.world.body(last).velocity.x, 5.0, 1e-6);
  CHECK_NEAR(s.world.body(2).velocity.x, 0.0, 1e-6);
}

TEST(scene_parses_the_impacts_directive) {
  CHECK(parseScene("impacts sequential\n").world.settings.sequentialImpacts);
  CHECK(!parseScene("impacts simultaneous\n").world.settings.sequentialImpacts);
  CHECK(!parseScene("circle radius=1\n").world.settings.sequentialImpacts);
  bool threw = false;
  try {
    parseScene("impacts maybe\n");
  } catch (const SceneError&) {
    threw = true;
  }
  CHECK(threw);
}
