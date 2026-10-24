#include <algorithm>
#include <cmath>

#include "scene.h"
#include "test.h"
#include "world.h"

using namespace orbit;

namespace {

World stack(int n, double hertz, double damping = 1.0) {
  World w;
  w.settings.contactHertz = hertz;
  w.settings.contactDamping = damping;
  w.settings.allowSleeping = false;
  BodyDef g;
  g.isStatic = true;
  g.position = {0, -0.5};
  g.friction = 0.7;
  g.restitution = 0.0;
  w.addBody(Shape::box(60, 1), g);
  for (int i = 0; i < n; ++i) {
    BodyDef d;
    d.position = {0, 0.5 + i};
    d.friction = 0.5;
    d.restitution = 0.0;
    w.addBody(Shape::box(1, 1), d);
  }
  return w;
}

double topSink(const World& w, int n) { return (n - 0.5) - w.body(n).position.y; }

double worstSpeed(const World& w) {
  double worst = 0.0;
  for (const Body& b : w.bodies()) worst = std::max(worst, length(b.velocity));
  return worst;
}

}  // namespace

TEST(soft_contacts_hold_a_short_stack_up) {
  // Soft contacts use the one-point solver, so they suit short piles. Tall stacks want the rigid block solver.
  for (double hertz : {20.0, 30.0, 60.0}) {
    World w = stack(5, hertz);
    for (int i = 0; i < 600; ++i) w.step();
    CHECK(worstSpeed(w) < 0.05);
    CHECK(std::fabs(w.body(5).position.x) < 0.1);
    CHECK(topSink(w, 5) < 0.15);
  }
}

TEST(softer_contacts_sag_more) {
  auto sink = [](double hertz) {
    World w = stack(5, hertz);
    for (int i = 0; i < 600; ++i) w.step();
    return topSink(w, 5);
  };
  CHECK(sink(5.0) > sink(30.0));
  CHECK(sink(30.0) >= sink(0.0) - 1e-9);
}

TEST(soft_contacts_do_not_blunt_a_bounce) {
  auto rebound = [](double hertz) {
    World w;
    w.settings.contactHertz = hertz;
    BodyDef g;
    g.isStatic = true;
    g.position = {0, -0.5};
    g.restitution = 1.0;
    w.addBody(Shape::box(60, 1), g);
    BodyDef d;
    d.position = {0, 5.5};
    d.restitution = 1.0;
    const int ball = w.addBody(Shape::circle(0.5), d);
    bool bounced = false;
    double peak = 0.0, prev = 0.0;
    for (int s = 0; s < 3000; ++s) {
      w.step();
      const double vy = w.body(ball).velocity.y;
      if (!bounced && prev < -1.0 && vy > 0.0) bounced = true;
      if (bounced) peak = std::max(peak, w.body(ball).position.y - 0.5);
      if (bounced && vy < 0.0 && peak > 0.0) break;
      prev = vy;
    }
    return peak / 5.0;
  };
  CHECK_NEAR(rebound(30.0), rebound(0.0), 0.02);
}

TEST(soft_contacts_are_deterministic) {
  auto run = [] {
    World w = stack(8, 30.0);
    for (int i = 0; i < 300; ++i) w.step();
    return w.checksum();
  };
  CHECK(run() == run());
}

TEST(soft_contacts_skip_the_block_solver_and_still_agree_on_a_resting_box) {
  World soft = stack(1, 30.0);
  World rigid = stack(1, 0.0);
  for (int i = 0; i < 300; ++i) {
    soft.step();
    rigid.step();
  }
  CHECK_NEAR(soft.body(1).position.y, rigid.body(1).position.y, 0.02);
}

TEST(scene_parses_softcontacts) {
  Scene s = parseScene("softcontacts 30 0.7\n");
  CHECK_NEAR(s.world.settings.contactHertz, 30.0, 1e-12);
  CHECK_NEAR(s.world.settings.contactDamping, 0.7, 1e-12);
  CHECK_NEAR(parseScene("softcontacts 20\n").world.settings.contactDamping, 1.0, 1e-12);
  CHECK_EQ(parseScene("circle radius=1\n").world.settings.contactHertz, 0.0);
  for (const char* bad : {"softcontacts\n", "softcontacts -1\n", "softcontacts 20 -2\n", "softcontacts 5000\n", "softcontacts a\n"}) {
    bool threw = false;
    try {
      parseScene(bad);
    } catch (const SceneError&) {
      threw = true;
    }
    CHECK(threw);
  }
}
