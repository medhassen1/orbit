#include <algorithm>
#include <cmath>

#include "scene.h"
#include "test.h"
#include "world.h"

using namespace orbit;

namespace {

World tower(int boxes, int relax) {
  World w;
  w.settings.relaxIterations = relax;
  BodyDef g;
  g.isStatic = true;
  g.position = {0, -0.5};
  g.restitution = 0.0;
  w.addBody(Shape::box(60, 1), g);
  for (int i = 0; i < boxes; ++i) {
    BodyDef d;
    d.position = {0, 0.5 + i};
    d.restitution = 0.0;
    w.addBody(Shape::box(1, 1), d);
  }
  return w;
}

double sag(int boxes, int relax) {
  World w = tower(boxes, relax);
  for (int i = 0; i < 600; ++i) w.step();
  return (boxes - 0.5) - w.body(boxes).position.y;
}

}  // namespace

TEST(relaxation_reduces_the_sag_of_a_tall_stack) {
  const double plain = sag(40, 0);
  CHECK(sag(40, 2) < plain);
  CHECK(sag(40, 8) < plain);
  CHECK(sag(40, 8) < 0.75 * plain);
}

TEST(relaxation_leaves_a_bounce_alone) {
  for (int relax : {0, 2, 8}) {
    World w;
    w.settings.relaxIterations = relax;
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
    CHECK_NEAR(peak / 5.0, 1.0, 0.01);
  }
}

TEST(relaxation_keeps_tall_stacks_standing) {
  for (int relax : {0, 2, 6}) {
    World w = tower(24, relax);
    for (int i = 0; i < 600; ++i) w.step();
    CHECK(std::fabs(w.body(24).position.x) < 0.01);
    CHECK(w.body(24).position.y > 23.5 - 0.1);
  }
}

TEST(relaxation_is_off_by_default_and_deterministic) {
  CHECK_EQ(WorldSettings{}.relaxIterations, 0);
  auto run = [](int relax) {
    World w = tower(12, relax);
    for (int i = 0; i < 300; ++i) w.step();
    return w.checksum();
  };
  CHECK(run(2) == run(2));
  CHECK(run(0) != run(2));
}

TEST(scene_parses_relax) {
  CHECK_EQ(parseScene("relax 5\n").world.settings.relaxIterations, 5);
  CHECK_EQ(parseScene("relax 0\n").world.settings.relaxIterations, 0);
  for (const char* bad : {"relax\n", "relax -1\n", "relax 101\n", "relax 1.5\n"}) {
    bool threw = false;
    try {
      parseScene(bad);
    } catch (const SceneError&) {
      threw = true;
    }
    CHECK(threw);
  }
}
