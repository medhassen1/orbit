#include <algorithm>
#include <cmath>

#include "test.h"
#include "world.h"

using namespace orbit;

namespace {

// Drops a ball and returns the height it reaches after its first bounce divided by the drop height.
double reboundRatio(double dropHeight, double restitution, double dt = 1.0 / 60.0, int substeps = 1) {
  World w;
  w.settings.dt = dt;
  w.settings.substeps = substeps;
  BodyDef g;
  g.isStatic = true;
  g.position = {0, -0.5};
  g.restitution = restitution;
  g.friction = 0.0;
  w.addBody(Shape::box(60, 1), g);
  BodyDef d;
  d.position = {0, 0.5 + dropHeight};
  d.restitution = restitution;
  d.friction = 0.0;
  const int ball = w.addBody(Shape::circle(0.5), d);
  bool bounced = false;
  double peak = 0.0, prev = 0.0;
  for (int s = 0; s < 20000; ++s) {
    w.step();
    const double vy = w.body(ball).velocity.y;
    if (!bounced && prev < -1.0 && vy > 0.0) bounced = true;
    if (bounced) {
      peak = std::max(peak, w.body(ball).position.y - 0.5);
      if (vy < 0.0 && peak > 0.0) break;
    }
    prev = vy;
  }
  return bounced ? peak / dropHeight : 0.0;
}

}  // namespace

TEST(an_elastic_ball_returns_to_its_drop_height) {
  for (double h : {1.0, 4.0, 10.0, 30.0}) {
    const double ratio = reboundRatio(h, 1.0);
    CHECK(ratio > 0.99);
    CHECK(ratio < 1.01);
  }
}

TEST(an_elastic_ball_does_not_gain_energy_at_high_speed) {
  const double ratio = reboundRatio(100.0, 1.0);  // 44 m/s, moves further than its radius each step
  CHECK(ratio < 1.01);
  CHECK(ratio > 0.97);
}

TEST(rebound_height_scales_with_restitution_squared) {
  for (double e : {0.25, 0.5, 0.8}) {
    const double ratio = reboundRatio(5.0, e);
    CHECK_NEAR(ratio, e * e, 0.04);
  }
}

TEST(a_ball_with_no_restitution_does_not_bounce) {
  CHECK_EQ(reboundRatio(5.0, 0.0), 0.0);
}

TEST(smaller_steps_do_not_change_the_rebound) {
  const double coarse = reboundRatio(3.0, 1.0, 1.0 / 30.0);
  const double fine = reboundRatio(3.0, 1.0, 1.0 / 120.0);
  const double sub = reboundRatio(3.0, 1.0, 1.0 / 60.0, 4);
  for (double r : {coarse, fine, sub}) {
    CHECK(r > 0.98);
    CHECK(r < 1.02);
  }
}

TEST(a_ball_dropped_onto_a_slope_keeps_its_energy_budget) {
  // A bounce off a tilted plane must never add energy, whatever the angle.
  for (double deg : {5.0, 20.0, 45.0}) {
    World w;
    BodyDef g;
    g.isStatic = true;
    g.angle = deg * kPi / 180.0;
    g.restitution = 1.0;
    g.friction = 0.0;
    w.addBody(Shape::box(80, 1), g);
    BodyDef d;
    d.position = {0, 8};
    d.restitution = 1.0;
    d.friction = 0.0;
    w.addBody(Shape::circle(0.5), d);
    const double e0 = w.totalEnergy();
    double worst = e0;
    for (int i = 0; i < 400; ++i) {
      w.step();
      worst = std::max(worst, w.totalEnergy());
    }
    CHECK(worst < e0 + 0.02 * std::fabs(e0) + 1.0);
  }
}
