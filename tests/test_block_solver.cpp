#include <algorithm>
#include <cmath>

#include "scene.h"
#include "test.h"
#include "world.h"

using namespace orbit;

namespace {

World stackOf(int n, bool block, int substeps = 1) {
  World w;
  w.settings.blockSolver = block;
  w.settings.substeps = substeps;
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

double worstTiltDegrees(const World& w) {
  double worst = 0.0;
  for (const Body& b : w.bodies()) worst = std::max(worst, std::fabs(b.angle) * 180.0 / kPi);
  return worst;
}

double worstDrift(const World& w) {
  double worst = 0.0;
  for (const Body& b : w.bodies()) {
    if (b.isDynamic()) worst = std::max(worst, std::fabs(b.position.x));
  }
  return worst;
}

}  // namespace

TEST(tall_stacks_stand_with_the_block_solver) {
  for (int n : {10, 20, 32, 40}) {
    World w = stackOf(n, true);
    for (int i = 0; i < 600; ++i) w.step();
    CHECK(worstTiltDegrees(w) < 0.5);
    CHECK(worstDrift(w) < 0.05);
    CHECK(w.body(n).position.y > n - 0.5 - 0.3);  // the top box has not sunk by more than 0.3 m
  }
}

TEST(a_perfectly_balanced_stack_does_not_creep_sideways) {
  World w = stackOf(24, true);
  for (int i = 0; i < 1200; ++i) w.step();
  CHECK(worstDrift(w) < 1e-6);
}

TEST(both_solvers_agree_on_a_single_landing) {
  auto land = [](bool block) {
    World w = stackOf(1, block);
    w.body(1).position = {0, 2.0};
    w.body(1).angle = 0.1;
    w.body(1).rot = Rot(0.1);
    for (int i = 0; i < 240; ++i) w.step();
    return w.body(1).position;
  };
  const Vec2 a = land(true), b = land(false);
  CHECK_NEAR(a.y, 0.5, 0.02);
  CHECK_NEAR(b.y, 0.5, 0.02);
  CHECK_NEAR(a.x, b.x, 0.3);
}

TEST(a_box_resting_on_a_ledge_does_not_pick_up_spin_or_energy) {
  World w;
  BodyDef ledge;
  ledge.isStatic = true;
  ledge.position = {0, -0.5};
  w.addBody(Shape::box(1, 1), ledge);
  BodyDef d;
  d.position = {0.2, 0.5};  // centre of mass over the ledge: stable
  d.restitution = 0.0;
  const int box = w.addBody(Shape::box(1, 1), d);
  for (int i = 0; i < 300; ++i) w.step();
  CHECK(std::fabs(w.body(box).angularVelocity) < 1e-3);
  CHECK(w.body(box).position.y > 0.45);
}

TEST(a_box_hanging_half_off_a_ledge_tips_over) {
  World w;
  BodyDef ledge;
  ledge.isStatic = true;
  ledge.position = {0, -0.5};
  w.addBody(Shape::box(1, 1), ledge);
  BodyDef d;
  d.position = {0.8, 0.5};  // centre of mass beyond the ledge edge: must fall
  d.restitution = 0.0;
  const int box = w.addBody(Shape::box(1, 1), d);
  for (int i = 0; i < 300; ++i) w.step();
  CHECK(w.body(box).position.y < 0.0);
}

TEST(the_block_solver_can_be_switched_off_and_is_deterministic) {
  auto run = [](bool block) {
    World w = stackOf(12, block);
    for (int i = 0; i < 300; ++i) w.step();
    return w.checksum();
  };
  CHECK(run(true) == run(true));
  CHECK(run(false) == run(false));
  CHECK(run(true) != run(false));
}

TEST(scene_parses_the_blocksolver_directive) {
  CHECK(!parseScene("blocksolver off\n").world.settings.blockSolver);
  CHECK(parseScene("blocksolver on\n").world.settings.blockSolver);
  CHECK(parseScene("circle radius=1\n").world.settings.blockSolver);
  bool threw = false;
  try {
    parseScene("blocksolver sometimes\n");
  } catch (const SceneError&) {
    threw = true;
  }
  CHECK(threw);
}

namespace {

double topSag(double ratio, int substeps, int relax = 0) {
  World w;
  w.settings.substeps = substeps;
  w.settings.relaxIterations = relax;
  w.settings.allowSleeping = false;
  BodyDef g;
  g.isStatic = true;
  g.position = {0, -0.5};
  g.restitution = 0.0;
  w.addBody(Shape::box(30, 1), g);
  for (int i = 0; i < 3; ++i) {
    BodyDef d;
    d.position = {0, 0.5 + i};
    d.restitution = 0.0;
    d.density = i == 2 ? ratio : 1.0;
    w.addBody(Shape::box(1, 1), d);
  }
  for (int s = 0; s < 600; ++s) w.step();
  return 2.5 - w.body(3).position.y;
}

}  // namespace

TEST(a_heavy_crate_on_light_ones_stays_put_up_to_fifty_to_one) {
  for (double ratio : {1.0, 5.0, 20.0, 50.0}) {
    const double sag = topSag(ratio, 1);
    CHECK(sag > -0.01);
    CHECK(sag < 0.02);
  }
}

TEST(substeps_and_relaxation_extend_the_mass_ratio_a_stack_can_take) {
  // Measured: at one step with no relaxation a 100:1 stack throws its top crate 2.3 m into the air.
  CHECK(std::fabs(topSag(100.0, 4)) < 0.02);
  CHECK(std::fabs(topSag(100.0, 1, 8)) < 0.02);
}

namespace {

double sagAtScale(double ratio, double scale) {
  World w;
  w.settings.warmStartScale = scale;
  w.settings.allowSleeping = false;
  BodyDef g;
  g.isStatic = true;
  g.position = {0, -0.5};
  g.restitution = 0.0;
  w.addBody(Shape::box(30, 1), g);
  for (int i = 0; i < 3; ++i) {
    BodyDef d;
    d.position = {0, 0.5 + i};
    d.restitution = 0.0;
    d.density = i == 2 ? ratio : 1.0;
    w.addBody(Shape::box(1, 1), d);
  }
  for (int s = 0; s < 600; ++s) w.step();
  return 2.5 - w.body(3).position.y;
}

}  // namespace

TEST(replaying_less_of_the_last_impulse_tames_a_hundred_to_one_stack) {
  CHECK_EQ(WorldSettings{}.warmStartScale, 1.0);
  CHECK(sagAtScale(100.0, 1.0) < -1.0);   // thrown upwards at the default
  CHECK(sagAtScale(100.0, 0.9) > -0.01);  // calm at 0.9
  CHECK(sagAtScale(100.0, 0.9) < 0.1);
  CHECK(sagAtScale(500.0, 0.7) > -0.01);
}

TEST(a_warm_start_scale_of_zero_is_the_same_as_no_warm_starting) {
  auto run = [](bool off, double scale) {
    World w = stackOf(10, true);
    w.settings.warmStarting = !off;
    w.settings.warmStartScale = scale;
    for (int i = 0; i < 200; ++i) w.step();
    return w.checksum();
  };
  CHECK(run(true, 1.0) == run(false, 0.0));
  CHECK(run(false, 1.0) != run(false, 0.5));
}

TEST(scene_parses_warmscale) {
  CHECK_NEAR(parseScene("warmscale 0.8\n").world.settings.warmStartScale, 0.8, 1e-12);
  for (const char* bad : {"warmscale 1.5\n", "warmscale -0.1\n", "warmscale\n", "warmscale x\n"}) {
    bool threw = false;
    try {
      parseScene(bad);
    } catch (const SceneError&) {
      threw = true;
    }
    CHECK(threw);
  }
}
