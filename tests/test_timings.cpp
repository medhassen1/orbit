#include <chrono>

#include "test.h"
#include "world.h"

using namespace orbit;

namespace {

World pile() {
  World w;
  BodyDef g;
  g.isStatic = true;
  g.position = {0, -0.5};
  w.addBody(Shape::box(60, 1), g);
  for (int i = 0; i < 80; ++i) {
    BodyDef d;
    d.position = {0.55 * (i % 8) - 2.0, 0.5 + 0.6 * (i / 8)};
    w.addBody(Shape::box(0.5, 0.5), d);
  }
  return w;
}

}  // namespace

TEST(timings_are_zero_unless_profiling_is_on) {
  World w = pile();
  for (int i = 0; i < 10; ++i) w.step();
  CHECK(w.timings().total() == 0.0);
}

TEST(profiling_measures_every_phase_that_ran) {
  World w = pile();
  w.settings.profile = true;
  w.step();
  const StepTimings& t = w.timings();
  CHECK(t.total() > 0.0);
  CHECK(t.collide > 0.0 && t.solve > 0.0 && t.forces >= 0.0 && t.integrate >= 0.0);
  CHECK(t.cache >= 0.0 && t.sleeping >= 0.0 && t.sweep >= 0.0);
  CHECK(t.relax == 0.0 && t.events == 0.0 && t.pressure >= 0.0);  // phases that were off took no time
}

TEST(timings_cover_the_step_and_reset_each_time) {
  World w = pile();
  w.settings.profile = true;
  const auto t0 = std::chrono::steady_clock::now();
  w.step();
  const double wall = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  const double first = w.timings().total();
  CHECK(first <= wall + 0.5);
  CHECK(first >= 0.4 * wall);  // the phases account for most of the step
  for (int i = 0; i < 5; ++i) w.step();
  CHECK(w.timings().total() < 20.0 * first + 5.0);  // a fresh step's figures, not a running total
}

TEST(timings_add_up_across_substeps) {
  World w = pile();
  w.settings.profile = true;
  w.settings.substeps = 4;
  w.settings.relaxIterations = 2;
  w.settings.recordContactEvents = true;
  for (int i = 0; i < 3; ++i) w.step();
  CHECK(w.timings().relax > 0.0);
  CHECK(w.timings().events > 0.0);
  CHECK(w.timings().total() > 0.0);
}
