// Randomised worlds run through many combinations of solver settings. Nothing may
// become non-finite, leave the arena, or gain more energy than the bodies were dropped with.
#include <algorithm>
#include <cmath>
#include <cstdint>

#include "test.h"
#include "world.h"

using namespace orbit;

namespace {

struct Rng {
  std::uint64_t s;
  explicit Rng(std::uint64_t seed) : s(seed * 0x9E3779B97F4A7C15ULL + 1) {}
  double next() {
    s ^= s << 13;
    s ^= s >> 7;
    s ^= s << 17;
    return static_cast<double>(s >> 11) / static_cast<double>(1ULL << 53);
  }
  double range(double lo, double hi) { return lo + (hi - lo) * next(); }
};

World arena(Rng& rng, int bodies, double maxSpeed) {
  World w;
  BodyDef wall;
  wall.isStatic = true;
  wall.restitution = rng.range(0.0, 0.8);
  wall.friction = 0.5;
  wall.position = {0, -0.5};
  w.addBody(Shape::box(24, 1), wall);
  wall.position = {-12.5, 8};
  w.addBody(Shape::box(1, 20), wall);
  wall.position = {12.5, 8};
  w.addBody(Shape::box(1, 20), wall);
  wall.position = {0, 18.5};
  w.addBody(Shape::box(26, 1), wall);  // a lid: the arena is a closed box 24 m wide and 18 m tall
  for (int i = 0; i < bodies; ++i) {
    BodyDef d;
    d.position = {rng.range(-10, 10), rng.range(1, 14)};
    d.angle = rng.range(0, 6.28);
    d.velocity = {rng.range(-maxSpeed, maxSpeed), rng.range(-maxSpeed, maxSpeed)};
    d.angularVelocity = rng.range(-5, 5);
    d.density = rng.range(0.5, 5.0);
    d.restitution = rng.range(0.0, 0.9);
    d.friction = rng.range(0.0, 1.0);
    const double pick = rng.next();
    if (pick < 0.4) {
      w.addBody(Shape::circle(rng.range(0.2, 0.7)), d);
    } else if (pick < 0.8) {
      w.addBody(Shape::box(rng.range(0.3, 1.4), rng.range(0.3, 1.4)), d);
    } else {
      w.addBody(Shape::polygon({{0, 0}, {rng.range(0.6, 1.2), 0}, {rng.range(0.1, 0.8), rng.range(0.5, 1.2)}}), d);
    }
  }
  return w;
}

bool sane(const World& w) {
  for (const Body& b : w.bodies()) {
    if (!std::isfinite(b.position.x) || !std::isfinite(b.position.y) || !std::isfinite(b.velocity.x) ||
        !std::isfinite(b.velocity.y) || !std::isfinite(b.angle) || !std::isfinite(b.angularVelocity)) {
      return false;
    }
    if (b.isDynamic() && (std::fabs(b.position.x) > 12.0 || b.position.y < 0.0 || b.position.y > 18.0)) return false;
  }
  return true;
}

}  // namespace

TEST(random_arenas_stay_finite_and_inside_under_every_solver_setting) {
  int configs = 0;
  for (std::uint64_t seed = 1; seed <= 6; ++seed) {
    for (int mask = 0; mask < 16; ++mask) {
      Rng rng(seed);
      World w = arena(rng, 24, 6.0);
      w.settings.blockSolver = (mask & 1) != 0;
      w.settings.sequentialImpacts = (mask & 2) != 0;
      w.settings.substeps = (mask & 4) != 0 ? 3 : 1;
      w.settings.relaxIterations = (mask & 8) != 0 ? 3 : 0;
      if (seed % 3 == 0) w.settings.contactHertz = 30.0;
      const double budget = w.totalEnergy() + 24 * 60.0;  // generous: kinetic energy of the throw is already inside totalEnergy
      for (int step = 0; step < 240; ++step) {
        w.step();
        if (!sane(w)) {
          CHECK(false);
          break;
        }
      }
      CHECK(w.totalEnergy() < budget);
      ++configs;
    }
  }
  CHECK_EQ(configs, 96);
}

TEST(random_fast_shots_never_escape_the_arena) {
  for (std::uint64_t seed = 1; seed <= 10; ++seed) {
    Rng rng(100 + seed);
    World w = arena(rng, 12, 150.0);  // up to 150 m/s: several body lengths per step
    for (Body& b : w.bodies()) {
      if (b.isDynamic() && rng.next() < 0.5) b.bullet = true;
    }
    for (int step = 0; step < 180; ++step) {
      w.step();
      if (!sane(w)) {
        CHECK(false);
        break;
      }
    }
  }
}

TEST(random_arenas_are_deterministic_across_runs) {
  auto run = [](std::uint64_t seed) {
    Rng rng(seed);
    World w = arena(rng, 20, 8.0);
    w.settings.sequentialImpacts = true;
    w.settings.substeps = 2;
    w.settings.relaxIterations = 2;
    for (int step = 0; step < 200; ++step) w.step();
    return w.checksum();
  };
  for (std::uint64_t seed : {7, 8, 9}) CHECK(run(seed) == run(seed));
  CHECK(run(7) != run(8));
}
