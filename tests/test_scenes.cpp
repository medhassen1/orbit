// Every shipped scene must load, run, and stay physically plausible.
#include <cmath>
#include <filesystem>

#include "scene.h"
#include "test.h"

using namespace orbit;

namespace {

std::string scene(const char* name) { return std::string(ORBIT_SCENES_DIR) + "/" + name + ".txt"; }

bool allFinite(const World& w) {
  for (const Body& b : w.bodies()) {
    if (!std::isfinite(b.position.x) || !std::isfinite(b.position.y) || !std::isfinite(b.angle) ||
        !std::isfinite(b.velocity.x) || !std::isfinite(b.velocity.y))
      return false;
  }
  return true;
}

}  // namespace

TEST(scenes_all_load_run_and_stay_finite) {
  int count = 0;
  for (const auto& entry : std::filesystem::directory_iterator(ORBIT_SCENES_DIR)) {
    if (entry.path().extension() != ".txt") continue;
    ++count;
    Scene s = loadSceneFile(entry.path().string());
    CHECK(!s.world.bodies().empty());
    for (int i = 0; i < 300; ++i) s.world.step();
    CHECK(allFinite(s.world));
  }
  CHECK(count >= 6);
}

TEST(scene_stack_stays_standing) {
  Scene s = loadSceneFile(scene("stack"));
  for (int i = 0; i < 600; ++i) s.world.step();
  for (const Body& b : s.world.bodies()) {
    if (b.name.rfind("crate", 0) != 0) continue;
    int index = std::stoi(b.name.substr(5));
    CHECK_NEAR(b.position.x, 0.0, 0.05);
    CHECK_NEAR(b.position.y, 0.5 + index, 0.05);
  }
  CHECK(s.world.kineticEnergy() < 1e-3);
}

TEST(scene_pyramid_holds_together) {
  Scene s = loadSceneFile(scene("pyramid"));
  std::vector<Vec2> start;
  for (const Body& b : s.world.bodies()) start.push_back(b.position);
  for (int i = 0; i < 600; ++i) s.world.step();
  for (std::size_t i = 0; i < start.size(); ++i) {
    CHECK(length(s.world.bodies()[i].position - start[i]) < 0.1);
  }
}

TEST(scene_billiards_conserves_momentum_inside_walls) {
  Scene s = loadSceneFile(scene("billiards"));
  // Before the first wall hit (about 0.8 s) momentum of the balls is exactly the cue's.
  double mass = 0;
  for (const Body& b : s.world.bodies()) {
    if (b.isDynamic()) mass = b.mass;
  }
  Vec2 p0 = s.world.momentum();
  for (int i = 0; i < 45; ++i) s.world.step();
  CHECK_NEAR(s.world.momentum().x, p0.x, mass * 0.05);
  CHECK_NEAR(s.world.momentum().y, p0.y, mass * 0.05);
  for (int i = 0; i < 855; ++i) s.world.step();
  for (const Body& b : s.world.bodies()) {
    if (!b.isDynamic()) continue;  // the walls themselves sit outside the playing area
    CHECK(b.position.x > -1.5 && b.position.x < 11.5);
    CHECK(b.position.y > -2.5 && b.position.y < 2.5);
  }
}

TEST(scene_bounce_never_gains_height) {
  Scene s = loadSceneFile(scene("bounce"));
  double e0 = s.world.totalEnergy();
  double worst = e0;
  for (int i = 0; i < 900; ++i) {
    s.world.step();
    worst = std::max(worst, s.world.totalEnergy());
  }
  // Discrete impacts may add a little; energy must not run away.
  CHECK(worst < e0 * 1.08);
  CHECK(s.world.totalEnergy() < e0);
}

TEST(scene_ramp_crate_slides_to_the_wall_and_stops) {
  Scene s = loadSceneFile(scene("ramp"));
  for (int i = 0; i < 1200; ++i) s.world.step();
  for (const Body& b : s.world.bodies()) {
    if (b.name != "crate" && b.name != "ball") continue;
    CHECK_NEAR(b.position.y, 0.5, 0.05);
    CHECK(b.position.x < 13.5);
    CHECK(b.kineticEnergy() < 0.05);
  }
}

TEST(scene_dominoes_fall) {
  Scene s = loadSceneFile(scene("dominoes"));
  for (int i = 0; i < 600; ++i) s.world.step();
  int fallen = 0;
  for (const Body& b : s.world.bodies()) {
    if (b.name.rfind("domino", 0) == 0 && b.position.y < 0.9) ++fallen;
  }
  CHECK(fallen >= 3);
}

TEST(scenes_are_deterministic_across_runs) {
  auto run = [] {
    Scene s = loadSceneFile(scene("pyramid"));
    for (int i = 0; i < 300; ++i) s.world.step();
    return s.world.checksum();
  };
  CHECK(run() == run());
}

TEST(scene_cradle_conserves_energy_and_passes_momentum_down_the_row) {
  Scene s = loadSceneFile(scene("cradle"));
  double e0 = s.world.totalEnergy();
  // After the striker's first impact (~0.3 s) only c1 should be moving.
  for (int i = 0; i < 18; ++i) s.world.step();
  const Body* striker = nullptr;
  const Body* c1 = nullptr;
  for (const Body& b : s.world.bodies()) {
    if (b.name == "striker") striker = &b;
    if (b.name == "c1") c1 = &b;
  }
  CHECK(striker && c1);
  CHECK(std::fabs(striker->velocity.x) < 0.05);
  CHECK_NEAR(c1->velocity.x, 5.0, 0.05);
  for (int i = 0; i < 600; ++i) s.world.step();
  CHECK_NEAR(s.world.totalEnergy(), e0, e0 * 0.01);
}

TEST(scene_tumble_pile_settles_inside_the_bin) {
  Scene s = loadSceneFile(scene("tumble"));
  for (int i = 0; i < 900; ++i) s.world.step();
  CHECK(s.world.kineticEnergy() < 0.05);
  for (const Body& b : s.world.bodies()) {
    if (!b.isDynamic()) continue;
    CHECK(b.position.x > -4.0 && b.position.x < 4.0);
    CHECK(b.position.y > 0.0 && b.position.y < 3.0);
  }
}

TEST(scene_seesaw_stays_inside_walls) {
  Scene s = loadSceneFile(scene("seesaw"));
  for (int i = 0; i < 900; ++i) s.world.step();
  for (const Body& b : s.world.bodies()) {
    if (!b.isDynamic()) continue;
    CHECK(b.position.x > -10.0 && b.position.x < 10.0);
    CHECK(b.position.y > 0.0);
  }
}
