#include <algorithm>
#include <cmath>
#include <string>

#include "scene.h"
#include "test.h"

using namespace orbit;

namespace {

Scene load(const char* name) { return loadSceneFile(std::string(ORBIT_SCENES_DIR) + "/" + name); }

bool finite(const World& w) {
  for (const Body& b : w.bodies()) {
    if (!std::isfinite(b.position.x) || !std::isfinite(b.position.y) || !std::isfinite(b.angle)) return false;
  }
  return true;
}

int idOf(const World& w, const std::string& name) {
  for (const Body& b : w.bodies()) {
    if (b.name == name) return b.id;
  }
  return -1;
}

}  // namespace

TEST(the_tower_scene_stands) {
  Scene s = load("tower.txt");
  for (int i = 0; i < 600; ++i) s.world.step();
  const int top = static_cast<int>(s.world.bodies().size()) - 1;
  CHECK(std::fabs(s.world.body(top).position.x) < 0.01);
  CHECK(s.world.body(top).position.y > 11.5 - 0.15);
  for (const Body& b : s.world.bodies()) CHECK(std::fabs(b.angle) < 0.01);
}

TEST(the_tower_falls_over_when_nudged_hard_enough) {
  // The scene is stable, not frozen: a sideways blow to the top crate still topples it.
  Scene s = load("tower.txt");
  for (int i = 0; i < 120; ++i) s.world.step();
  const int top = static_cast<int>(s.world.bodies().size()) - 1;
  s.world.wake(top);
  s.world.body(top).velocity = {12, 0};
  for (int i = 0; i < 300; ++i) s.world.step();
  CHECK(s.world.body(top).position.x > 1.0);
}

TEST(the_wall_scene_stands_still) {
  Scene s = load("wall.txt");
  const std::vector<Body> start = s.world.bodies();
  for (int i = 0; i < 600; ++i) s.world.step();
  double worst = 0.0;
  for (std::size_t k = 0; k < start.size(); ++k) {
    if (!start[k].isDynamic()) continue;
    worst = std::max(worst, length(s.world.body(static_cast<int>(k)).position - start[k].position));
  }
  CHECK(worst < 0.02);
  CHECK(s.world.sleepingCount() > 60);
}

TEST(the_cannonball_breaks_the_wall_and_never_skips_past_it) {
  Scene s = load("wall_shot.txt");
  const int ball = idOf(s.world, "cannonball");
  CHECK(ball >= 0);
  CHECK(s.world.body(ball).bullet);
  bool hitSomething = false;
  for (int i = 0; i < 90; ++i) {
    s.world.step();
    CHECK(finite(s.world));
    hitSomething = hitSomething || s.world.stats().ccdHits > 0;
  }
  CHECK(hitSomething);
  // Some bricks were knocked well out of their courses.
  int displaced = 0;
  Scene fresh = load("wall_shot.txt");
  for (const Body& b : fresh.world.bodies()) {
    if (!b.isDynamic() || b.id == ball) continue;
    if (distance(b.position, s.world.body(b.id).position) > 0.5) ++displaced;
  }
  CHECK(displaced >= 5);
}

TEST(the_ball_box_scene_keeps_every_ball_inside) {
  Scene s = load("ballbox.txt");
  for (int i = 0; i < 600; ++i) s.world.step();
  CHECK(finite(s.world));
  int dynamic = 0;
  for (const Body& b : s.world.bodies()) {
    if (!b.isDynamic()) continue;
    ++dynamic;
    CHECK(b.position.y > 0.3);
    CHECK(std::fabs(b.position.x) < 10.1);
  }
  CHECK_EQ(dynamic, 190);
  CHECK(s.world.kineticEnergy() < 5.0);
}

TEST(the_bullets_scene_stops_both_shots) {
  Scene s = load("bullet.txt");
  const int fast = idOf(s.world, "fast");
  const int shot = idOf(s.world, "shot");
  const int plate = idOf(s.world, "plate");
  CHECK(fast >= 0 && shot >= 0 && plate >= 0);
  for (int i = 0; i < 120; ++i) s.world.step();
  CHECK(s.world.body(fast).position.x < 10.0);          // stopped by the static wall
  CHECK(s.world.body(shot).position.x < s.world.body(plate).position.x);  // did not pass through the plate
  CHECK(s.world.body(plate).velocity.x > 1.0);          // and shoved it
}

TEST(stress_scenes_are_deterministic) {
  for (const char* name : {"tower.txt", "wall.txt", "wall_shot.txt", "ballbox.txt", "bullet.txt", "cradle_tight.txt", "whip.txt"}) {
    auto run = [name] {
      Scene s = load(name);
      for (int i = 0; i < 200; ++i) s.world.step();
      return s.world.checksum();
    };
    CHECK(run() == run());
  }
}

TEST(the_whip_scene_keeps_its_joints_together_with_substeps) {
  auto worst = [](int substeps) {
    Scene s = load("whip.txt");
    s.world.settings.substeps = substeps;
    double err = 0.0;
    for (int i = 0; i < 300; ++i) {
      s.world.step();
      for (const Joint& j : s.world.joints()) err = std::max(err, j.positionError(s.world.bodies()));
    }
    return err;
  };
  CHECK(load("whip.txt").world.settings.substeps == 4);
  const double single = worst(1);
  const double fourth = worst(4);
  CHECK(fourth < 0.005);      // under 5 mm with the scene's own setting
  CHECK(single > 3.0 * fourth);  // and substeps are what make the difference
}

TEST(the_whip_scene_stays_finite_and_conserves_energy_roughly) {
  Scene s = load("whip.txt");
  const double e0 = s.world.totalEnergy();
  double highest = e0;
  for (int i = 0; i < 300; ++i) {
    s.world.step();
    CHECK(finite(s.world));
    highest = std::max(highest, s.world.totalEnergy());
  }
  CHECK(highest < e0 + 1.0);  // nothing is injecting energy
}
