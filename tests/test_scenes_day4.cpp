// The day 4 scenes: rounded shapes, soft bodies, kinematic platforms, compounds, walkers and rays.
#include <algorithm>
#include <cmath>

#include "scene.h"
#include "softbody.h"
#include "test.h"

using namespace orbit;

namespace {

std::string scene(const char* name) { return std::string(ORBIT_SCENES_DIR) + "/" + name + ".txt"; }

Scene run(const char* name, int steps) {
  Scene s = loadSceneFile(scene(name));
  for (int i = 0; i < steps; ++i) s.world.step();
  return s;
}

// Returns a pointer rather than a reference so the compiler need not guess that the result
// outlives the temporary name string.
const Body* named(const World& w, const std::string& name) {
  for (const Body& b : w.bodies()) {
    if (b.name == name) return &b;
  }
  throw std::runtime_error("no body named " + name);
}

bool allAsleep(const World& w) {
  for (const Body& b : w.bodies()) {
    if (b.isDynamic() && b.awake) return false;
  }
  return true;
}

}  // namespace

TEST(scene_capsules_pile_up_inside_the_bin_and_sleep) {
  Scene s = run("capsules", 800);
  CHECK(allAsleep(s.world));
  for (const Body& b : s.world.bodies()) {
    if (!b.isDynamic()) continue;
    CHECK(std::fabs(b.position.x) < 4.5);
    CHECK(b.position.y > 0.1 && b.position.y < 3.0);
  }
}

TEST(scene_jelly_blobs_keep_their_area_and_support_the_weight) {
  Scene s = run("jelly", 900);
  World& w = s.world;
  CHECK(w.pressureBodies().size() == 2);
  for (int i = 0; i < 2; ++i) {
    const double ratio = w.pressureArea(i) / w.pressureBodies()[static_cast<std::size_t>(i)].restArea;
    CHECK(ratio > 0.8 && ratio < 1.1);
  }
  const Body& weight = *named(w, "weight");
  CHECK(weight.position.y > 0.5);       // held up by the blob, not lying on the floor
  CHECK(w.kineticEnergy() < 0.5);
  for (const Body& b : w.bodies()) CHECK(std::isfinite(b.position.x) && std::isfinite(b.position.y));
}

TEST(scene_curtain_hangs_and_the_balls_stay_in_the_room) {
  Scene s = run("curtain", 600);
  const World& w = s.world;
  for (const char* n : {"ball1", "ball2"}) {
    const Body& b = *named(w, n);
    CHECK(std::fabs(b.position.x) < 5.3);
    CHECK(b.position.y > 0.2);
  }
  // Pinned top row still where it was drawn; the bottom row hangs below it.
  CHECK(!named(w, "drape0")->isDynamic());
  CHECK_NEAR(named(w, "drape0")->position.y, 6.5, 1e-9);
  CHECK(named(w, "drape167")->position.y < 3.5);
  double worst = 0.0;
  for (int r = 0; r + 1 < 14; ++r) {
    for (int c = 0; c < 12; ++c) {
      const Body& a = *named(w, "drape" + std::to_string(r * 12 + c));
      const Body& b = *named(w, "drape" + std::to_string((r + 1) * 12 + c));
      worst = std::max(worst, distance(a.position, b.position) / (4.0 / 13.0));
    }
  }
  CHECK(worst < 1.6);
}

TEST(scene_hammock_catches_everything_that_falls_on_it) {
  Scene s = run("hammock", 900);
  const World& w = s.world;
  CHECK(allAsleep(w));
  for (const char* n : {"crate", "ball", "ball2"}) CHECK(named(w, n)->position.y > 1.0);  // well above the floor
  CHECK(named(w, "sheet10")->position.y < 4.9);  // the middle sagged
}

TEST(scene_elevator_platforms_carry_their_cargo) {
  Scene s = loadSceneFile(scene("elevator"));
  World& w = s.world;
  double worstFerry = 0.0, worstLift = 0.0;
  for (int i = 0; i < 1200; ++i) {
    w.step();
    if (i < 120) continue;  // let the cargo settle first
    const Body& ferry = *named(w, "ferry");
    for (int k = 0; k < 3; ++k) {
      const Body& c = *named(w, "ferry_cargo" + std::to_string(k));
      worstFerry = std::max(worstFerry, std::fabs(c.position.x - ferry.position.x - (-0.8 + 0.8 * k)));
      CHECK(std::fabs(c.position.y - (ferry.position.y + 0.45)) < 0.05);
    }
    worstLift = std::max(worstLift, std::fabs(named(w, "lift_cargo")->position.x - named(w, "lift")->position.x));
    CHECK(std::fabs(named(w, "lift_cargo")->position.y - (named(w, "lift")->position.y + 0.45)) < 0.1);
  }
  CHECK(worstFerry < 0.2);   // rides along without sliding
  CHECK(worstLift < 0.05);
  // The platforms follow their sine paths exactly.
  const double t = 20.0;
  // phase=90 starts the body at rest at the end of its swing: position = start + A (cos(wt) - 1).
  CHECK_NEAR(named(w, "ferry")->position.x, -5.0 - 2.5 * (std::cos(2.0 * kPi * t / 6.0) - 1.0), 1e-6);
  CHECK_NEAR(named(w, "lift")->position.y, 5.0 + 2.0 * (std::cos(2.0 * kPi * t / 5.0) - 1.0), 1e-6);
  CHECK_NEAR(named(w, "paddle")->angle, 0.35 * t, 1e-6);
}

TEST(scene_compound_shapes_come_to_rest_inside_the_bin) {
  Scene s = run("compound", 900);
  const World& w = s.world;
  CHECK(allAsleep(w));
  for (const char* n : {"tee", "ell", "bell"}) {
    const Body& b = *named(w, n);
    CHECK(b.isCompound());
    CHECK(std::fabs(b.position.x) < 4.5 && b.position.y > 0.3 && b.position.y < 3.0);
  }
  // The dumbbell ends up lying flat, both bells on the floor.
  CHECK_NEAR(named(w, "bell")->position.y, 0.4, 0.03);
}

TEST(scene_character_steps_over_the_ledge_and_stops_at_the_block) {
  Scene s = loadSceneFile(scene("character"));
  World& w = s.world;
  bool climbedLedge = false;
  for (int i = 0; i < 480; ++i) {
    w.step();
    const Body& hero = *named(w, "hero");
    if (hero.position.x > 5.2 && hero.position.x < 6.0 && hero.position.y > 0.8) climbedLedge = true;  // on top of the ledge
  }
  const Body& hero = *named(w, "hero");
  CHECK(climbedLedge);
  CHECK_NEAR(hero.position.x, 10.2, 0.05);  // stopped against the 0.8 m block (face at x = 10.5)
  CHECK_NEAR(hero.angle, kPi / 2, 1e-9);
  CHECK(!hero.allowSleep);
}

TEST(scene_character_passenger_rides_the_barge) {
  Scene s = loadSceneFile(scene("character"));
  World& w = s.world;
  for (int i = 0; i < 900; ++i) w.step();
  const Body& barge = *named(w, "barge");
  const Body& passenger = *named(w, "passenger");
  CHECK(std::fabs(passenger.position.x - barge.position.x) < 1.5);
  CHECK_NEAR(passenger.position.y, 0.35 + 0.7, 0.05);
}

TEST(scene_laser_rays_are_loaded_and_find_what_they_should) {
  Scene s = loadSceneFile(scene("laser"));
  CHECK(s.rays.size() == 3);
  World& w = s.world;
  RayHit h;
  // The low scan runs along the line y = 0.35 and meets roller1 (centre -6.5, radius 0.35) first.
  CHECK(w.rayCastClosest(s.rays[1].first, s.rays[1].second, h));
  CHECK(named(w, "roller1")->id == h.body);
  CHECK_NEAR(h.point.x, -6.5 - 0.35, 1e-9);
  // The vertical ray lands on the bar.
  CHECK(w.rayCastClosest(s.rays[2].first, s.rays[2].second, h));
  CHECK(named(w, "bar")->id == h.body);
  CHECK_NEAR(h.point.y, 1.4, 1e-9);
}

TEST(day4_scenes_are_deterministic) {
  for (const char* name : {"capsules", "jelly", "curtain", "hammock", "elevator", "compound", "character", "laser"}) {
    Scene a = run(name, 300);
    Scene b = run(name, 300);
    CHECK(a.world.checksum() == b.world.checksum());
  }
}

TEST(scene_ray_directive_errors) {
  for (const char* bad : {"ray 1 2 3\n", "ray 0 0 0 0\n", "ray a b c d\n"}) {
    bool threw = false;
    try {
      parseScene(bad);
    } catch (const SceneError&) {
      threw = true;
    }
    CHECK(threw);
  }
}
