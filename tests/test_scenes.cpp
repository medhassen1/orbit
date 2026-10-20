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

namespace {

Scene run(const char* name, int steps) {
  Scene s = loadSceneFile(scene(name));
  for (int i = 0; i < steps; ++i) s.world.step();
  return s;
}

int bodyNamed(const World& w, const std::string& name) {
  for (const Body& b : w.bodies()) {
    if (b.name == name) return b.id;
  }
  return -1;
}

double worstJointError(const World& w) {
  double worst = 0.0;
  for (const Joint& j : w.joints()) worst = std::max(worst, j.positionError(w.bodies()));
  return worst;
}

// Period from upward zero crossings of the bob's x offset from its pivot.
double swingPeriod(const char* sceneName, const std::string& bob, double pivotX, int steps) {
  Scene s = loadSceneFile(scene(sceneName));
  const int id = bodyNamed(s.world, bob);
  std::vector<double> crossings;
  double prev = s.world.body(id).position.x - pivotX;
  for (int i = 1; i <= steps; ++i) {
    s.world.step();
    const double cur = s.world.body(id).position.x - pivotX;
    if (prev < 0.0 && cur >= 0.0) crossings.push_back((i - 1 + (-prev) / (cur - prev)) * s.world.settings.dt);
    prev = cur;
  }
  if (crossings.size() < 3) return 0.0;
  return (crossings.back() - crossings.front()) / static_cast<double>(crossings.size() - 1);
}

}  // namespace

TEST(scene_pendulums_swing_with_their_theoretical_periods) {
  const double ball = 2.0 * kPi * std::sqrt((4.0 + 0.5 * 0.25 * 0.25) / (9.81 * 2.0));  // L = 2, r = 0.25
  CHECK_NEAR(swingPeriod("pendulums", "ball_a", -2.5, 60 * 20), ball, ball * 0.04);
  CHECK_NEAR(swingPeriod("pendulums", "ball_b", 0.0, 60 * 20), ball, ball * 0.04);
  const double bar = 2.0 * kPi * std::sqrt((4.0 / 3.0 + 0.2 * 0.2 / 12.0) / 9.81);  // uniform bar pivoted at its end
  CHECK_NEAR(swingPeriod("pendulums", "rod_c", 2.5, 60 * 20), bar, bar * 0.04);
}

TEST(scene_pendulums_conserve_energy_closely) {
  Scene s = loadSceneFile(scene("pendulums"));
  const double e0 = s.world.totalEnergy();
  for (int i = 0; i < 60 * 15; ++i) s.world.step();
  CHECK(std::fabs(s.world.totalEnergy() - e0) / std::fabs(e0) < 0.01);
}

TEST(scene_rope_bridge_sags_and_holds_its_weight) {
  Scene s = loadSceneFile(scene("rope"));
  CHECK(worstJointError(s.world) < 1e-3);  // generated with no stretched joint
  const int weight = bodyNamed(s.world, "weight");
  const double start = s.world.body(weight).position.y;
  double worst = 0.0;
  for (int i = 0; i < 600; ++i) {
    s.world.step();
    worst = std::max(worst, worstJointError(s.world));
  }
  CHECK(worst < 0.04);
  CHECK(s.world.body(weight).position.y < start - 1.0);   // it landed and pushed the bridge down
  CHECK(s.world.body(weight).position.y > -3.0);          // but the bridge held it
}

TEST(scene_car_drives_up_the_ramp_and_stops_at_the_wall) {
  Scene s = run("car", 600);
  const int chassis = bodyNamed(s.world, "chassis");
  CHECK(s.world.body(chassis).position.x > 20.0);
  CHECK(s.world.body(chassis).position.y > 1.0);   // up on the ramp, not flipped under it
  CHECK(std::fabs(s.world.body(chassis).angle) < 0.5);
  CHECK(worstJointError(s.world) < 0.005);
}

TEST(scene_ragdoll_stays_in_one_piece) {
  Scene s = loadSceneFile(scene("ragdoll"));
  double worst = 0.0;
  for (int i = 0; i < 900; ++i) {
    s.world.step();
    worst = std::max(worst, worstJointError(s.world));
  }
  CHECK(worst < 0.01);
  const int head = bodyNamed(s.world, "head");
  const int torso = bodyNamed(s.world, "torso");
  CHECK(distance(s.world.body(head).position, s.world.body(torso).position) < 1.0);
  CHECK(s.world.kineticEnergy() < 0.5);  // it has come to rest
  // Elbow-like limits hold: no shin bends forward past its stop.
  const int leg = bodyNamed(s.world, "leg_l");
  const int shin = bodyNamed(s.world, "shin_l");
  const double knee = s.world.body(shin).angle - s.world.body(leg).angle;
  CHECK(knee < degToRad(5.0) + 0.1);
  CHECK(knee > degToRad(-100.0) - 0.1);
}

TEST(scene_gate_stops_gold_lets_silver_through_and_counts_it) {
  Scene s = run("gate", 360);
  for (const char* n : {"gold0", "gold1", "gold2"}) CHECK(s.world.body(bodyNamed(s.world, n)).position.y > 4.0);
  for (const char* n : {"silver0", "silver1", "silver2"}) CHECK(s.world.body(bodyNamed(s.world, n)).position.y < 0.8);
  const int counter = bodyNamed(s.world, "counter");
  int begins = 0, ends = 0;
  for (const SensorEvent& e : s.world.eventLog()) {
    CHECK(e.sensor == counter);
    CHECK(s.world.body(e.other).name.rfind("silver", 0) == 0);
    (e.kind == SensorEvent::Kind::Begin ? begins : ends)++;
  }
  CHECK(begins == 3 && ends == 3);
}

TEST(scene_pile_falls_asleep_completely) {
  Scene s = run("pile", 500);
  int dynamic = 0;
  for (const Body& b : s.world.bodies()) dynamic += b.isDynamic() ? 1 : 0;
  CHECK(dynamic == 17);
  CHECK(s.world.sleepingCount() == dynamic);
  CHECK(s.world.kineticEnergy() == 0.0);
}

TEST(scene_slider_cart_stops_at_its_limit_and_piston_finds_balance) {
  Scene s = run("slider", 900);
  CHECK_NEAR(s.world.body(bodyNamed(s.world, "cart")).position.x, 5.0, 0.05);
  // Spring k = m w^2 with f = 1.2 Hz; hangs 1.6 + g/w^2 below the anchor at y = 5.
  const double w = 2.0 * kPi * 1.2;
  const double expected = 5.0 - (1.6 + 9.81 / (w * w));
  CHECK_NEAR(s.world.body(bodyNamed(s.world, "piston")).position.y, expected, 0.03);
}

TEST(scene_joint_scenes_are_deterministic) {
  for (const char* name : {"ragdoll", "rope", "car"}) {
    CHECK(run(name, 200).world.checksum() == run(name, 200).world.checksum());
  }
}
