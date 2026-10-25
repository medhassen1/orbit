#include "scene.h"
#include "test.h"

using namespace orbit;

TEST(scene_parses_world_directives) {
  Scene s = parseScene(
      "# a comment\n"
      "title My Scene\n"
      "gravity 0 -5\n"
      "timestep 0.01\n"
      "iterations 12\n"
      "warmstart off\n"
      "view -5 -1 5 9\n");
  CHECK(s.world.settings.gravity == Vec2(0, -5));
  CHECK_NEAR(s.world.settings.dt, 0.01, 1e-12);
  CHECK_EQ(s.world.settings.iterations, 12);
  CHECK(!s.world.settings.warmStarting);
  CHECK(s.hasView);
  CHECK(s.view.hi == Vec2(5, 9));
  CHECK(s.title == "My Scene");
}

TEST(scene_parses_bodies_with_options) {
  Scene s = parseScene(
      "circle pos=1,2 radius=0.5 vel=3,-1 omega=2 density=2 friction=0.3 restitution=0.9 name=ball\n"
      "box pos=0,0 size=10,1 static angle=90 name=wall\n"
      "polygon points=0,0;2,0;0,2 pos=5,5\n");
  const auto& b = s.world.bodies();
  CHECK_EQ(static_cast<int>(b.size()), 3);
  CHECK(b[0].name == "ball");
  CHECK(b[0].shape.type() == ShapeType::Circle);
  CHECK(b[0].velocity == Vec2(3, -1));
  CHECK_NEAR(b[0].angularVelocity, 2.0, 1e-12);
  CHECK_NEAR(b[0].friction, 0.3, 1e-12);
  CHECK_NEAR(b[0].restitution, 0.9, 1e-12);
  CHECK_NEAR(b[0].mass, 2.0 * kPi * 0.25, 1e-9);
  CHECK(b[1].isStatic);
  CHECK_NEAR(b[1].angle, kPi / 2, 1e-12);  // degrees in the file, radians in the engine
  CHECK(b[2].shape.vertexCount() == 3);
  CHECK_EQ(b[2].id, 2);
}

TEST(scene_repeat_expands_bodies) {
  Scene s = parseScene("box pos=0,0.5 size=1,1 repeat=4,0,1 name=crate\n");
  const auto& b = s.world.bodies();
  CHECK_EQ(static_cast<int>(b.size()), 4);
  CHECK_NEAR(b[3].position.y, 3.5, 1e-12);
  CHECK(b[0].name == "crate0");
  CHECK(b[3].name == "crate3");
}

TEST(scene_defaults_apply) {
  Scene s = parseScene("circle radius=1\n");
  CHECK(!s.hasView);
  CHECK(s.world.settings.gravity == Vec2(0, -9.81));
  CHECK_NEAR(s.world.settings.dt, 1.0 / 60.0, 1e-12);
  CHECK(s.world.settings.warmStarting);
  CHECK_NEAR(s.world.bodies()[0].density, 1.0, 1e-12);
}

TEST(scene_reports_errors_with_line_numbers) {
  struct Bad {
    const char* text;
    const char* needle;
    int line;
  };
  const Bad cases[] = {
      {"gravity 0\n", "usage: gravity", 1},
      {"\n\nfoo 1 2\n", "unknown directive 'foo'", 3},
      {"circle pos=1,2\n", "circle needs radius", 1},
      {"circle radius=abc\n", "invalid number", 1},
      {"circle radius=-1\n", "radius", 1},
      {"box size=1\n", "expected x,y", 1},
      {"box size=0,1\n", "positive", 1},
      {"polygon points=0,0;1,1\n", "three", 1},
      {"circle radius=1 colour=red\n", "unknown option 'colour'", 1},
      {"circle radius=1 repeat=3,1\n", "repeat expects", 1},
      {"timestep 0\n", "timestep must be", 1},
      {"timestep 1\n", "timestep must be", 1},
      {"iterations 0\n", "at least 1", 1},
      {"warmstart maybe\n", "on or off", 1},
      {"view 1 1 0 0\n", "x1 > x0", 1},
      {"circle radius=1 density=-1\n", "negative", 1},
      {"circle radius=1 pos=nan,0\n", "invalid number", 1},
      {"# ok\ncircle radius=1\nbox\n", "box needs size", 3},
  };
  for (const Bad& c : cases) {
    bool threw = false;
    try {
      parseScene(c.text);
    } catch (const SceneError& e) {
      threw = true;
      std::string msg = e.what();
      CHECK(msg.find(c.needle) != std::string::npos);
      CHECK_EQ(e.line(), c.line);
      CHECK(msg.rfind("line " + std::to_string(c.line), 0) == 0);
    }
    CHECK(threw);
  }
}

TEST(scene_ignores_comments_and_blank_lines) {
  Scene s = parseScene("\n   \n# only\ncircle radius=1 # trailing\n");
  CHECK_EQ(static_cast<int>(s.world.bodies().size()), 1);
}

TEST(scene_missing_file_throws) {
  CHECK_THROWS(loadSceneFile("/definitely/not/here.txt"));
}

TEST(scene_parses_damping) {
  Scene s = parseScene("circle radius=1 damping=0.5 spin_damping=0.25\n");
  CHECK_NEAR(s.world.bodies()[0].linearDamping, 0.5, 1e-12);
  CHECK_NEAR(s.world.bodies()[0].angularDamping, 0.25, 1e-12);
  CHECK_THROWS(parseScene("circle radius=1 damping=-1\n"));
}

TEST(scene_parses_bullets_and_the_continuous_switch) {
  Scene s = parseScene(
      "continuous off\n"
      "circle pos=0,0 radius=0.1 vel=500,0 bullet name=shot\n"
      "circle pos=3,0 radius=0.1\n");
  CHECK(!s.world.settings.continuous);
  CHECK(s.world.body(0).bullet);
  CHECK(!s.world.body(1).bullet);
  CHECK(parseScene("circle radius=1\n").world.settings.continuous);
}

TEST(scene_rejects_bad_bullets_and_continuous_values) {
  bool threw = false;
  try {
    parseScene("box size=1,1 static bullet\n");
  } catch (const SceneError& e) {
    threw = true;
    CHECK_EQ(e.line(), 1);
  }
  CHECK(threw);
  threw = false;
  try {
    parseScene("continuous maybe\n");
  } catch (const SceneError&) {
    threw = true;
  }
  CHECK(threw);
}

TEST(scene_parses_the_solver_tolerance) {
  CHECK_NEAR(parseScene("tolerance 0.001\n").world.settings.solverTolerance, 0.001, 1e-12);
  CHECK_EQ(parseScene("circle radius=1\n").world.settings.solverTolerance, 0.0);
  bool threw = false;
  try {
    parseScene("tolerance -1\n");
  } catch (const SceneError&) {
    threw = true;
  }
  CHECK(threw);
}

TEST(scene_parses_the_contact_tuning_directives) {
  Scene s = parseScene("baumgarte 0.1\nslop 0.01\npushlimit 2\n");
  CHECK_NEAR(s.world.settings.baumgarte, 0.1, 1e-12);
  CHECK_NEAR(s.world.settings.slop, 0.01, 1e-12);
  CHECK_NEAR(s.world.settings.maxPushVelocity, 2.0, 1e-12);
  for (const char* bad : {"baumgarte 2\n", "baumgarte -0.1\n", "slop 0.5\n", "slop -1\n", "pushlimit -3\n", "pushlimit\n"}) {
    bool threw = false;
    try {
      parseScene(bad);
    } catch (const SceneError&) {
      threw = true;
    }
    CHECK(threw);
  }
}

TEST(slop_sets_how_much_overlap_is_left_alone) {
  // A box that starts 3 cm inside the floor is pushed out when slop is tiny and left where it is when slop is large.
  auto overlapAfter = [](const char* tuning) {
    Scene s = parseScene(std::string(tuning) +
                         "sleeping off\n"
                         "box pos=0,-0.5 size=20,1 static\n"
                         "box pos=0,0.47 size=1,1 restitution=0\n");
    for (int i = 0; i < 120; ++i) s.world.step();
    return 0.5 - s.world.body(1).position.y;  // how far below its resting height it sits
  };
  CHECK(overlapAfter("slop 0.001\n") < 0.005);
  CHECK(overlapAfter("slop 0.05\n") > 0.02);
}
