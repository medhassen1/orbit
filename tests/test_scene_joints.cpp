#include <string>

#include "scene.h"
#include "test.h"

using namespace orbit;

namespace {

const char* kBase =
    "box pos=0,5 size=0.2,0.2 static name=hook\n"
    "circle pos=2,5 radius=0.2 name=ball\n";

std::string parseError(const std::string& text) {
  try {
    parseScene(text);
  } catch (const SceneError& e) {
    return e.what();
  }
  return "";
}

bool contains(const std::string& hay, const std::string& needle) { return hay.find(needle) != std::string::npos; }

}  // namespace

TEST(scene_joint_revolute_uses_world_anchor_and_names) {
  Scene s = parseScene(std::string(kBase) + "joint revolute a=hook b=ball anchor=0,5 name=pin\n");
  CHECK(s.world.joints().size() == 1);
  const Joint& j = s.world.joint(0);
  CHECK(j.type() == JointType::Revolute);
  CHECK(j.def().a == 0 && j.def().b == 1);
  CHECK(j.def().name == "pin");
  CHECK(!j.def().collideConnected);
  CHECK(distance(j.anchorA(s.world.bodies()), Vec2(0, 5)) < 1e-12);
  CHECK(distance(j.anchorB(s.world.bodies()), Vec2(0, 5)) < 1e-12);
  CHECK(j.positionError(s.world.bodies()) < 1e-12);
}

TEST(scene_joint_bodies_may_be_given_by_index) {
  Scene s = parseScene(std::string(kBase) + "joint weld a=0 b=1 anchor=1,5 collide\n");
  CHECK(s.world.joint(0).type() == JointType::Weld);
  CHECK(s.world.joint(0).def().collideConnected);
}

TEST(scene_joint_distance_defaults_length_to_anchor_gap) {
  Scene s = parseScene(std::string(kBase) + "joint distance a=hook b=ball anchor_a=0,5 anchor_b=2,5\n");
  CHECK_NEAR(s.world.joint(0).def().length, 2.0, 1e-12);
  Scene t = parseScene(std::string(kBase) + "joint distance a=hook b=ball anchor_a=0,5 anchor_b=2,5 length=3 frequency=4 damping=0.2\n");
  CHECK_NEAR(t.world.joint(0).def().length, 3.0, 1e-12);
  CHECK_NEAR(t.world.joint(0).def().frequency, 4.0, 1e-12);
  CHECK_NEAR(t.world.joint(0).def().dampingRatio, 0.2, 1e-12);
  Scene r = parseScene(std::string(kBase) + "joint distance a=hook b=ball anchor_a=0,5 anchor_b=2,5 length=3 rope\n");
  CHECK(r.world.joint(0).def().rope);
}

