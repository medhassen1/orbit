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

TEST(scene_joint_limits_and_motors) {
  Scene s = parseScene(std::string(kBase) + "joint revolute a=hook b=ball anchor=0,5 limit=-30,45 motor=2,10\n");
  const JointDef& d = s.world.joint(0).def();
  CHECK(d.enableLimit && d.enableMotor);
  CHECK_NEAR(d.lower, degToRad(-30), 1e-12);  // revolute limits are written in degrees
  CHECK_NEAR(d.upper, degToRad(45), 1e-12);
  CHECK_NEAR(d.motorSpeed, 2.0, 1e-12);
  CHECK_NEAR(d.maxMotor, 10.0, 1e-12);

  Scene p = parseScene(std::string(kBase) + "joint prismatic a=hook b=ball anchor=0,5 axis=1,0 limit=-1,2 motor=1,50\n");
  CHECK_NEAR(p.world.joint(0).def().upper, 2.0, 1e-12);  // prismatic limits are metres
}

TEST(scene_joint_prismatic_axis_is_stored_in_body_a_frame) {
  Scene s = parseScene(
      "box pos=0,0 size=1,1 static angle=90 name=rail\n"
      "box pos=0,0 size=1,1 name=cart\n"
      "joint prismatic a=rail b=cart anchor=0,0 axis=0,1\n");
  const Vec2 local = s.world.joint(0).def().localAxisA;
  CHECK_NEAR(local.x, 1.0, 1e-9);  // world up is body A's local +x once A is turned 90 degrees
  CHECK_NEAR(local.y, 0.0, 1e-9);
}

TEST(scene_joint_reference_angle_is_the_load_time_pose) {
  Scene s = parseScene(
      "box pos=0,0 size=1,1 static name=a\n"
      "box pos=1,0 size=1,1 angle=30 name=b\n"
      "joint weld a=a b=b anchor=0.5,0\n");
  CHECK_NEAR(s.world.joint(0).def().referenceAngle, degToRad(30), 1e-12);
  CHECK(s.world.joint(0).positionError(s.world.bodies()) < 1e-12);
}

TEST(scene_sensor_filter_and_sleep_options) {
  Scene s = parseScene("circle pos=0,0 radius=1 sensor category=4 mask=0x3 group=-2 nosleep\n");
  const Body& b = s.world.body(0);
  CHECK(b.sensor);
  CHECK(!b.allowSleep);
  CHECK_EQ(static_cast<int>(b.filter.category), 4);
  CHECK_EQ(static_cast<int>(b.filter.mask), 3);
  CHECK_EQ(b.filter.group, -2);
  Scene t = parseScene("sleeping off\n");
  CHECK(!t.world.settings.allowSleeping);
}

TEST(scene_joint_errors_name_the_line_and_problem) {
  CHECK(contains(parseError(std::string(kBase) + "joint revolute a=hook b=nope anchor=0,0\n"), "unknown body 'nope'"));
  CHECK(contains(parseError(std::string(kBase) + "joint revolute a=hook anchor=0,0\n"), "needs b=BODY"));
  CHECK(contains(parseError(std::string(kBase) + "joint revolute a=hook b=hook anchor=0,0\n"), "two different bodies"));
  CHECK(contains(parseError(std::string(kBase) + "joint hinge a=hook b=ball anchor=0,0\n"), "unknown joint type 'hinge'"));
  CHECK(contains(parseError(std::string(kBase) + "joint revolute a=hook b=ball\n"), "needs anchor=x,y"));
  CHECK(contains(parseError(std::string(kBase) + "joint prismatic a=hook b=ball anchor=0,0\n"), "needs axis=x,y"));
  CHECK(contains(parseError(std::string(kBase) + "joint prismatic a=hook b=ball anchor=0,0 axis=0,0\n"), "zero vector"));
  CHECK(contains(parseError(std::string(kBase) + "joint revolute a=hook b=ball anchor=0,0 limit=5,1\n"), "must not exceed"));
  CHECK(contains(parseError(std::string(kBase) + "joint weld a=hook b=ball anchor=0,0 limit=0,1\n"), "revolute and prismatic"));
  CHECK(contains(parseError(std::string(kBase) + "joint revolute a=hook b=ball anchor=0,0 rope\n"), "only applies to distance"));
  CHECK(contains(parseError(std::string(kBase) + "joint distance a=hook b=ball anchor_a=0,0 anchor_b=1,0 rope frequency=2\n"), "rope cannot also be a spring"));
  CHECK(contains(parseError(std::string(kBase) + "joint revolute a=hook b=ball anchor=0,0 colour=red\n"), "unknown joint option 'colour'"));
  CHECK(contains(parseError(std::string(kBase) + "joint revolute a=hook b=ball anchor=0,0 motor=1\n"), "motor expects"));
  CHECK(contains(parseError(std::string(kBase) + "\njoint revolute a=hook b=ball\n"), "line 4"));
}

TEST(scene_rejects_duplicate_body_names_and_bad_masks) {
  CHECK(contains(parseError("circle radius=1 name=x\ncircle radius=1 name=x\n"), "already used"));
  CHECK(contains(parseError("circle radius=1 mask=banana\n"), "invalid mask"));
  CHECK(contains(parseError("circle radius=1 category=-1\n"), "invalid category"));
  CHECK(contains(parseError("circle radius=1 group=1.5\n"), "whole number"));
}

TEST(scene_repeat_names_work_as_joint_targets) {
  Scene s = parseScene(
      "box pos=0,5 size=0.2,0.2 static name=hook\n"
      "box pos=1,5 size=1,0.2 repeat=3,1,0 name=link\n"
      "joint revolute a=hook b=link0 anchor=0.5,5\n"
      "joint revolute a=link0 b=link1 anchor=1.5,5\n"
      "joint revolute a=link1 b=link2 anchor=2.5,5\n");
  CHECK(s.world.joints().size() == 3);
  CHECK(s.world.joint(2).def().b == 3);
}

