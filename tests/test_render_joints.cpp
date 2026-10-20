#include <string>

#include "render.h"
#include "test.h"

using namespace orbit;

namespace {

int countOf(const std::string& text, const std::string& needle) {
  int n = 0;
  for (std::size_t pos = text.find(needle); pos != std::string::npos; pos = text.find(needle, pos + 1)) ++n;
  return n;
}

struct Rig {
  World w;
  int hook = -1, bob = -1;
  Rig() {
    BodyDef s;
    s.position = {0, 3};
    s.isStatic = true;
    hook = w.addBody(Shape::box(0.2, 0.2), s);
    BodyDef d;
    d.position = {2, 3};
    bob = w.addBody(Shape::circle(0.25), d);
  }
  JointDef def(JointType type) const {
    JointDef j;
    j.type = type;
    j.a = hook;
    j.b = bob;
    j.localAnchorA = {0, 0};
    j.localAnchorB = {0, 0};
    return j;
  }
  std::string svg(bool joints = true) const {
    RenderOptions ro;
    ro.showJoints = joints;
    return renderSvg(w, AABB({-1, 0}, {4, 5}), ro);
  }
};

}  // namespace

TEST(render_revolute_joint_is_a_ring) {
  Rig r;
  r.w.addJoint(r.def(JointType::Revolute));
  const std::string svg = r.svg();
  CHECK(countOf(svg, "r=\"4\"") == 1);
}

TEST(render_rod_is_one_line_and_spring_is_a_zigzag) {
  Rig rod;
  JointDef d = rod.def(JointType::Distance);
  d.length = 2.0;
  rod.w.addJoint(d);
  Rig spring;
  JointDef s = spring.def(JointType::Distance);
  s.length = 2.0;
  s.frequency = 3.0;
  spring.w.addJoint(s);
  Rig none;
  const int baseLines = countOf(none.svg(), "<line");
  CHECK(countOf(rod.svg(), "<line") == baseLines + 1);
  CHECK(countOf(spring.svg(), "<line") == baseLines + 16);
}

TEST(render_slack_rope_is_dashed_taut_rope_is_not) {
  Rig slack;
  JointDef d = slack.def(JointType::Distance);
  d.length = 5.0;
  d.rope = true;
  slack.w.addJoint(d);
  CHECK(countOf(slack.svg(), "stroke-dasharray=\"4 3\"") == 1);
  Rig taut;
  d.length = 2.0;
  taut.w.addJoint(d);
  CHECK(countOf(taut.svg(), "stroke-dasharray=\"4 3\"") == 0);
}

TEST(render_weld_and_prismatic_markers) {
  Rig weld;
  weld.w.addJoint(weld.def(JointType::Weld));
  CHECK(countOf(weld.svg(), "width=\"7\" height=\"7\"") == 1);
  Rig rail;
  JointDef d = rail.def(JointType::Prismatic);
  d.enableLimit = true;
  d.lower = -1.0;
  d.upper = 1.0;
  rail.w.addJoint(d);
  const std::string svg = rail.svg();
  CHECK(countOf(svg, "stroke-dasharray=\"5 4\"") == 1);
  CHECK(countOf(svg, "width=\"7\" height=\"7\"") == 1);
}

TEST(render_joints_can_be_hidden) {
  Rig r;
  r.w.addJoint(r.def(JointType::Revolute));
  CHECK(countOf(r.svg(false), "r=\"4\"") == 0);
}

TEST(render_sleeping_bodies_turn_grey) {
  Rig r;
  const std::string awake = r.svg();
  CHECK(countOf(awake, "65%,55%") == 1);
  r.w.sleep(r.bob);
  const std::string asleep = r.svg();
  CHECK(countOf(asleep, "65%,55%") == 0);
  CHECK(countOf(asleep, "18%,42%") == 1);
}

TEST(render_sensors_are_dashed_outlines_without_a_spoke) {
  World w;
  BodyDef d;
  d.sensor = true;
  d.isStatic = true;
  w.addBody(Shape::circle(1.0), d);
  const std::string svg = renderSvg(w, AABB({-2, -2}, {2, 2}));
  CHECK(countOf(svg, "stroke-dasharray=\"6 4\"") == 1);
  CHECK(countOf(svg, "<line") == 0);
}

