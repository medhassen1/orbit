#include <cmath>
#include <stdexcept>
#include <vector>

#include "test.h"
#include "world.h"

using namespace orbit;

namespace {

int addStatic(World& w, Vec2 pos, double hw = 0.1, double hh = 0.1) {
  BodyDef d;
  d.position = pos;
  d.isStatic = true;
  return w.addBody(Shape::box(2 * hw, 2 * hh), d);
}

int addBall(World& w, Vec2 pos, double r = 0.1, double density = 1.0) {
  BodyDef d;
  d.position = pos;
  d.density = density;
  return w.addBody(Shape::circle(r), d);
}

int addBox(World& w, Vec2 pos, double bw, double bh, double density = 1.0) {
  BodyDef d;
  d.position = pos;
  d.density = density;
  return w.addBody(Shape::box(bw, bh), d);
}

JointDef pin(const World& w, JointType type, int a, int b, Vec2 worldAnchor) {
  JointDef d;
  d.type = type;
  d.a = a;
  d.b = b;
  d.localAnchorA = w.body(a).toLocal(worldAnchor);
  d.localAnchorB = w.body(b).toLocal(worldAnchor);
  return d;
}

// Times at which the series crosses zero going upward, linearly interpolated.
std::vector<double> upwardCrossings(const std::vector<double>& series, double dt) {
  std::vector<double> out;
  for (std::size_t i = 1; i < series.size(); ++i) {
    if (series[i - 1] < 0.0 && series[i] >= 0.0) {
      const double f = -series[i - 1] / (series[i] - series[i - 1]);
      out.push_back((static_cast<double>(i - 1) + f) * dt);
    }
  }
  return out;
}

}  // namespace

TEST(joint_add_rejects_bad_bodies) {
  World w;
  const int a = addBall(w, {0, 0});
  JointDef d;
  d.a = a;
  d.b = 7;
  bool threw = false;
  try {
    w.addJoint(d);
  } catch (const std::invalid_argument&) {
    threw = true;
  }
  CHECK(threw);
  d.b = a;
  threw = false;
  try {
    w.addJoint(d);
  } catch (const std::invalid_argument&) {
    threw = true;
  }
  CHECK(threw);
}
