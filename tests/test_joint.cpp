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

TEST(joint_revolute_pendulum_matches_physical_pendulum_period) {
  World w;
  w.settings.allowSleeping = false;
  const double L = 2.0, r = 0.1;
  const int pivot = addStatic(w, {0, 5});
  const int bob = addBall(w, {L * std::sin(0.1), 5 - L * std::cos(0.1)}, r);
  w.addJoint(pin(w, JointType::Revolute, pivot, bob, {0, 5}));
  std::vector<double> x;
  for (int i = 0; i < 60 * 12; ++i) {
    w.step();
    x.push_back(w.body(bob).position.x);
  }
  const auto up = upwardCrossings(x, w.settings.dt);
  CHECK(up.size() >= 4);
  const double period = (up.back() - up.front()) / static_cast<double>(up.size() - 1);
  // A disc of radius r swinging about a pivot L away: I = m (L^2 + r^2/2).
  const double expected = 2.0 * kPi * std::sqrt((L * L + 0.5 * r * r) / (9.81 * L));
  CHECK(std::fabs(period - expected) / expected < 0.03);
}

TEST(joint_revolute_keeps_anchor_together_while_swinging) {
  World w;
  w.settings.allowSleeping = false;
  const int pivot = addStatic(w, {0, 5});
  const int bob = addBall(w, {2, 5}, 0.2);  // released horizontally
  const int j = w.addJoint(pin(w, JointType::Revolute, pivot, bob, {0, 5}));
  double worst = 0.0;
  for (int i = 0; i < 600; ++i) {
    w.step();
    worst = std::max(worst, w.joint(j).positionError(w.bodies()));
  }
  CHECK(worst < 0.03);
}
