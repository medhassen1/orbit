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

TEST(joint_distance_rod_keeps_its_length) {
  World w;
  w.settings.allowSleeping = false;
  const int pivot = addStatic(w, {0, 5});
  const int bob = addBall(w, {1.5, 5}, 0.2);
  JointDef d = pin(w, JointType::Distance, pivot, bob, {0, 5});
  d.localAnchorB = {0, 0};
  d.length = 1.5;
  const int j = w.addJoint(d);
  double worst = 0.0;
  for (int i = 0; i < 480; ++i) {
    w.step();
    worst = std::max(worst, w.joint(j).positionError(w.bodies()));
  }
  CHECK(worst < 0.02);
  // It swings like a pendulum: never rises above its release height.
  CHECK(w.body(bob).position.y <= 5.0 + 0.05);
}

TEST(joint_rope_pulls_only_when_taut) {
  World w;
  w.settings.allowSleeping = false;
  const int anchor = addStatic(w, {0, 10});
  const int ball = addBall(w, {0, 9}, 0.2);  // 1 m below the anchor, rope is 3 m long
  JointDef d;
  d.type = JointType::Distance;
  d.a = anchor;
  d.b = ball;
  d.length = 3.0;
  d.rope = true;
  const int j = w.addJoint(d);
  // While slack the ball falls freely, so after 0.2 s it has gained g t of speed.
  for (int i = 0; i < 12; ++i) w.step();
  CHECK(std::fabs(w.body(ball).velocity.y - (-9.81 * 0.2)) < 0.2);
  CHECK(w.joint(j).reactionImpulse() == 0.0);
  // After a long fall it hangs at the rope's length and no further.
  for (int i = 0; i < 240; ++i) w.step();
  const double len = distance(w.body(ball).position, {0, 10});
  CHECK(len < 3.05);
  CHECK(len > 2.9);
}

TEST(joint_spring_oscillates_at_requested_frequency) {
  World w;
  w.settings.gravity = {0, 0};
  w.settings.allowSleeping = false;
  const int anchor = addStatic(w, {0, 0});
  const int ball = addBall(w, {2.5, 0}, 0.2);
  JointDef d;
  d.type = JointType::Distance;
  d.a = anchor;
  d.b = ball;
  d.length = 2.0;
  d.frequency = 1.0;
  d.dampingRatio = 0.0;
  w.addJoint(d);
  std::vector<double> stretch;
  for (int i = 0; i < 60 * 8; ++i) {
    w.step();
    stretch.push_back(w.body(ball).position.x - 2.0);
  }
  const auto up = upwardCrossings(stretch, w.settings.dt);
  CHECK(up.size() >= 4);
  const double period = (up.back() - up.front()) / static_cast<double>(up.size() - 1);
  CHECK(std::fabs(period - 1.0) < 0.06);
}

TEST(joint_damped_spring_settles_at_rest_length) {
  World w;
  w.settings.gravity = {0, 0};
  w.settings.allowSleeping = false;
  const int anchor = addStatic(w, {0, 0});
  const int ball = addBall(w, {3.0, 0}, 0.2);
  JointDef d;
  d.type = JointType::Distance;
  d.a = anchor;
  d.b = ball;
  d.length = 2.0;
  d.frequency = 2.0;
  d.dampingRatio = 1.0;
  w.addJoint(d);
  for (int i = 0; i < 60 * 6; ++i) w.step();
  CHECK(std::fabs(w.body(ball).position.x - 2.0) < 0.02);
  CHECK(std::fabs(w.body(ball).velocity.x) < 0.02);
}

TEST(joint_weld_holds_a_cantilever) {
  World w;
  w.settings.allowSleeping = false;
  const int wall = addStatic(w, {0, 5}, 0.2, 1.0);
  const int beam = addBox(w, {1.4, 5}, 2.4, 0.3);
  JointDef d = pin(w, JointType::Weld, wall, beam, {0.2, 5});
  const int j = w.addJoint(d);
  double worst = 0.0;
  for (int i = 0; i < 600; ++i) {
    w.step();
    worst = std::max(worst, w.joint(j).positionError(w.bodies()));
  }
  CHECK(worst < 0.05);
  CHECK(std::fabs(w.body(beam).angle) < 0.05);
}

TEST(joint_revolute_limit_stops_the_swing) {
  World w;
  w.settings.allowSleeping = false;
  const int pivot = addStatic(w, {0, 5});
  const int arm = addBox(w, {1.0, 5}, 2.0, 0.2);  // horizontal arm hinged at its left end
  JointDef d = pin(w, JointType::Revolute, pivot, arm, {0, 5});
  d.enableLimit = true;
  d.lower = -0.6;
  d.upper = 0.4;
  const int j = w.addJoint(d);
  double lowest = 0.0, highest = 0.0;
  for (int i = 0; i < 360; ++i) {
    w.step();
    const double a = w.joint(j).angle(w.bodies());
    lowest = std::min(lowest, a);
    highest = std::max(highest, a);
  }
  CHECK(lowest > -0.6 - 0.08);  // gravity swings it down; the lower limit catches it
  CHECK(lowest < -0.5);         // ...and it actually reached the limit
  CHECK(highest < 0.4 + 0.08);
  CHECK(std::fabs(w.joint(j).angle(w.bodies()) - (-0.6)) < 0.05);  // rests on the stop
}

TEST(joint_revolute_motor_reaches_target_speed) {
  World w;
  w.settings.gravity = {0, 0};
  w.settings.allowSleeping = false;
  const int hub = addStatic(w, {0, 0});
  const int wheel = addBox(w, {0, 0}, 1.0, 1.0);
  JointDef d = pin(w, JointType::Revolute, hub, wheel, {0, 0});
  d.enableMotor = true;
  d.motorSpeed = 4.0;
  d.maxMotor = 1000.0;
  w.addJoint(d);
  for (int i = 0; i < 60; ++i) w.step();
  CHECK(std::fabs(w.body(wheel).angularVelocity - 4.0) < 0.05);
}

TEST(joint_motor_torque_limit_bounds_acceleration) {
  World w;
  w.settings.gravity = {0, 0};
  w.settings.allowSleeping = false;
  const int hub = addStatic(w, {0, 0});
  const int wheel = addBox(w, {0, 0}, 1.0, 1.0);  // inertia = m (w^2+h^2)/12
  JointDef d = pin(w, JointType::Revolute, hub, wheel, {0, 0});
  d.enableMotor = true;
  d.motorSpeed = 100.0;
  d.maxMotor = 0.5;
  w.addJoint(d);
  for (int i = 0; i < 60; ++i) w.step();
  const double expected = 0.5 / w.body(wheel).inertia * 1.0;  // torque / inertia * 1 s
  CHECK(std::fabs(w.body(wheel).angularVelocity - expected) / expected < 0.05);
}

TEST(joint_prismatic_slides_along_axis_only) {
  World w;
  w.settings.gravity = {0, -9.81};
  w.settings.allowSleeping = false;
  const int rail = addStatic(w, {0, 5});
  const int cart = addBox(w, {0, 5}, 0.6, 0.4);
  w.body(cart).velocity = {2.0, 0.0};
  JointDef d = pin(w, JointType::Prismatic, rail, cart, {0, 5});
  d.localAxisA = {1, 0};
  const int j = w.addJoint(d);
  for (int i = 0; i < 120; ++i) w.step();
  CHECK(std::fabs(w.body(cart).position.y - 5.0) < 0.02);  // gravity cannot pull it off the rail
  CHECK(std::fabs(w.body(cart).angle) < 0.02);
  CHECK(std::fabs(w.body(cart).position.x - 4.0) < 0.1);   // it kept sliding at 2 m/s
  CHECK(std::fabs(w.joint(j).translation(w.bodies()) - w.body(cart).position.x) < 0.02);
}

TEST(joint_prismatic_limit_and_motor) {
  World w;
  w.settings.gravity = {0, 0};
  w.settings.allowSleeping = false;
  const int rail = addStatic(w, {0, 0});
  const int cart = addBox(w, {0, 0}, 0.6, 0.4);
  JointDef d = pin(w, JointType::Prismatic, rail, cart, {0, 0});
  d.enableLimit = true;
  d.lower = -1.0;
  d.upper = 2.0;
  d.enableMotor = true;
  d.motorSpeed = 3.0;
  d.maxMotor = 500.0;
  const int j = w.addJoint(d);
  double farthest = 0.0;
  for (int i = 0; i < 120; ++i) {
    w.step();
    farthest = std::max(farthest, w.joint(j).translation(w.bodies()));
  }
  CHECK(farthest < 2.0 + 0.1);
  CHECK(std::fabs(w.joint(j).translation(w.bodies()) - 2.0) < 0.1);  // pinned against the stop
  CHECK(std::fabs(w.body(cart).velocity.x) < 0.2);
}

TEST(joint_connected_bodies_skip_collision_unless_asked) {
  for (bool collide : {false, true}) {
    World w;
    w.settings.gravity = {0, 0};
    const int a = addBall(w, {0, 0}, 0.5);
    const int b = addBall(w, {0.6, 0}, 0.5);  // overlapping
    JointDef d;
    d.type = JointType::Distance;
    d.a = a;
    d.b = b;
    d.length = 0.6;
    d.collideConnected = collide;
    w.addJoint(d);
    w.step();
    CHECK(w.manifolds().size() == (collide ? 1u : 0u));
  }
}

TEST(joint_chain_hangs_without_stretching) {
  World w;
  w.settings.allowSleeping = false;
  const int top = addStatic(w, {0, 10});
  int prev = top;
  Vec2 anchor{0, 10};
  std::vector<int> joints;
  for (int i = 0; i < 10; ++i) {
    const Vec2 center{anchor.x + 0.25, anchor.y};
    const int link = addBox(w, center, 0.5, 0.12);
    w.body(link).linearDamping = 1.0;
    w.body(link).angularDamping = 1.0;
    joints.push_back(w.addJoint(pin(w, JointType::Revolute, prev, link, anchor)));
    anchor = {anchor.x + 0.5, anchor.y};
    prev = link;
  }
  auto worstError = [&]() {
    double worst = 0.0;
    for (int j : joints) worst = std::max(worst, w.joint(j).positionError(w.bodies()));
    return worst;
  };
  // Released flat, the chain whips down; the position pass keeps every joint within a few centimetres.
  double worst = 0.0;
  for (int i = 0; i < 240; ++i) {
    w.step();
    worst = std::max(worst, worstError());
  }
  CHECK(worst < 0.04);
  // Once the swinging has died down every link sits on its anchor again.
  for (int i = 0; i < 60 * 20; ++i) w.step();
  CHECK(worstError() < 0.01);
  CHECK(w.body(joints.size() ? w.joint(joints.back()).def().b : 0).position.y < 10.0 - 4.0);
}

TEST(joint_simulation_is_deterministic) {
  auto run = []() {
    World w;
    const int top = addStatic(w, {0, 10});
    int prev = top;
    Vec2 anchor{0, 10};
    for (int i = 0; i < 6; ++i) {
      const int link = addBox(w, {anchor.x + 0.25, anchor.y}, 0.5, 0.12);
      w.addJoint(pin(w, JointType::Revolute, prev, link, anchor));
      anchor.x += 0.5;
      prev = link;
    }
    for (int i = 0; i < 300; ++i) w.step();
    return w.checksum();
  };
  CHECK(run() == run());
}

TEST(joint_warm_starting_off_still_holds) {
  World w;
  w.settings.warmStarting = false;
  w.settings.allowSleeping = false;
  const int pivot = addStatic(w, {0, 5});
  const int bob = addBall(w, {1.5, 5}, 0.2);
  const int j = w.addJoint(pin(w, JointType::Revolute, pivot, bob, {0, 5}));
  double worst = 0.0;
  for (int i = 0; i < 300; ++i) {
    w.step();
    worst = std::max(worst, w.joint(j).positionError(w.bodies()));
  }
  CHECK(worst < 0.04);
}

TEST(joint_hanging_load_is_carried_by_the_reaction_impulse) {
  World w;
  w.settings.allowSleeping = false;
  const int pivot = addStatic(w, {0, 5});
  const int bob = addBall(w, {0, 3}, 0.2);
  JointDef d = pin(w, JointType::Distance, pivot, bob, {0, 5});
  d.localAnchorB = {0, 0};
  d.length = 2.0;
  const int j = w.addJoint(d);
  for (int i = 0; i < 120; ++i) w.step();
  // At rest the rod must cancel gravity each step: impulse = m g dt.
  const double expected = w.body(bob).mass * 9.81 * w.settings.dt;
  CHECK_NEAR(w.joint(j).reactionImpulse(), expected, expected * 0.02);
}

TEST(joint_accessors_report_anchors_axis_and_angle) {
  World w;
  const int a = addStatic(w, {1, 1});
  const int b = addBox(w, {4, 1}, 1.0, 1.0);
  w.body(b).setAngle(0.5);
  JointDef d;
  d.type = JointType::Prismatic;
  d.a = a;
  d.b = b;
  d.localAnchorA = {0, 0};
  d.localAnchorB = {-1, 0};
  d.localAxisA = {3, 0};  // not unit length: addJoint normalises it
  d.referenceAngle = 0.2;
  const int j = w.addJoint(d);
  const Joint& joint = w.joint(j);
  CHECK(joint.def().localAxisA == Vec2(1, 0));
  CHECK(distance(joint.anchorA(w.bodies()), Vec2(1, 1)) < 1e-12);
  CHECK(distance(joint.anchorB(w.bodies()), w.body(b).toWorld({-1, 0})) < 1e-12);
  CHECK_NEAR(joint.angle(w.bodies()), 0.5 - 0.2, 1e-12);
  CHECK(distance(joint.axis(w.bodies()), Vec2(1, 0)) < 1e-12);
  const double t = dot(joint.axis(w.bodies()), joint.anchorB(w.bodies()) - joint.anchorA(w.bodies()));
  CHECK_NEAR(joint.translation(w.bodies()), t, 1e-12);
}

TEST(joint_zero_axis_falls_back_to_x) {
  World w;
  const int a = addStatic(w, {0, 0});
  const int b = addBall(w, {1, 0});
  JointDef d;
  d.type = JointType::Prismatic;
  d.a = a;
  d.b = b;
  d.localAxisA = {0, 0};
  const int j = w.addJoint(d);
  CHECK(w.joint(j).def().localAxisA == Vec2(1, 0));
}

TEST(joint_between_two_static_bodies_is_inert) {
  World w;
  const int a = addStatic(w, {0, 0});
  const int b = addStatic(w, {2, 0});
  w.addJoint(pin(w, JointType::Weld, a, b, {1, 0}));
  for (int i = 0; i < 10; ++i) w.step();
  CHECK(!w.joint(0).active());
  CHECK(w.body(a).position == Vec2(0, 0) && w.body(b).position == Vec2(2, 0));
}

TEST(joint_type_names_are_stable) {
  CHECK(std::string(jointTypeName(JointType::Distance)) == "distance");
  CHECK(std::string(jointTypeName(JointType::Revolute)) == "revolute");
  CHECK(std::string(jointTypeName(JointType::Prismatic)) == "prismatic");
  CHECK(std::string(jointTypeName(JointType::Weld)) == "weld");
}

TEST(joint_load_hanging_from_two_rods_shares_the_weight) {
  World w;
  w.settings.allowSleeping = false;
  const int left = addStatic(w, {-1, 5});
  const int right = addStatic(w, {1, 5});
  const int load = addBox(w, {0, 4}, 0.4, 0.4, 2.0);
  JointDef l = pin(w, JointType::Distance, left, load, {-1, 5});
  l.localAnchorB = {0, 0};
  l.length = distance(Vec2(-1, 5), w.body(load).position);
  JointDef r = pin(w, JointType::Distance, right, load, {1, 5});
  r.localAnchorB = {0, 0};
  r.length = l.length;
  const int jl = w.addJoint(l);
  const int jr = w.addJoint(r);
  for (int i = 0; i < 240; ++i) w.step();
  // Symmetry: each rod carries the same tension, and together they carry the weight.
  const double il = w.joint(jl).reactionImpulse();
  const double ir = w.joint(jr).reactionImpulse();
  CHECK_NEAR(il, ir, 0.05 * il);
  const double sinTheta = 1.0 / l.length;  // rods meet the vertical load at this slope
  const double weightImpulse = w.body(load).mass * 9.81 * w.settings.dt;
  CHECK_NEAR((il + ir) * sinTheta, weightImpulse, weightImpulse * 0.05);
  CHECK(distance(w.body(load).position, Vec2(0, 4)) < 0.02);
}


TEST(joint_hanging_chain_falls_asleep_and_wakes_when_poked) {
  World w;
  const int top = addStatic(w, {0, 10});
  int prev = top;
  Vec2 anchor{0, 10};
  std::vector<int> links;
  for (int i = 0; i < 6; ++i) {
    const int link = addBox(w, {anchor.x, anchor.y - 0.25}, 0.12, 0.5);  // already hanging straight down
    links.push_back(link);
    w.addJoint(pin(w, JointType::Revolute, prev, link, anchor));
    anchor.y -= 0.5;
    prev = link;
  }
  for (int i = 0; i < 300; ++i) w.step();
  for (int id : links) CHECK(w.isAsleep(id));  // one island, all asleep
  w.body(links.back()).applyForce({50, 0});
  w.step();
  for (int id : links) CHECK(!w.isAsleep(id));  // the whole chain woke with its tip
}

TEST(joint_long_chain_stays_finite_and_attached) {
  World w;
  w.settings.allowSleeping = false;
  w.settings.iterations = 30;
  const int top = addStatic(w, {0, 30});
  int prev = top;
  Vec2 anchor{0, 30};
  std::vector<int> joints;
  for (int i = 0; i < 60; ++i) {
    const int link = addBox(w, {anchor.x + 0.2, anchor.y}, 0.4, 0.1);
    w.body(link).linearDamping = 0.5;
    joints.push_back(w.addJoint(pin(w, JointType::Revolute, prev, link, anchor)));
    anchor.x += 0.4;
    prev = link;
  }
  double worst = 0.0;
  for (int i = 0; i < 300; ++i) {
    w.step();
    for (int j : joints) worst = std::max(worst, w.joint(j).positionError(w.bodies()));
  }
  CHECK(std::isfinite(w.body(prev).position.x) && std::isfinite(w.body(prev).position.y));
  CHECK(worst < 0.1);
  CHECK(w.body(prev).position.y < 30.0);  // it fell, it did not fly away
}

TEST(joint_motor_driven_wheel_never_sleeps) {
  World w;
  w.settings.gravity = {0, 0};
  const int hub = addStatic(w, {0, 0});
  const int wheel = addBall(w, {0, 0}, 0.5);
  JointDef d = pin(w, JointType::Revolute, hub, wheel, {0, 0});
  d.enableMotor = true;
  d.motorSpeed = 3.0;
  d.maxMotor = 100.0;
  w.addJoint(d);
  for (int i = 0; i < 300; ++i) w.step();
  CHECK(!w.isAsleep(wheel));
  CHECK_NEAR(w.body(wheel).angularVelocity, 3.0, 0.05);
}

TEST(joint_warm_starting_does_not_make_a_chain_worse) {
  auto drift = [](bool warm) {
    World w;
    w.settings.warmStarting = warm;
    w.settings.allowSleeping = false;
    w.settings.iterations = 10;
    const int top = addStatic(w, {0, 10});
    int prev = top;
    Vec2 anchor{0, 10};
    std::vector<int> joints;
    for (int i = 0; i < 10; ++i) {
      const int link = addBox(w, {anchor.x + 0.25, anchor.y}, 0.5, 0.12);
      joints.push_back(w.addJoint(pin(w, JointType::Revolute, prev, link, anchor)));
      anchor.x += 0.5;
      prev = link;
    }
    double sum = 0.0;
    for (int i = 0; i < 180; ++i) {
      w.step();
      for (int j : joints) sum += w.joint(j).positionError(w.bodies());
    }
    return sum;
  };
  CHECK(drift(true) <= drift(false) * 1.05);
}

TEST(joint_spring_has_no_position_error_even_when_stretched) {
  World w;
  w.settings.gravity = {0, 0};
  const int anchor = addStatic(w, {0, 0});
  const int ball = addBall(w, {3, 0}, 0.2);
  JointDef d;
  d.type = JointType::Distance;
  d.a = anchor;
  d.b = ball;
  d.length = 1.0;
  d.frequency = 2.0;
  const int j = w.addJoint(d);
  CHECK(w.joint(j).positionError(w.bodies()) == 0.0);
  d.frequency = 0.0;
  const int rigid = w.addJoint(d);
  CHECK_NEAR(w.joint(rigid).positionError(w.bodies()), 2.0, 1e-9);
}

TEST(joint_position_pass_beats_velocity_bias_on_a_whipping_chain) {
  auto worst = [](int positionIterations) {
    World w;
    w.settings.allowSleeping = false;
    w.settings.jointPositionIterations = positionIterations;
    const int top = addStatic(w, {0, 10});
    int prev = top;
    Vec2 anchor{0, 10};
    std::vector<int> joints;
    for (int i = 0; i < 12; ++i) {
      const int link = addBox(w, {anchor.x + 0.25, anchor.y}, 0.5, 0.12);
      joints.push_back(w.addJoint(pin(w, JointType::Revolute, prev, link, anchor)));
      anchor.x += 0.5;
      prev = link;
    }
    double peak = 0.0;
    for (int i = 0; i < 240; ++i) {
      w.step();
      for (int j : joints) peak = std::max(peak, w.joint(j).positionError(w.bodies()));
    }
    return peak;
  };
  const double bias = worst(0);
  const double positional = worst(8);
  CHECK(positional < bias * 0.5);
  CHECK(positional < 0.03);
}

TEST(joint_zero_position_iterations_falls_back_to_velocity_bias) {
  World w;
  w.settings.allowSleeping = false;
  w.settings.jointPositionIterations = 0;
  const int pivot = addStatic(w, {0, 5});
  const int bob = addBall(w, {2, 5}, 0.2);
  JointDef d = pin(w, JointType::Revolute, pivot, bob, {0, 5});
  d.localAnchorA = {0.3, 0};  // start with the anchors 0.3 apart
  const int j = w.addJoint(d);
  CHECK_NEAR(w.joint(j).positionError(w.bodies()), 0.3, 1e-9);
  for (int i = 0; i < 120; ++i) w.step();
  CHECK(w.joint(j).positionError(w.bodies()) < 0.02);  // the bias pulls it together
}

TEST(joint_position_pass_repairs_a_badly_placed_start) {
  World w;
  w.settings.allowSleeping = false;
  const int pivot = addStatic(w, {0, 5});
  const int bob = addBall(w, {2, 5}, 0.2);
  JointDef d = pin(w, JointType::Revolute, pivot, bob, {0, 5});
  d.localAnchorA = {0.3, 0};
  const int j = w.addJoint(d);
  w.step();
  CHECK(w.joint(j).positionError(w.bodies()) < 0.01);  // one step is enough
}

TEST(joint_prismatic_limit_holds_against_a_hard_push) {
  World w;
  w.settings.gravity = {0, 0};
  w.settings.allowSleeping = false;
  const int rail = addStatic(w, {0, 0});
  const int cart = addBox(w, {0, 0}, 0.6, 0.4);
  JointDef d = pin(w, JointType::Prismatic, rail, cart, {0, 0});
  d.enableLimit = true;
  d.lower = -1.0;
  d.upper = 1.0;
  const int j = w.addJoint(d);
  w.body(cart).velocity = {30.0, 0.0};  // slams into the stop
  double deepest = 0.0;
  for (int i = 0; i < 60; ++i) {
    w.step();
    deepest = std::max(deepest, w.joint(j).translation(w.bodies()) - 1.0);
  }
  CHECK(deepest < 0.6);   // the stop is speculative: one step of overshoot at most
  CHECK(std::fabs(w.joint(j).translation(w.bodies()) - 1.0) < 0.01);
}

TEST(joint_revolute_limit_position_pass_keeps_the_angle_in_range) {
  World w;
  w.settings.gravity = {0, 0};
  w.settings.allowSleeping = false;
  const int hub = addStatic(w, {0, 0});
  const int arm = addBox(w, {1, 0}, 2.0, 0.2);
  JointDef d = pin(w, JointType::Revolute, hub, arm, {0, 0});
  d.enableLimit = true;
  d.lower = -0.5;
  d.upper = 0.5;
  const int j = w.addJoint(d);
  w.body(arm).angularVelocity = 20.0;
  double worst = 0.0;
  for (int i = 0; i < 60; ++i) {
    w.step();
    worst = std::max(worst, w.joint(j).angle(w.bodies()) - 0.5);
  }
  CHECK(worst < 0.01);  // it never got meaningfully past the stop
  const double rest = w.joint(j).angle(w.bodies());
  CHECK(rest > 0.45 && rest <= 0.5 + 0.01);  // and settles at the stop, not far from it
  CHECK(std::fabs(w.body(arm).angularVelocity) < 0.1);
}

