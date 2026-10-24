#include "test.h"
#include "world.h"

using namespace orbit;

namespace {

int addGround(World& w, double y = 0.0, double friction = 0.6) {
  BodyDef d;
  d.position = {0, y - 0.5};
  d.isStatic = true;
  d.friction = friction;
  d.name = "ground";
  return w.addBody(Shape::box(100, 1), d);
}

int addBall(World& w, double x, double y, double r = 0.5, double restitution = 0.0, Vec2 v = {0, 0}) {
  BodyDef d;
  d.position = {x, y};
  d.velocity = v;
  d.restitution = restitution;
  return w.addBody(Shape::circle(r), d);
}

}  // namespace

TEST(world_free_fall_matches_semi_implicit_euler) {
  World w;
  w.settings.dt = 0.01;
  int id = addBall(w, 0, 100);
  for (int i = 0; i < 100; ++i) w.step();
  // v_n = -g n dt, y_n = y0 - g dt^2 n(n+1)/2 for semi-implicit Euler
  CHECK_NEAR(w.body(id).velocity.y, -9.81 * 1.0, 1e-9);
  CHECK_NEAR(w.body(id).position.y, 100.0 - 9.81 * 1e-4 * 100.0 * 101.0 / 2.0, 1e-9);
  CHECK_EQ(static_cast<int>(w.stepCount()), 100);
  CHECK_NEAR(w.time(), 1.0, 1e-12);
}

TEST(world_free_fall_conserves_energy_closely) {
  World w;
  w.settings.dt = 0.002;
  addBall(w, 0, 50, 0.5, 0.0, {3, 8});
  double e0 = w.totalEnergy();
  for (int i = 0; i < 1000; ++i) w.step();
  CHECK_NEAR(w.totalEnergy(), e0, std::fabs(e0) * 2e-3);
}

TEST(world_forces_are_cleared_each_step) {
  World w;
  w.settings.gravity = {0, 0};
  int id = addBall(w, 0, 0);
  w.body(id).applyForce({10, 0});
  w.step();
  double v1 = w.body(id).velocity.x;
  w.step();
  CHECK(v1 > 0.0);
  CHECK_NEAR(w.body(id).velocity.x, v1, 1e-12);
}

TEST(world_head_on_elastic_collision_swaps_velocities_and_keeps_momentum) {
  World w;
  w.settings.gravity = {0, 0};
  int a = addBall(w, -2, 0, 0.5, 1.0, {4, 0});
  int b = addBall(w, 2, 0, 0.5, 1.0, {-4, 0});
  Vec2 p0 = w.momentum();
  for (int i = 0; i < 120; ++i) w.step();
  CHECK_NEAR(w.body(a).velocity.x, -4.0, 1e-6);
  CHECK_NEAR(w.body(b).velocity.x, 4.0, 1e-6);
  CHECK_NEAR(w.momentum().x, p0.x, 1e-9);
  CHECK_NEAR(w.momentum().y, p0.y, 1e-9);
}

TEST(world_inelastic_collision_conserves_momentum_and_loses_energy) {
  World w;
  w.settings.gravity = {0, 0};
  int a = addBall(w, -2, 0, 0.5, 0.0, {5, 0});
  int b = addBall(w, 0, 0, 0.5, 0.0, {0, 0});
  Vec2 p0 = w.momentum();
  double e0 = w.kineticEnergy();
  for (int i = 0; i < 120; ++i) w.step();
  CHECK_NEAR(w.momentum().x, p0.x, 1e-9);
  CHECK(w.kineticEnergy() < e0 * 0.6);
  CHECK_NEAR(w.body(a).velocity.x, w.body(b).velocity.x, 1e-6);  // move together
}

TEST(world_unequal_masses_elastic_formula) {
  World w;
  w.settings.gravity = {0, 0};
  BodyDef da;
  da.position = {-2, 0};
  da.velocity = {3, 0};
  da.restitution = 1.0;
  da.density = 1.0;
  int a = w.addBody(Shape::circle(0.5), da);
  BodyDef db;
  db.position = {0, 0};
  db.restitution = 1.0;
  db.density = 3.0;
  int b = w.addBody(Shape::circle(0.5), db);
  double ma = w.body(a).mass, mb = w.body(b).mass;
  for (int i = 0; i < 120; ++i) w.step();
  CHECK_NEAR(w.body(a).velocity.x, (ma - mb) / (ma + mb) * 3.0, 1e-6);
  CHECK_NEAR(w.body(b).velocity.x, 2 * ma / (ma + mb) * 3.0, 1e-6);
}

TEST(world_ball_bounces_with_restitution) {
  World w;
  addGround(w);
  int id = addBall(w, 0, 5, 0.5, 0.8);
  double peak = 0.0;
  bool hit = false;
  for (int i = 0; i < 300 && !hit; ++i) {
    w.step();
    if (w.body(id).velocity.y > 0.0) hit = true;
  }
  CHECK(hit);
  for (int i = 0; i < 200; ++i) {
    w.step();
    peak = std::max(peak, w.body(id).position.y);
  }
  // e = 0.8 -> rebound height ~ e^2 * drop height (4.5 above resting centre 0.5)
  CHECK(peak > 0.5 + 4.5 * 0.64 - 0.25);
  CHECK(peak < 0.5 + 4.5 * 0.64 + 0.25);
}

TEST(world_ball_comes_to_rest_on_ground) {
  World w;
  addGround(w);
  int id = addBall(w, 0, 3, 0.5, 0.0);
  for (int i = 0; i < 300; ++i) w.step();
  CHECK_NEAR(w.body(id).position.y, 0.5, 0.02);
  CHECK(std::fabs(w.body(id).velocity.y) < 0.05);
}

TEST(world_box_rests_flat_on_ground) {
  World w;
  addGround(w);
  BodyDef d;
  d.position = {0, 2};
  d.angle = 0.3;
  int id = w.addBody(Shape::box(1, 1), d);
  for (int i = 0; i < 600; ++i) w.step();
  CHECK_NEAR(w.body(id).position.y, 0.5, 0.03);
  double a = std::fmod(std::fabs(w.body(id).angle), kPi / 2);
  CHECK(a < 0.03 || a > kPi / 2 - 0.03);  // lying flat on a face
  CHECK(w.body(id).kineticEnergy() < 1e-3);
}

TEST(world_box_stack_stays_standing) {
  World w;
  addGround(w);
  std::vector<int> ids;
  for (int i = 0; i < 5; ++i) {
    BodyDef d;
    d.position = {0, 0.5 + i * 1.0};
    d.friction = 0.5;
    ids.push_back(w.addBody(Shape::box(1, 1), d));
  }
  for (int i = 0; i < 900; ++i) w.step();
  for (int i = 0; i < 5; ++i) {
    const Body& b = w.body(ids[static_cast<std::size_t>(i)]);
    CHECK_NEAR(b.position.x, 0.0, 0.05);
    CHECK_NEAR(b.position.y, 0.5 + i * 1.0, 0.08);
    CHECK(b.kineticEnergy() < 0.02);
  }
}

TEST(world_friction_holds_box_on_gentle_ramp_and_lets_it_slide_on_steep_one) {
  for (int steep = 0; steep < 2; ++steep) {
    World w;
    BodyDef ramp;
    ramp.position = {0, 0};
    ramp.angle = steep ? 0.8 : 0.2;  // tan(0.2)=0.2 < mu 0.5 < tan(0.8)=1.03
    ramp.isStatic = true;
    ramp.friction = 0.5;
    w.addBody(Shape::box(40, 1), ramp);
    BodyDef box;
    Rot r(ramp.angle);
    box.position = r.apply({0, 1.0});  // resting on the ramp surface (half 0.5 + half 0.5)
    box.angle = ramp.angle;
    box.friction = 0.5;
    int id = w.addBody(Shape::box(1, 1), box);
    Vec2 start = w.body(id).position;
    for (int i = 0; i < 180; ++i) w.step();
    double moved = length(w.body(id).position - start);
    if (steep) CHECK(moved > 3.0);
    else CHECK(moved < 0.3);
  }
}

TEST(world_is_deterministic) {
  auto run = [] {
    World w;
    addGround(w);
    for (int i = 0; i < 6; ++i) {
      BodyDef d;
      d.position = {0.1 * i, 1.0 + 1.2 * i};
      d.angle = 0.2 * i;
      w.addBody(i % 2 ? Shape::box(1, 1) : Shape::circle(0.5), d);
    }
    for (int i = 0; i < 400; ++i) w.step();
    return w.checksum();
  };
  CHECK(run() == run());
}

TEST(world_checksum_changes_with_state) {
  World w;
  addBall(w, 0, 0);
  auto c0 = w.checksum();
  w.step();
  CHECK(w.checksum() != c0);
}

TEST(world_stats_report_contacts) {
  World w;
  addGround(w);
  addBall(w, 0, 0.45);
  w.step();
  CHECK_EQ(w.stats().manifolds, 1);
  CHECK(w.stats().contacts >= 1);
  CHECK(w.stats().pairs >= 1);
  CHECK_EQ(static_cast<int>(w.manifolds().size()), 1);
}

TEST(world_static_bodies_never_move) {
  World w;
  int g = addGround(w);
  addBall(w, 0, 0.4);
  Vec2 p = w.body(g).position;
  for (int i = 0; i < 100; ++i) w.step();
  CHECK(w.body(g).position == p);
  CHECK(w.body(g).velocity == Vec2(0, 0));
}

TEST(world_damping_decays_velocity_exponentially) {
  World w;
  w.settings.gravity = {0, 0};
  w.settings.dt = 0.01;
  BodyDef d;
  d.velocity = {10, 0};
  d.angularVelocity = 4.0;
  d.linearDamping = 2.0;
  d.angularDamping = 1.0;
  int id = w.addBody(Shape::circle(0.5), d);
  for (int i = 0; i < 100; ++i) w.step();
  // implicit Euler: v_n = v0 / (1 + c dt)^n ~ v0 e^{-c t}
  CHECK_NEAR(w.body(id).velocity.x, 10.0 * std::exp(-2.0), 0.15);
  CHECK_NEAR(w.body(id).angularVelocity, 4.0 * std::exp(-1.0), 0.05);
  CHECK(w.body(id).velocity.x > 0.0);
}

TEST(world_huge_damping_is_stable) {
  World w;
  w.settings.gravity = {0, 0};
  BodyDef d;
  d.velocity = {5, 5};
  d.linearDamping = 1e6;
  int id = w.addBody(Shape::circle(0.5), d);
  w.step();
  CHECK(std::fabs(w.body(id).velocity.x) < 1e-3);
}

TEST(world_free_spinning_body_keeps_its_spin) {
  World w;
  w.settings.gravity = {0, 0};
  BodyDef d;
  d.angularVelocity = 3.0;
  d.velocity = {1, 2};
  int id = w.addBody(Shape::box(2, 1), d);
  for (int i = 0; i < 120; ++i) w.step();
  CHECK_NEAR(w.body(id).angularVelocity, 3.0, 1e-12);
  CHECK_NEAR(w.body(id).angle, 3.0 * 2.0, 1e-9);  // 120 steps at 1/60 s
  CHECK_NEAR(w.body(id).position.x, 2.0, 1e-9);
  CHECK_NEAR(w.body(id).position.y, 4.0, 1e-9);
}

TEST(world_torque_gives_constant_angular_acceleration) {
  World w;
  w.settings.gravity = {0, 0};
  w.settings.dt = 0.01;
  int id = w.addBody(Shape::box(1, 1), BodyDef{});
  double inertia = w.body(id).inertia;
  for (int i = 0; i < 100; ++i) {
    w.body(id).applyTorque(0.5);
    w.step();
  }
  CHECK_NEAR(w.body(id).angularVelocity, 0.5 / inertia * 1.0, 1e-9);
}

TEST(world_off_centre_impact_conserves_angular_momentum) {
  World w;
  w.settings.gravity = {0, 0};
  // A moving ball glances the corner region of a resting box with no restitution.
  BodyDef box;
  box.position = {0, 0};
  box.friction = 0.0;
  box.restitution = 0.0;
  int boxId = w.addBody(Shape::box(2, 2), box);
  BodyDef ball;
  ball.position = {-2.0, 0.7};
  ball.velocity = {6, 0};
  ball.friction = 0.0;
  ball.restitution = 0.0;
  int ballId = w.addBody(Shape::circle(0.5), ball);
  double L0 = w.body(boxId).angularMomentum() + w.body(ballId).angularMomentum();
  Vec2 p0 = w.momentum();
  for (int i = 0; i < 90; ++i) w.step();
  double L1 = w.body(boxId).angularMomentum() + w.body(ballId).angularMomentum();
  CHECK_NEAR(L1, L0, std::fabs(L0) * 0.02);
  CHECK_NEAR(w.momentum().x, p0.x, std::fabs(p0.x) * 0.02);
  CHECK(std::fabs(w.body(boxId).angularVelocity) > 0.1);  // the glancing blow spun the box
}

TEST(world_assigns_sequential_ids_and_looks_bodies_up) {
  World w;
  int a = addBall(w, 0, 0);
  int b = addBall(w, 5, 5);
  CHECK_EQ(a, 0);
  CHECK_EQ(b, 1);
  CHECK_EQ(w.body(b).id, 1);
  CHECK_EQ(static_cast<int>(w.bodies().size()), 2);
  const World& cw = w;
  CHECK_NEAR(cw.body(b).position.x, 5.0, 0);
}

TEST(world_without_warm_starting_still_holds_a_short_stack) {
  World w;
  w.settings.warmStarting = false;
  addGround(w);
  std::vector<int> ids;
  for (int i = 0; i < 3; ++i) {
    BodyDef d;
    d.position = {0, 0.5 + i};
    ids.push_back(w.addBody(Shape::box(1, 1), d));
  }
  for (int i = 0; i < 600; ++i) w.step();
  CHECK_NEAR(w.body(ids[2]).position.y, 2.5, 0.1);
  CHECK(w.kineticEnergy() < 0.05);
}

TEST(solver_statistics_report_passes_and_residual) {
  World w;
  w.settings.allowSleeping = false;  // a sleeping world has nothing to solve
  BodyDef g;
  g.isStatic = true;
  g.position = {0, -0.5};
  w.addBody(Shape::box(20, 1), g);
  for (int i = 0; i < 4; ++i) {
    BodyDef d;
    d.position = {0, 0.5 + i};
    w.addBody(Shape::box(1, 1), d);
  }
  for (int i = 0; i < 200; ++i) w.step();
  CHECK_EQ(w.stats().solverIterations, w.settings.iterations);
  CHECK(w.stats().solverResidual < 1e-3);
}

TEST(a_tolerance_lets_a_settled_world_stop_iterating_early) {
  auto passes = [](double tolerance) {
    World w;
    w.settings.allowSleeping = false;
    w.settings.solverTolerance = tolerance;
    BodyDef g;
    g.isStatic = true;
    g.position = {0, -0.5};
    w.addBody(Shape::box(20, 1), g);
    BodyDef d;
    d.position = {0, 0.5};
    d.restitution = 0.0;
    w.addBody(Shape::box(1, 1), d);
    for (int i = 0; i < 300; ++i) w.step();
    return w.stats().solverIterations;
  };
  CHECK_EQ(passes(0.0), 20);
  CHECK(passes(1e-6) < 20);
  CHECK(passes(1e-6) >= 1);
}

TEST(worlds_with_joints_ignore_the_tolerance) {
  World w;
  w.settings.allowSleeping = false;
  w.settings.solverTolerance = 1.0;  // huge: would stop at once if joints did not veto it
  BodyDef a;
  a.isStatic = true;
  const int anchor = w.addBody(Shape::box(1, 1), a);
  BodyDef d;
  d.position = {2, 0};
  const int bob = w.addBody(Shape::circle(0.3), d);
  JointDef j;
  j.type = JointType::Revolute;
  j.a = anchor;
  j.b = bob;
  j.localAnchorA = {0, 0};
  j.localAnchorB = w.body(bob).toLocal({0, 0});
  w.addJoint(j);
  w.step();
  CHECK_EQ(w.stats().solverIterations, w.settings.iterations);
}

TEST(a_world_with_nothing_to_solve_runs_no_passes) {
  World w;
  w.settings.gravity = {0, 0};
  BodyDef d;
  w.addBody(Shape::circle(1), d);
  w.step();
  CHECK_EQ(w.stats().solverIterations, 0);
}
