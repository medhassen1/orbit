#include <cmath>

#include "collision.h"
#include "render.h"
#include "scene.h"
#include "test.h"
#include "world.h"

using namespace orbit;

namespace {

FixtureDef part(const Shape& s, Vec2 offset, double friction = 0.5, double density = 1.0) {
  FixtureDef f;
  f.shape = s;
  f.offset = offset;
  f.friction = friction;
  f.density = density;
  f.restitution = 0.0;
  return f;
}

int addFloor(World& w) {
  BodyDef d;
  d.isStatic = true;
  d.position = {0, -0.5};
  d.restitution = 0.0;
  return w.addBody(Shape::box(60, 1), d);
}

// An L: a 3 x 1 bar with a 1 x 2 post standing on its left end.
Body makeL(Vec2 pos, double angle = 0.0, int id = 0) {
  BodyDef d;
  d.position = pos;
  d.angle = angle;
  Body b = Body::createCompound({part(Shape::box(3, 1), {0, 0}), part(Shape::box(1, 2), {-1, 1.5})}, d);
  b.id = id;
  return b;
}

std::string parseError(const std::string& text) {
  try {
    parseScene(text);
  } catch (const SceneError& e) {
    return e.what();
  }
  return "";
}

}  // namespace

TEST(collide_bodies_gives_one_manifold_per_touching_pair_of_parts) {
  Body ground = Body::create(Shape::box(20, 1), BodyDef());
  ground.id = 0;
  Body l = makeL({0, 0});
  l.id = 1;
  // Place the L so its bar sinks 1 cm into the ground top (y = 0.5).
  BodyDef d;
  d.position = {0, 1.0 - 0.01};
  l = Body::createCompound({part(Shape::box(3, 1), {0, 0}), part(Shape::box(1, 2), {-1, 1.5})}, d);
  l.id = 1;
  std::vector<Manifold> out;
  collideBodies(ground, l, out);
  CHECK(out.size() == 1);  // only the bar reaches the ground; the post is well above it
  if (!out.empty()) {
    CHECK(out[0].a == 0 && out[0].b == 1);
    CHECK(out[0].fixtureA == 0 && out[0].fixtureB == 0);
    CHECK(out[0].count == 2);
  }
}

TEST(manifolds_carry_the_friction_and_restitution_of_the_touching_parts) {
  Body ground = Body::create(Shape::box(20, 1), BodyDef());
  ground.id = 0;
  ground.friction = 0.9;
  ground.restitution = 0.1;
  BodyDef d;
  d.position = {0, 1.0 - 0.01};
  FixtureDef slippery = part(Shape::box(2, 1), {-1, 0}, 0.1);
  FixtureDef grippy = part(Shape::box(2, 1), {1, 0}, 0.4);
  grippy.restitution = 0.6;
  Body b = Body::createCompound({slippery, grippy}, d);
  b.id = 1;
  std::vector<Manifold> out;
  collideBodies(ground, b, out);
  CHECK(out.size() == 2);
  if (out.size() == 2) {
    CHECK_NEAR(out[0].friction, std::sqrt(0.9 * 0.1), 1e-12);
    CHECK_NEAR(out[1].friction, std::sqrt(0.9 * 0.4), 1e-12);
    CHECK_NEAR(out[0].restitution, 0.1, 1e-12);
    CHECK_NEAR(out[1].restitution, 0.6, 1e-12);
    CHECK(out[0].fixtureB == 0 && out[1].fixtureB == 1);
  }
}

TEST(an_l_shaped_compound_settles_upright_with_its_centre_of_mass_where_calculated) {
  World w;
  addFloor(w);
  BodyDef d;
  d.position = {0, 1.5};  // the bar's centre, 1 m above where it will rest
  const int id = w.addBody(Body::createCompound({part(Shape::box(3, 1), {0, 0}), part(Shape::box(1, 2), {-1, 1.5})}, d));
  // Centre of mass in the drawing frame: x = (3*0 + 2*-1) / 5, y = (3*0 + 2*1.5) / 5.
  CHECK_NEAR(w.body(id).position.x, -0.4, 1e-9);
  CHECK_NEAR(w.body(id).position.y, 1.5 + 0.6, 1e-9);
  for (int i = 0; i < 400; ++i) w.step();
  CHECK_NEAR(w.body(id).position.y, 0.5 + 0.6, 0.02);
  CHECK_NEAR(w.body(id).position.x, -0.4, 0.02);
  CHECK_NEAR(w.body(id).angle, 0.0, 0.01);
  CHECK(w.isAsleep(id));
}

TEST(a_dumbbell_rests_on_both_of_its_ends) {
  World w;
  addFloor(w);
  BodyDef d;
  d.position = {0, 3};
  d.angle = 0.4;
  const int id = w.addBody(Body::createCompound(
      {part(Shape::circle(0.5), {-1.5, 0}), part(Shape::circle(0.5), {1.5, 0}), part(Shape::box(3, 0.2), {0, 0})}, d));
  for (int i = 0; i < 500; ++i) w.step();
  CHECK_NEAR(w.body(id).position.y, 0.5, 0.02);
  CHECK(std::fabs(std::remainder(w.body(id).angle, kPi)) < 0.02);
}

TEST(a_stack_of_compounds_stands) {
  World w;
  addFloor(w);
  for (int i = 0; i < 4; ++i) {
    BodyDef d;
    d.position = {0, 0.5 + 1.0 * i + 0.002 * i};
    w.addBody(Body::createCompound({part(Shape::box(1, 1), {-1, 0}), part(Shape::box(1, 1), {1, 0}), part(Shape::box(3, 0.1), {0, 0}, 0.5, 0.0)}, d));
  }
  for (int i = 0; i < 400; ++i) w.step();
  for (int i = 0; i < 4; ++i) {
    CHECK_NEAR(w.body(i + 1).position.x, 0.0, 0.02);
    CHECK_NEAR(w.body(i + 1).position.y, 0.5 + 1.0 * i, 0.03);
  }
}

TEST(a_static_compound_with_a_gap_lets_a_small_ball_fall_through) {
  World w;
  BodyDef g;
  g.isStatic = true;
  g.position = {0, 0};
  w.addBody(Body::createCompound({part(Shape::box(4, 1), {-3, 0}), part(Shape::box(4, 1), {3, 0})}, g));
  BodyDef a;
  a.position = {0, 3};
  const int through = w.addBody(Shape::circle(0.4), a);  // the gap is 2 wide
  a.position = {3, 3};
  const int resting = w.addBody(Shape::circle(0.4), a);
  for (int i = 0; i < 120; ++i) w.step();
  CHECK(w.body(through).position.y < -3.0);
  CHECK_NEAR(w.body(resting).position.y, 0.9, 0.02);
}

TEST(a_bullet_cannot_tunnel_through_a_thin_static_compound_wall) {
  World w;
  w.settings.gravity = {0, 0};
  BodyDef g;
  g.isStatic = true;
  g.position = {10, 0};
  // Two thin slabs forming one wall 0.05 thick.
  w.addBody(Body::createCompound({part(Shape::box(0.05, 4), {0, -2}), part(Shape::box(0.05, 4), {0, 2})}, g));
  BodyDef b;
  b.position = {0, 1.0};
  b.velocity = {400, 0};
  b.bullet = true;
  b.restitution = 0.0;
  const int shot = w.addBody(Shape::circle(0.1), b);
  for (int i = 0; i < 30; ++i) w.step();
  CHECK(w.body(shot).position.x < 10.0);
}

TEST(compound_contact_events_report_a_single_pair) {
  World w;
  w.settings.recordContactEvents = true;
  const int floor = addFloor(w);
  BodyDef d;
  d.position = {0, 1.0};
  d.allowSleep = false;
  const int id = w.addBody(Body::createCompound({part(Shape::box(1, 1), {-1, 0}), part(Shape::box(1, 1), {1, 0})}, d));
  for (int i = 0; i < 120; ++i) w.step();
  int begins = 0, ends = 0;
  for (const ContactEvent& e : w.contactEventLog()) {
    begins += e.kind == ContactEvent::Kind::Begin ? 1 : 0;
    ends += e.kind == ContactEvent::Kind::End ? 1 : 0;
    CHECK(e.a == floor && e.b == id);
  }
  CHECK(begins == 1 && ends == 0);
  CHECK(w.contactReports().size() == 1);
  CHECK_NEAR(w.contactReports()[0].normalImpulse, w.body(id).mass * 9.81 * w.settings.dt, 0.03 * w.body(id).mass * 9.81 * w.settings.dt);
}

TEST(rays_and_queries_see_every_part) {
  World w;
  BodyDef g;
  g.isStatic = true;
  const int id = w.addBody(Body::createCompound({part(Shape::box(2, 2), {0, 0}), part(Shape::circle(1.0), {5, 0})}, g));
  RayHit h;
  CHECK(w.rayCastClosest({-5, 0.2}, {10, 0.2}, h));
  CHECK(h.body == id);
  CHECK_NEAR(h.point.x, w.body(id).fixtureTransform(0).p.x - 1.0, 1e-9);  // the box, not the farther circle
  CHECK(w.rayCastClosest({20, 0}, {0, 0}, h));
  CHECK_NEAR(h.point.x, w.body(id).fixtureTransform(1).p.x + 1.0, 1e-9);  // from the right, the circle first
  CHECK(w.queryPoint({5.2, 0}) == std::vector<int>({id}));
  CHECK(w.queryPoint({2.5, 0}).empty());
  CHECK(w.queryCircle({2.4, 0.0}, 0.5).empty());          // in the gap
  CHECK(w.queryCircle({3.7, 0.0}, 0.5) == std::vector<int>({id}));  // touches the circle
}

TEST(compound_simulation_is_deterministic) {
  auto run = [] {
    World w;
    addFloor(w);
    for (int i = 0; i < 5; ++i) {
      BodyDef d;
      d.position = {0.3 * i, 1.0 + 1.5 * i};
      d.angle = 0.5 * i;
      w.addBody(Body::createCompound({part(Shape::box(1.5, 0.4), {0, 0}), part(Shape::circle(0.3), {0.9, 0.2})}, d));
    }
    for (int i = 0; i < 300; ++i) w.step();
    return w.checksum();
  };
  CHECK(run() == run());
}

TEST(scene_compound_blocks_build_one_body_from_parts) {
  Scene s = parseScene(
      "box size=60,1 pos=0,-0.5 static restitution=0\n"
      "compound pos=0,1.5 name=ell density=2 restitution=0\n"
      "  part box size=3,1\n"
      "  part box size=1,2 offset=-1,1.5 friction=0.9 density=4\n"
      "circle radius=0.5 pos=8,1\n");
  World& w = s.world;
  CHECK(w.bodies().size() == 3);
  const Body& ell = w.body(1);
  CHECK(ell.isCompound() && ell.fixtureCount() == 2);
  CHECK_NEAR(ell.mass, 2.0 * 3.0 + 4.0 * 2.0, 1e-12);  // part densities override the compound's default
  CHECK_NEAR(ell.fixtures[0].density, 2.0, 0.0);
  CHECK_NEAR(ell.fixtures[1].friction, 0.9, 0.0);
  CHECK(!w.body(2).isCompound());  // the compound ended at the next ordinary line
}

TEST(scene_compound_supports_repeat_motion_and_part_angles) {
  Scene s = parseScene(
      "compound pos=0,2 repeat=3,5,0 kinematic swing=2,0 period=4\n"
      "  part capsule length=1 radius=0.2\n"
      "  part polygon points=0,0;1,0;0,1 radius=0.05 angle=45 offset=1,0\n"
      "endcompound\n");
  World& w = s.world;
  CHECK(w.bodies().size() == 3);
  for (const Body& b : w.bodies()) {
    CHECK(b.isCompound() && b.kinematic && b.hasDrive);
    CHECK_NEAR(b.fixtures[1].localAngle, kPi / 4, 1e-12);
  }
  CHECK_NEAR(w.body(2).drive.origin.x, w.body(2).position.x, 1e-12);
  w.step();
  CHECK(w.body(0).position.x != w.body(1).position.x);
}

TEST(scene_compound_errors_name_the_problem) {
  CHECK(parseError("part box size=1,1\n").find("belongs after a 'compound'") != std::string::npos);
  CHECK(parseError("compound pos=0,0\ncircle radius=1\n").find("needs at least one 'part'") != std::string::npos);
  CHECK(parseError("compound pos=0,0\n").find("needs at least one 'part'") != std::string::npos);
  CHECK(parseError("compound pos=0,0 radius=1\n part circle radius=1\n").find("belongs on a 'part' line") != std::string::npos);
  CHECK(parseError("compound pos=0,0\n part blob radius=1\n").find("unknown part shape") != std::string::npos);
  CHECK(parseError("compound pos=0,0\n part circle radius=1 pos=1,1\n").find("unknown part option 'pos'") != std::string::npos);
  CHECK(parseError("compound pos=0,0\n part circle radius=1 density=-1\n").find("must not be negative") != std::string::npos);
  CHECK(parseError("compound pos=0,0\n part circle\n").find("circle needs radius") != std::string::npos);
  CHECK(parseError("compound pos=0,0 name=a\n part circle radius=1\ncompound name=a\n part circle radius=1\n").find("already used") != std::string::npos);
}

TEST(svg_draws_every_part_of_a_compound) {
  Scene s = parseScene(
      "compound pos=0,0\n"
      "  part box size=1,1\n"
      "  part circle radius=0.5 offset=2,0\n");
  RenderOptions opt;
  opt.width = 300;
  const std::string svg = renderSvg(s.world, AABB({-2, -2}, {4, 2}), opt);
  CHECK(svg.find("<polygon") != std::string::npos);
  CHECK(svg.find("<circle") != std::string::npos);
}
