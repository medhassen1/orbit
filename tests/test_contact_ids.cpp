#include "collision.h"
#include "test.h"
#include "world.h"

using namespace orbit;

namespace {

Body boxAt(int id, Vec2 p, double angle = 0.0, double w = 2, double h = 1) {
  BodyDef d;
  d.position = p;
  d.angle = angle;
  Body b = Body::create(Shape::box(w, h), d);
  b.id = id;
  return b;
}

}  // namespace

TEST(box_on_box_contacts_get_two_different_ids) {
  const Body floor = boxAt(0, {0, 0}, 0, 10, 1);
  const Body crate = boxAt(1, {0, 0.99});
  Manifold m;
  CHECK(collide(floor, crate, m));
  CHECK_EQ(m.count, 2);
  CHECK(m.contacts[0].id != m.contacts[1].id);
}

TEST(contact_ids_survive_a_small_slide) {
  const Body floor = boxAt(0, {0, 0}, 0, 10, 1);
  Manifold a, b;
  CHECK(collide(floor, boxAt(1, {0.00, 0.99}), a));
  CHECK(collide(floor, boxAt(1, {0.15, 0.985}), b));
  CHECK_EQ(a.count, 2);
  CHECK_EQ(b.count, 2);
  CHECK(a.contacts[0].id == b.contacts[0].id);
  CHECK(a.contacts[1].id == b.contacts[1].id);
}

TEST(contact_ids_do_not_depend_on_where_the_pair_sits_in_the_world) {
  Manifold a, b;
  CHECK(collide(boxAt(0, {0, 0}, 0, 10, 1), boxAt(1, {1, 0.99}), a));
  CHECK(collide(boxAt(0, {100, 50}, 0, 10, 1), boxAt(1, {101, 50.99}), b));
  CHECK(a.contacts[0].id == b.contacts[0].id);
  CHECK(a.contacts[1].id == b.contacts[1].id);
}

TEST(clipped_points_carry_their_clip_plane_in_the_id) {
  // A narrow crate on a wide floor: both incident vertices are inside the face, so ids are vertex ids.
  const Body floor = boxAt(0, {0, 0}, 0, 10, 1);
  Manifold inside;
  CHECK(collide(floor, boxAt(1, {0, 0.99}), inside));
  for (int i = 0; i < inside.count; ++i) CHECK((inside.contacts[i].id & 0x300u) == 0u);
  // A wide floor edge sticking out past a small crate: the crate's face is clipped by the floor's end planes.
  Manifold clipped;
  CHECK(collide(boxAt(0, {0, 0}, 0, 2, 1), boxAt(1, {0, 0.99}, 0, 8, 1), clipped));
  CHECK_EQ(clipped.count, 2);
  for (int i = 0; i < clipped.count; ++i) CHECK((clipped.contacts[i].id & 0x300u) != 0u);
}

TEST(circle_contacts_have_no_feature_id) {
  Body a = Body::create(Shape::circle(1), BodyDef{});
  a.id = 0;
  BodyDef d;
  d.position = {1.9, 0};
  Body b = Body::create(Shape::circle(1), d);
  b.id = 1;
  Manifold m;
  CHECK(collide(a, b, m));
  CHECK_EQ(static_cast<int>(m.contacts[0].id), 0);
}

TEST(warm_starting_follows_a_sliding_box_by_feature_not_by_distance) {
  // A box sliding fast along the floor moves further per step than the distance
  // match allows, but its corners keep their ids, so the cached impulses carry over.
  auto settle = [](double distance) {
    World w;
    w.settings.warmStartDistance = distance;
    BodyDef g;
    g.isStatic = true;
    g.position = {0, -0.5};
    g.friction = 0.2;
    w.addBody(Shape::box(2000, 1), g);
    BodyDef d;
    d.position = {0, 0.5};
    d.velocity = {40, 0};  // 0.67 m per step
    d.friction = 0.2;
    w.addBody(Shape::box(1, 1), d);
    for (int i = 0; i < 20; ++i) w.step();
    return w.body(1).velocity.x;
  };
  // With feature ids the result does not depend on the distance threshold at all.
  CHECK_NEAR(settle(0.05), settle(1e-9), 1e-9);
}
