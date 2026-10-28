#include <algorithm>
#include <cmath>

#include "softbody.h"
#include "test.h"

using namespace orbit;

namespace {

int addFloor(World& w) {
  BodyDef g;
  g.isStatic = true;
  g.position = {0, -0.5};
  g.friction = 0.6;
  return w.addBody(Shape::box(60, 1), g);
}

Vec2 centroid(const World& w, const SoftBody& sb) {
  Vec2 c{0, 0};
  for (int id : sb.particles) c += w.body(id).position;
  return c / static_cast<double>(sb.particles.size());
}

struct Extent {
  double width, height;
};

Extent extent(const World& w, const SoftBody& sb) {
  double lox = 1e18, hix = -1e18, loy = 1e18, hiy = -1e18;
  for (int id : sb.particles) {
    const Vec2 p = w.body(id).position;
    lox = std::min(lox, p.x);
    hix = std::max(hix, p.x);
    loy = std::min(loy, p.y);
    hiy = std::max(hiy, p.y);
  }
  return {hix - lox, hiy - loy};
}

double regularArea(int n, double r) { return 0.5 * n * r * r * std::sin(2.0 * kPi / n); }

}  // namespace

TEST(a_blob_has_the_expected_particles_springs_and_rest_area) {
  World w;
  BlobDef def;
  def.center = {1, 2};
  def.radius = 1.5;
  def.segments = 12;
  const SoftBody sb = makeBlob(w, def);
  CHECK(sb.particles.size() == 12);
  CHECK(sb.joints.size() == 12 + 12 + 6);  // ring, skip-one braces and cross braces
  CHECK(sb.pressureBody == 0);
  CHECK_NEAR(w.pressureBodies()[0].restArea, regularArea(12, 1.5), 1e-9);
  CHECK_NEAR(blobArea(w, sb), regularArea(12, 1.5), 1e-9);
  CHECK_NEAR(centroid(w, sb).x, 1.0, 1e-9);
  CHECK_NEAR(centroid(w, sb).y, 2.0, 1e-9);
  // Particles of one blob share a negative group, so they never collide with each other.
  const CollisionFilter a = w.body(sb.particles[0]).filter;  // copied: adding bodies below may move the vector
  const CollisionFilter b = w.body(sb.particles[1]).filter;
  CHECK(a.group < 0 && a.group == b.group);
  CHECK(!shouldCollide(a, b));
  // A second blob gets its own group.
  const SoftBody other = makeBlob(w, def);
  CHECK(w.body(other.particles[0]).filter.group != a.group);
}

TEST(blob_options_turn_springs_pressure_and_braces_off) {
  World w;
  BlobDef def;
  def.braces = false;
  def.inflation = 0.0;
  const SoftBody sb = makeBlob(w, def);
  CHECK(sb.joints.size() == static_cast<std::size_t>(def.segments));
  CHECK(sb.pressureBody == -1);
  CHECK_NEAR(blobArea(w, sb), 0.0, 0.0);
}

TEST(blob_arguments_are_validated) {
  World w;
  BlobDef bad;
  bad.radius = 0.0;
  CHECK_THROWS(makeBlob(w, bad));
  bad = BlobDef();
  bad.segments = 5;
  CHECK_THROWS(makeBlob(w, bad));
  bad = BlobDef();
  bad.frequency = -1.0;
  CHECK_THROWS(makeBlob(w, bad));
  RopeDef rope;
  rope.segments = 0;
  CHECK_THROWS(makeRope(w, rope));
  rope = RopeDef();
  rope.to = rope.from;
  CHECK_THROWS(makeRope(w, rope));
  ClothDef cloth;
  cloth.columns = 1;
  CHECK_THROWS(makeCloth(w, cloth));
  CHECK_THROWS(w.addPressureBody({0, 1}, 1.0));
  CHECK_THROWS(w.addPressureBody({0, 1, 99}, 1.0));
}

TEST(pressure_pushes_a_squeezed_blob_back_towards_its_rest_area) {
  World w;
  w.settings.gravity = {0, 0};
  const SoftBody sb = makeBlob(w, BlobDef());
  const double rest = blobArea(w, sb);
  for (int id : sb.particles) w.body(id).position.y *= 0.6;  // squash vertically
  const double squashed = blobArea(w, sb);
  CHECK_NEAR(squashed / rest, 0.6, 0.01);
  for (int i = 0; i < 240; ++i) w.step();
  // The springs and the pressure settle on an area close to the original.
  CHECK_NEAR(blobArea(w, sb) / rest, 1.0, 0.06);
}

TEST(pressure_pulls_in_a_stretched_blob) {
  World w;
  w.settings.gravity = {0, 0};
  const SoftBody sb = makeBlob(w, BlobDef());
  const double rest = blobArea(w, sb);
  for (int id : sb.particles) w.body(id).position = w.body(id).position * 1.3;
  for (int i = 0; i < 300; ++i) w.step();
  CHECK_NEAR(blobArea(w, sb) / rest, 1.0, 0.08);
}

TEST(internal_forces_cannot_move_a_blob_s_centre_of_mass) {
  World w;
  w.settings.gravity = {0, 0};
  const SoftBody sb = makeBlob(w, BlobDef());
  for (int id : sb.particles) w.body(id).position = Vec2(w.body(id).position.x * 1.4, w.body(id).position.y * 0.7);
  const Vec2 before = centroid(w, sb);
  for (int i = 0; i < 300; ++i) w.step();
  const Vec2 after = centroid(w, sb);
  CHECK_NEAR(after.x, before.x, 1e-3);
  CHECK_NEAR(after.y, before.y, 1e-3);
  CHECK(length(w.momentum()) < 1e-3);
}

TEST(a_dropped_blob_flattens_a_little_keeps_its_area_and_goes_to_sleep) {
  World w;
  addFloor(w);
  BlobDef def;
  def.center = {0, 4};
  const SoftBody sb = makeBlob(w, def);
  const double rest = blobArea(w, sb);
  for (int i = 0; i < 420; ++i) w.step();
  const Extent e = extent(w, sb);
  CHECK(e.width > e.height);                    // it squashed
  CHECK(e.height > 1.5);                        // but did not collapse
  CHECK_NEAR(blobArea(w, sb) / rest, 1.0, 0.1);
  for (int id : sb.particles) CHECK(w.body(id).position.y > w.body(id).shape.radius() - 0.02);
  CHECK(w.isAsleep(sb.particles[0]));
}

TEST(a_blob_stays_stable_for_one_two_and_four_substeps) {
  double areas[3];
  int k = 0;
  for (int sub : {1, 2, 4}) {
    World w;
    w.settings.substeps = sub;
    addFloor(w);
    BlobDef def;
    def.center = {0, 3};
    const SoftBody sb = makeBlob(w, def);
    const double rest = blobArea(w, sb);
    for (int i = 0; i < 360; ++i) w.step();
    areas[k++] = blobArea(w, sb) / rest;
    for (int id : sb.particles) CHECK(std::isfinite(w.body(id).position.x) && std::isfinite(w.body(id).position.y));
  }
  for (double a : areas) CHECK_NEAR(a, 1.0, 0.1);
  CHECK_NEAR(areas[0], areas[2], 0.05);
}

TEST(a_load_squashes_a_blob_which_recovers_when_it_is_removed) {
  World w;
  addFloor(w);
  BlobDef def;
  def.center = {0, 1.0};
  def.inflation = 1.0;  // soft enough to give
  const SoftBody sb = makeBlob(w, def);
  for (int i = 0; i < 240; ++i) w.step();  // settle first
  const double unloaded = extent(w, sb).height;
  BodyDef bd;
  bd.position = {0, 2.6};
  bd.density = 4.0;
  const int box = w.addBody(Shape::box(1.0, 0.4), bd);
  double lowest = unloaded;
  for (int i = 0; i < 240; ++i) {
    w.step();
    lowest = std::min(lowest, extent(w, sb).height);
  }
  CHECK(lowest < unloaded - 0.1);  // the load pushed it down
  w.body(box).position = {30, 5};  // lift the box away
  w.body(box).velocity = {0, 0};
  w.wake(box);
  for (int id : sb.particles) w.wake(id);
  for (int i = 0; i < 300; ++i) w.step();
  CHECK_NEAR(extent(w, sb).height, unloaded, 0.12);
}

TEST(a_pinned_rigid_rope_keeps_its_length_while_swinging) {
  World w;
  RopeDef def;
  def.from = {0, 6};
  def.to = {4, 6};
  def.segments = 8;
  def.pinFrom = true;
  const SoftBody sb = makeRope(w, def);
  CHECK(sb.particles.size() == 9 && sb.joints.size() == 8);
  CHECK(!w.body(sb.particles[0]).isDynamic());
  double worst = 0.0;
  double lowest = 1e9;
  for (int i = 0; i < 240; ++i) {
    w.step();
    lowest = std::min(lowest, w.body(sb.particles.back()).position.y);
    for (std::size_t k = 0; k + 1 < sb.particles.size(); ++k) {
      worst = std::max(worst, std::fabs(distance(w.body(sb.particles[k]).position, w.body(sb.particles[k + 1]).position) - 0.5));
    }
  }
  CHECK(worst < 0.05);   // links stay within 10% of their 0.5 m rest length
  CHECK(lowest < 2.5);   // the free end swung down below the pin
  CHECK(lowest > 6.0 - 4.1);  // and never further than the rope is long
}

TEST(a_springy_rope_stretches_under_its_own_weight_but_holds) {
  World w;
  RopeDef def;
  def.from = {0, 9};
  def.to = {0, 5};
  def.segments = 8;
  def.frequency = 6.0;
  def.pinFrom = true;
  const SoftBody sb = makeRope(w, def);
  for (int i = 0; i < 900; ++i) w.step();
  const double span = w.body(sb.particles.front()).position.y - w.body(sb.particles.back()).position.y;
  CHECK(span > 4.1);  // stretched beyond the 4 m rest length
  CHECK(span < 5.0);  // but not torn apart
}

TEST(cloth_pinned_along_the_top_hangs_without_overstretching) {
  World w;
  ClothDef def;
  def.origin = {-1.5, 6};
  def.width = 3.0;
  def.height = 2.0;
  def.columns = 10;
  def.rows = 7;
  const SoftBody sb = makeCloth(w, def);
  CHECK(sb.particles.size() == 70);
  for (int c = 0; c < def.columns; ++c) CHECK(!w.body(sb.particles[static_cast<std::size_t>(c)]).isDynamic());
  CHECK(w.body(sb.particles[static_cast<std::size_t>(def.columns)]).isDynamic());
  for (int i = 0; i < 360; ++i) w.step();
  // Vertical neighbours stay near their 1/3 m rest spacing.
  double worst = 0.0;
  const double rowGap = def.height / (def.rows - 1);
  for (int r = 0; r + 1 < def.rows; ++r) {
    for (int c = 0; c < def.columns; ++c) {
      const double d = distance(w.body(sb.particles[static_cast<std::size_t>(r * def.columns + c)]).position,
                                w.body(sb.particles[static_cast<std::size_t>((r + 1) * def.columns + c)]).position);
      worst = std::max(worst, d / rowGap);
    }
  }
  CHECK(worst < 1.35);
  const double bottom = w.body(sb.particles.back()).position.y;
  CHECK(bottom < 6.0 - 1.9 && bottom > 6.0 - 2.7);
}

TEST(cloth_pinned_at_two_corners_sags_between_them_and_catches_a_ball) {
  World w;
  ClothDef def;
  def.origin = {-2, 5};
  def.width = 4.0;
  def.height = 1.0;
  def.columns = 14;
  def.rows = 4;
  def.pinTopCorners = true;
  const SoftBody sb = makeCloth(w, def);
  CHECK(!w.body(sb.particles[0]).isDynamic());
  CHECK(!w.body(sb.particles[static_cast<std::size_t>(def.columns - 1)]).isDynamic());
  CHECK(w.body(sb.particles[1]).isDynamic());
  addFloor(w);
  for (int i = 0; i < 300; ++i) w.step();
  const double mid = w.body(sb.particles[static_cast<std::size_t>(def.columns / 2)]).position.y;
  CHECK(mid < 5.0 - 0.05);  // sags between the pins
  CHECK(mid > 5.0 - 1.5);   // but holds up
  BodyDef b;
  b.position = {0, 8};
  const int ball = w.addBody(Shape::circle(0.3), b);
  for (int i = 0; i < 400; ++i) w.step();
  CHECK(w.body(ball).position.y > 0.4);  // held up off the floor by the cloth (floor top is at y = 0)
}

TEST(pressure_ring_orientation_is_normalised) {
  World w;
  w.settings.gravity = {0, 0};
  std::vector<int> ring;
  for (int i = 0; i < 6; ++i) {
    BodyDef d;
    d.position = Vec2(std::cos(-2.0 * kPi * i / 6), std::sin(-2.0 * kPi * i / 6));  // clockwise
    ring.push_back(w.addBody(Shape::circle(0.1), d));
  }
  const int id = w.addPressureBody(ring, 5.0);
  CHECK(w.pressureArea(id) > 0.0);
  CHECK_NEAR(w.pressureBodies()[0].restArea, regularArea(6, 1.0), 1e-9);
}

TEST(soft_body_simulation_is_deterministic) {
  auto run = [] {
    World w;
    addFloor(w);
    BlobDef def;
    def.center = {0, 3};
    makeBlob(w, def);
    ClothDef cloth;
    cloth.origin = {5, 5};
    makeCloth(w, cloth);
    for (int i = 0; i < 200; ++i) w.step();
    return w.checksum();
  };
  CHECK(run() == run());
}
