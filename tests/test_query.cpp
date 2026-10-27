#include <cmath>

#include "test.h"
#include "world.h"

using namespace orbit;

namespace {

int addBody(World& w, const Shape& s, Vec2 pos, double angle = 0.0, bool isStatic = true) {
  BodyDef d;
  d.position = pos;
  d.angle = angle;
  d.isStatic = isStatic;
  return w.addBody(s, d);
}

// Small deterministic generator for the property tests.
struct Lcg {
  unsigned long long s = 88172645463325252ull;
  double next() {
    s = s * 6364136223846793005ull + 1442695040888963407ull;
    return static_cast<double>(s >> 11) / 9007199254740992.0;
  }
  double range(double lo, double hi) { return lo + (hi - lo) * next(); }
};

}  // namespace

TEST(ray_hits_a_circle_at_the_analytic_point) {
  World w;
  const int c = addBody(w, Shape::circle(1.0), {0, 0});
  RayHit h;
  CHECK(w.rayCastClosest({-5, 0}, {5, 0}, h));
  CHECK(h.body == c);
  CHECK_NEAR(h.fraction, 0.4, 1e-12);
  CHECK_NEAR(h.point.x, -1.0, 1e-12);
  CHECK_NEAR(h.normal.x, -1.0, 1e-12);
  CHECK_NEAR(h.normal.y, 0.0, 1e-12);
  CHECK(!h.startedInside);
  // An offset ray hits where y = 0.6: x = -0.8.
  CHECK(w.rayCastClosest({-5, 0.6}, {5, 0.6}, h));
  CHECK_NEAR(h.point.x, -0.8, 1e-12);
  CHECK_NEAR(h.normal.y, 0.6, 1e-12);
}

TEST(ray_misses_when_it_passes_by_or_stops_short) {
  World w;
  addBody(w, Shape::circle(1.0), {0, 0});
  RayHit h;
  CHECK(!w.rayCastClosest({-5, 1.01}, {5, 1.01}, h));
  CHECK(!w.rayCastClosest({-5, 0}, {-1.5, 0}, h));   // ends before the circle
  CHECK(!w.rayCastClosest({5, 0}, {1.5, 0}, h));
  CHECK(w.rayCastClosest({-5, 0}, {-0.9, 0}, h));    // ends inside it
  CHECK(!w.rayCastClosest({0, 0}, {0, 0}, h));       // zero length
}

TEST(ray_starting_inside_reports_a_hit_at_fraction_zero) {
  World w;
  addBody(w, Shape::box(4, 4), {0, 0});
  RayHit h;
  CHECK(w.rayCastClosest({0.5, 0.5}, {3, 0.5}, h));
  CHECK(h.startedInside);
  CHECK_NEAR(h.fraction, 0.0, 0.0);
  CHECK_NEAR(h.normal.x, -1.0, 1e-12);
}

TEST(ray_hits_box_faces_and_corners_with_the_right_normals) {
  World w;
  addBody(w, Shape::box(2, 2), {0, 0});
  RayHit h;
  CHECK(w.rayCastClosest({-4, 0.5}, {4, 0.5}, h));
  CHECK_NEAR(h.point.x, -1.0, 1e-12);
  CHECK_NEAR(h.normal.x, -1.0, 1e-12);
  CHECK(w.rayCastClosest({0.3, 5}, {0.3, -5}, h));
  CHECK_NEAR(h.point.y, 1.0, 1e-12);
  CHECK_NEAR(h.normal.y, 1.0, 1e-12);
  // Straight through a corner.
  CHECK(w.rayCastClosest({-3, -3}, {3, 3}, h));
  CHECK_NEAR(h.point.x, -1.0, 1e-9);
  CHECK_NEAR(h.point.y, -1.0, 1e-9);
  // Along a face counts as a miss of that face's plane.
  CHECK(!w.rayCastClosest({-4, 1.0001}, {4, 1.0001}, h));
}

TEST(ray_respects_body_rotation_and_position) {
  World w;
  addBody(w, Shape::box(2, 2), {10, 0}, kPi / 4);  // a diamond with half-diagonal sqrt(2)
  RayHit h;
  CHECK(w.rayCastClosest({0, 0}, {20, 0}, h));
  CHECK_NEAR(h.point.x, 10.0 - std::sqrt(2.0), 1e-9);
  CHECK_NEAR(h.normal.x, -std::sqrt(0.5), 1e-9);
  CHECK_NEAR(std::fabs(h.normal.y), std::sqrt(0.5), 1e-9);
}

TEST(ray_hits_the_rounded_surface_of_a_rounded_box) {
  World w;
  addBody(w, Shape::polygon({{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}, 0.5), {0, 0});
  RayHit h;
  // Flat side: 1 + radius away.
  CHECK(w.rayCastClosest({-5, 0.2}, {5, 0.2}, h));
  CHECK_NEAR(h.point.x, -1.5, 1e-12);
  CHECK_NEAR(h.normal.x, -1.0, 1e-12);
  // The rounded corner at (-1, 1): a diagonal ray towards it meets the arc 0.5 from the corner centre.
  CHECK(w.rayCastClosest({-4, 4}, {0, 0}, h));
  CHECK_NEAR(h.normal.x, -std::sqrt(0.5), 1e-9);
  CHECK_NEAR(h.normal.y, std::sqrt(0.5), 1e-9);
  CHECK_NEAR(distance(h.point, Vec2(-1, 1)), 0.5, 1e-9);
}

TEST(ray_hits_capsule_cap_and_flank) {
  World w;
  addBody(w, Shape::capsule(2.0, 0.5), {0, 0});
  RayHit h;
  CHECK(w.rayCastClosest({-5, 0}, {5, 0}, h));  // end cap: x = -(1 + 0.5)
  CHECK_NEAR(h.point.x, -1.5, 1e-12);
  CHECK_NEAR(h.normal.x, -1.0, 1e-12);
  CHECK(w.rayCastClosest({0.3, 4}, {0.3, -4}, h));  // flank: y = 0.5
  CHECK_NEAR(h.point.y, 0.5, 1e-12);
  CHECK_NEAR(h.normal.y, 1.0, 1e-12);
  CHECK(w.rayCastClosest({-5, 0.3}, {5, 0.3}, h));  // off-axis through the cap: on the circle around (-1, 0)
  CHECK_NEAR(distance(h.point, Vec2(-1, 0)), 0.5, 1e-12);
}

TEST(ray_cast_agrees_with_brute_force_marching_on_random_shapes) {
  Lcg rng;
  int hits = 0;
  for (int trial = 0; trial < 400; ++trial) {
    Shape shape = Shape::circle(1.0);
    switch (trial % 4) {
      case 0: shape = Shape::circle(rng.range(0.3, 2.0)); break;
      case 1: shape = Shape::box(rng.range(0.5, 3.0), rng.range(0.5, 3.0)); break;
      case 2: shape = Shape::polygon({{0, 0}, {rng.range(1, 3), 0}, {rng.range(0, 2), rng.range(1, 3)}}, rng.range(0.1, 0.6)); break;
      default: shape = Shape::capsule(rng.range(0.5, 3.0), rng.range(0.2, 0.8)); break;
    }
    Transform xf;
    xf.p = {rng.range(-1, 1), rng.range(-1, 1)};
    xf.q = Rot(rng.range(0, 2 * kPi));
    const double a = rng.range(0, 2 * kPi);
    const Vec2 from = Vec2(std::cos(a), std::sin(a)) * 8.0;
    const Vec2 to = xf.p + Vec2(rng.range(-1.5, 1.5), rng.range(-1.5, 1.5));
    RayHit h;
    const bool analytic = rayCastShape(shape, xf, from, to, 1.0, h);
    // March along the ray and take the first sample inside the shape.
    const double step = 1e-3;
    const double len = length(to - from);
    double marched = -1.0;
    for (double s = 0.0; s <= len; s += step) {
      const Vec2 p = from + (to - from) * (s / len);
      if (shape.containsLocal(xf.q.applyInv(p - xf.p))) {
        marched = s / len;
        break;
      }
    }
    const bool grazing = analytic && std::fabs(dot(h.normal, normalized(to - from))) < 0.05;
    if (analytic && marched >= 0.0) {
      ++hits;
      CHECK_NEAR(h.fraction, marched, 2.0 * step / len);
      CHECK_NEAR(length(h.normal), 1.0, 1e-9);
      CHECK(dot(h.normal, to - from) < 1e-9);  // the surface faces the ray
    } else if (analytic != (marched >= 0.0)) {
      CHECK(grazing || (marched >= 0.0 && marched * len > len - 2 * step));  // only grazing hits or hits at the very end may differ
    }
  }
  CHECK(hits > 150);
}

TEST(ray_cast_modes_closest_any_and_all) {
  World w;
  const int far = addBody(w, Shape::circle(1.0), {10, 0});
  const int near = addBody(w, Shape::circle(1.0), {3, 0});
  const int mid = addBody(w, Shape::circle(1.0), {6, 0});
  const Vec2 a(0, 0), b(20, 0);
  const std::vector<RayHit> closest = w.rayCast(a, b, RayMode::Closest);
  CHECK(closest.size() == 1 && closest[0].body == near);
  const std::vector<RayHit> all = w.rayCast(a, b, RayMode::All);
  CHECK(all.size() == 3);
  if (all.size() == 3) {
    CHECK(all[0].body == near && all[1].body == mid && all[2].body == far);
    CHECK(all[0].fraction < all[1].fraction && all[1].fraction < all[2].fraction);
  }
  const std::vector<RayHit> any = w.rayCast(a, b, RayMode::Any);
  CHECK(any.size() == 1);
  CHECK(w.rayCast({0, 5}, {20, 5}, RayMode::All).empty());
}

TEST(query_filters_hide_sensors_masks_and_ignored_bodies) {
  World w;
  BodyDef sensor;
  sensor.isStatic = true;
  sensor.sensor = true;
  sensor.position = {3, 0};
  w.addBody(Shape::circle(1.0), sensor);
  BodyDef solid;
  solid.isStatic = true;
  solid.position = {6, 0};
  solid.filter.category = 0x4;
  const int s = w.addBody(Shape::circle(1.0), solid);
  RayHit h;
  CHECK(w.rayCastClosest({0, 0}, {20, 0}, h));
  CHECK(h.body == s);  // the sensor is transparent
  QueryFilter withSensors;
  withSensors.includeSensors = true;
  CHECK(w.rayCastClosest({0, 0}, {20, 0}, h, withSensors));
  CHECK(h.body == 0);
  QueryFilter masked;
  masked.mask = 0x2;
  CHECK(!w.rayCastClosest({0, 0}, {20, 0}, h, masked));
  masked.mask = 0x4;
  CHECK(w.rayCastClosest({0, 0}, {20, 0}, h, masked));
  QueryFilter ignore;
  ignore.ignoreBody = s;
  CHECK(!w.rayCastClosest({0, 0}, {20, 0}, h, ignore));
  QueryFilter noStatic;
  noStatic.includeStatic = false;
  CHECK(!w.rayCastClosest({0, 0}, {20, 0}, h, noStatic));
}

TEST(point_aabb_and_circle_queries) {
  World w;
  const int a = addBody(w, Shape::box(2, 2), {0, 0});
  const int b = addBody(w, Shape::circle(1.0), {3, 0});
  const int c = addBody(w, Shape::capsule(2.0, 0.5), {0, 5});
  CHECK(w.queryPoint({0.5, 0.5}) == std::vector<int>({a}));
  CHECK(w.queryPoint({3.9, 0}) == std::vector<int>({b}));
  CHECK(w.queryPoint({1.5, 5.0}) == std::vector<int>({c}));  // inside the capsule's end cap
  CHECK(w.queryPoint({1.55, 5.0}).empty());
  CHECK(w.queryPoint({1.5, 0}).empty());                     // between the box and the circle
  CHECK(w.queryAABB(AABB({-0.5, -0.5}, {3.2, 0.5})) == std::vector<int>({a, b}));
  CHECK(w.queryAABB(AABB({-10, -10}, {10, 10})).size() == 3);
  CHECK(w.queryAABB(AABB({20, 20}, {21, 21})).empty());
  CHECK(w.queryCircle({1.2, 0.0}, 0.3) == std::vector<int>({a}));   // reaches into the box only
  CHECK(w.queryCircle({1.5, 0.0}, 0.6) == std::vector<int>({a, b})); // reaches both
  CHECK(w.queryCircle({1.6, 2.4}, 0.3).empty());                     // near the box's corner but not touching
}

TEST(queries_see_moving_bodies_where_they_are_now) {
  World w;
  BodyDef d;
  d.position = {0, 10};
  const int ball = w.addBody(Shape::circle(0.5), d);
  RayHit h;
  CHECK(!w.rayCastClosest({-5, 0}, {5, 0}, h));
  for (int i = 0; i < 90; ++i) w.step();
  CHECK(w.body(ball).position.y < 5.0);
  CHECK(w.rayCastClosest({-5, w.body(ball).position.y}, {5, w.body(ball).position.y}, h));
  CHECK(h.body == ball);
}
