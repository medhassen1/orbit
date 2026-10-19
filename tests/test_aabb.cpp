#include "aabb.h"
#include "test.h"

using namespace orbit;

TEST(aabb_overlap_and_touch) {
  AABB a({0, 0}, {2, 2});
  CHECK(a.overlaps({{1, 1}, {3, 3}}));
  CHECK(a.overlaps({{2, 2}, {3, 3}}));  // touching counts
  CHECK(!a.overlaps({{2.01, 0}, {3, 2}}));
  CHECK(!a.overlaps({{0, -3}, {2, -0.5}}));
  CHECK(a.overlaps(a));
}

TEST(aabb_geometry) {
  AABB a({-1, -2}, {3, 2});
  CHECK(a.center() == Vec2(1, 0));
  CHECK(a.size() == Vec2(4, 4));
  CHECK_NEAR(a.area(), 16.0, 1e-12);
  CHECK(a.contains({0, 0}));
  CHECK(a.contains({3, 2}));
  CHECK(!a.contains({3.1, 0}));
  AABB e = a.expanded(1);
  CHECK(e.lo == Vec2(-2, -3));
  CHECK(e.hi == Vec2(4, 3));
  AABB m = a.merged({{5, 5}, {6, 6}});
  CHECK(m.lo == Vec2(-1, -2));
  CHECK(m.hi == Vec2(6, 6));
}

TEST(aabb_from_circle) {
  AABB c = AABB::fromCircle({1, 1}, 0.5);
  CHECK(c.lo == Vec2(0.5, 0.5));
  CHECK(c.hi == Vec2(1.5, 1.5));
}
