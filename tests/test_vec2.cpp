#include "test.h"
#include "vec2.h"

using namespace orbit;

TEST(vec2_arithmetic) {
  Vec2 a{1, 2}, b{3, -4};
  CHECK((a + b) == Vec2(4, -2));
  CHECK((a - b) == Vec2(-2, 6));
  CHECK((a * 2.0) == Vec2(2, 4));
  CHECK((2.0 * a) == Vec2(2, 4));
  CHECK((b / 2.0) == Vec2(1.5, -2));
  CHECK((-a) == Vec2(-1, -2));
  Vec2 c = a;
  c += b;
  c -= Vec2(1, 1);
  c *= 2.0;
  CHECK(c == Vec2(6, -6));
  CHECK(a != b);
}

TEST(vec2_dot_and_cross) {
  CHECK_NEAR(dot({1, 2}, {3, 4}), 11.0, 1e-12);
  CHECK_NEAR(cross(Vec2(1, 0), Vec2(0, 1)), 1.0, 1e-12);
  CHECK_NEAR(cross(Vec2(0, 1), Vec2(1, 0)), -1.0, 1e-12);
  Vec2 r = cross(2.0, Vec2(1, 0));
  CHECK(r == Vec2(0, 2));
  Vec2 q = cross(Vec2(1, 0), 2.0);
  CHECK(q == Vec2(0, -2));
  CHECK(perp(Vec2(1, 0)) == Vec2(0, 1));
}

TEST(vec2_length_and_normalize) {
  CHECK_NEAR(length({3, 4}), 5.0, 1e-12);
  CHECK_NEAR(lengthSq({3, 4}), 25.0, 1e-12);
  CHECK_NEAR(distance({1, 1}, {4, 5}), 5.0, 1e-12);
  Vec2 n = normalized({0, -10});
  CHECK_NEAR(n.x, 0.0, 1e-12);
  CHECK_NEAR(n.y, -1.0, 1e-12);
  CHECK(normalized({0, 0}) == Vec2(0, 0));
  CHECK(normalized({1e-12, 0}) == Vec2(0, 0));
}

TEST(vec2_helpers) {
  CHECK(lerp({0, 0}, {10, 20}, 0.25) == Vec2(2.5, 5));
  CHECK(minVec({1, 5}, {3, 2}) == Vec2(1, 2));
  CHECK(maxVec({1, 5}, {3, 2}) == Vec2(3, 5));
  CHECK_NEAR(clampValue(5, 0, 3), 3.0, 0);
  CHECK_NEAR(clampValue(-1, 0, 3), 0.0, 0);
  CHECK_NEAR(clampValue(2, 0, 3), 2.0, 0);
  CHECK_NEAR(radToDeg(degToRad(37.5)), 37.5, 1e-12);
  CHECK_NEAR(degToRad(180), kPi, 1e-12);
}
