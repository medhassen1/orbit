#include "mat2.h"
#include "test.h"
#include "transform.h"

using namespace orbit;

TEST(rot_quarter_turn) {
  Rot r(kPi / 2);
  Vec2 v = r.apply({1, 0});
  CHECK_NEAR(v.x, 0.0, 1e-12);
  CHECK_NEAR(v.y, 1.0, 1e-12);
  Vec2 back = r.applyInv(v);
  CHECK_NEAR(back.x, 1.0, 1e-12);
  CHECK_NEAR(back.y, 0.0, 1e-12);
  CHECK_NEAR(r.angle(), kPi / 2, 1e-12);
}

TEST(rot_inverse_is_exact_roundtrip) {
  for (double a = -6.0; a < 6.0; a += 0.37) {
    Rot r(a);
    Vec2 v{3.5, -1.25};
    Vec2 w = r.applyInv(r.apply(v));
    CHECK_NEAR(w.x, v.x, 1e-12);
    CHECK_NEAR(w.y, v.y, 1e-12);
    CHECK_NEAR(length(r.apply(v)), length(v), 1e-12);
  }
}

TEST(mat2_basics) {
  Mat2 m(2, 1, 1, 3);
  CHECK_NEAR(m.determinant(), 5.0, 1e-12);
  Vec2 v = m * Vec2(1, 2);
  CHECK(v == Vec2(4, 7));
  Mat2 inv = m.inverse();
  Mat2 id = m * inv;
  CHECK_NEAR(id.a, 1.0, 1e-12);
  CHECK_NEAR(id.b, 0.0, 1e-12);
  CHECK_NEAR(id.c, 0.0, 1e-12);
  CHECK_NEAR(id.d, 1.0, 1e-12);
  Mat2 t = m.transposed();
  CHECK_NEAR(t.b, 1.0, 0);
  CHECK_NEAR(t.c, 1.0, 0);
}

TEST(mat2_singular_inverse_is_zero) {
  Mat2 s(1, 2, 2, 4);
  Mat2 inv = s.inverse();
  CHECK_NEAR(inv.a, 0.0, 0);
  CHECK_NEAR(inv.d, 0.0, 0);
}

TEST(mat2_from_rot_matches_rot) {
  Rot r(0.7);
  Mat2 m = Mat2::fromRot(r);
  Vec2 a = m * Vec2(1.5, -2.0);
  Vec2 b = r.apply({1.5, -2.0});
  CHECK_NEAR(a.x, b.x, 1e-12);
  CHECK_NEAR(a.y, b.y, 1e-12);
}

TEST(transform_roundtrip) {
  Transform t({5, -2}, 1.1);
  Vec2 local{0.3, 0.9};
  Vec2 world = t.apply(local);
  Vec2 back = t.applyInv(world);
  CHECK_NEAR(back.x, local.x, 1e-12);
  CHECK_NEAR(back.y, local.y, 1e-12);
  Transform id;
  CHECK(id.apply({2, 3}) == Vec2(2, 3));
}
