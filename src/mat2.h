#pragma once

#include "rot.h"
#include "vec2.h"

namespace orbit {

// Row-major 2x2 matrix [a b; c d].
struct Mat2 {
  double a = 1.0, b = 0.0, c = 0.0, d = 1.0;

  constexpr Mat2() = default;
  constexpr Mat2(double a_, double b_, double c_, double d_) : a(a_), b(b_), c(c_), d(d_) {}

  static Mat2 fromRot(const Rot& r) { return {r.c, -r.s, r.s, r.c}; }

  constexpr double determinant() const { return a * d - b * c; }
  constexpr Mat2 transposed() const { return {a, c, b, d}; }

  // Inverse, or the zero matrix when the matrix is singular.
  Mat2 inverse() const {
    double det = determinant();
    if (std::fabs(det) < kEpsilon) return {0, 0, 0, 0};
    double inv = 1.0 / det;
    return {d * inv, -b * inv, -c * inv, a * inv};
  }

  constexpr Vec2 operator*(Vec2 v) const { return {a * v.x + b * v.y, c * v.x + d * v.y}; }
  constexpr Mat2 operator*(const Mat2& m) const {
    return {a * m.a + b * m.c, a * m.b + b * m.d, c * m.a + d * m.c, c * m.b + d * m.d};
  }
};

}  // namespace orbit
