#pragma once

#include <cmath>

#include "vec2.h"

namespace orbit {

// A rotation stored as cosine and sine so repeated vector rotation is cheap.
struct Rot {
  double c = 1.0;
  double s = 0.0;

  Rot() = default;
  explicit Rot(double angle) : c(std::cos(angle)), s(std::sin(angle)) {}

  double angle() const { return std::atan2(s, c); }

  // Rotate a local vector into the parent frame.
  Vec2 apply(Vec2 v) const { return {c * v.x - s * v.y, s * v.x + c * v.y}; }

  // Rotate a parent-frame vector into the local frame (the inverse rotation).
  Vec2 applyInv(Vec2 v) const { return {c * v.x + s * v.y, -s * v.x + c * v.y}; }

  // The rotation that applies `inner` first and then this one.
  Rot compose(const Rot& inner) const {
    Rot r;
    r.c = c * inner.c - s * inner.s;
    r.s = s * inner.c + c * inner.s;
    return r;
  }
};

}  // namespace orbit
