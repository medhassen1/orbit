#pragma once

#include "rot.h"
#include "vec2.h"

namespace orbit {

// Rigid transform: rotate by q, then translate by p.
struct Transform {
  Vec2 p;
  Rot q;

  Transform() = default;
  Transform(Vec2 position, double angle) : p(position), q(angle) {}

  Vec2 apply(Vec2 local) const { return q.apply(local) + p; }
  Vec2 applyInv(Vec2 world) const { return q.applyInv(world - p); }
};

}  // namespace orbit
