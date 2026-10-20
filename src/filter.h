#pragma once

#include <cstdint>

namespace orbit {

// Decides which pairs of bodies may collide.
//
// Each body belongs to the categories in `category` and collides with bodies
// that belong to at least one category in `mask`; both bodies must agree. A
// non-zero `group` shared by two bodies overrides that: a positive group
// always collides, a negative group never does.
struct CollisionFilter {
  std::uint32_t category = 0x1;
  std::uint32_t mask = 0xFFFFFFFFu;
  int group = 0;
};

inline bool shouldCollide(const CollisionFilter& a, const CollisionFilter& b) {
  if (a.group != 0 && a.group == b.group) return a.group > 0;
  return (a.mask & b.category) != 0 && (b.mask & a.category) != 0;
}

}  // namespace orbit
