#pragma once

#include "vec2.h"

namespace orbit {

// Axis-aligned bounding box.
struct AABB {
  Vec2 lo{0, 0};
  Vec2 hi{0, 0};

  AABB() = default;
  AABB(Vec2 lo_, Vec2 hi_) : lo(lo_), hi(hi_) {}

  static AABB fromCircle(Vec2 center, double radius) {
    return {{center.x - radius, center.y - radius}, {center.x + radius, center.y + radius}};
  }

  bool overlaps(const AABB& o) const {
    return lo.x <= o.hi.x && hi.x >= o.lo.x && lo.y <= o.hi.y && hi.y >= o.lo.y;
  }

  bool contains(Vec2 p) const { return p.x >= lo.x && p.x <= hi.x && p.y >= lo.y && p.y <= hi.y; }

  Vec2 center() const { return (lo + hi) * 0.5; }
  Vec2 size() const { return hi - lo; }
  double area() const {
    Vec2 s = size();
    return s.x * s.y;
  }

  AABB expanded(double margin) const { return {{lo.x - margin, lo.y - margin}, {hi.x + margin, hi.y + margin}}; }

  AABB merged(const AABB& o) const { return {minVec(lo, o.lo), maxVec(hi, o.hi)}; }
};

}  // namespace orbit
