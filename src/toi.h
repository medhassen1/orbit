#pragma once

#include "collision.h"
#include "shape.h"
#include "vec2.h"

namespace orbit {

// How a body moves during one step: a straight line plus a steady spin.
// `dt` is the length of the step, so pose(t) for t in [0, 1] is the pose
// after the fraction t of it.
struct Sweep {
  Vec2 position{0, 0};
  double angle = 0.0;
  Vec2 velocity{0, 0};
  double angularVelocity = 0.0;
  double dt = 1.0 / 60.0;

  Vec2 positionAt(double t) const { return position + velocity * (dt * t); }
  double angleAt(double t) const { return angle + angularVelocity * dt * t; }
};

struct TimeOfImpact {
  bool hit = false;  // the shapes come within `target` of each other during the step
  double t = 1.0;    // fraction of the step at which that first happens
  int iterations = 0;
};

// Distance the sweeps are allowed to close to before the sweep reports a hit.
// It sits inside the contact margin so the next step creates a contact for the pair.
constexpr double kToiTarget = 0.5 * kContactMargin;

// A lower bound on the gap between two shapes at the given poses (negative when
// they overlap), and the axis from a to b along which that gap was measured.
double shapeSeparation(const Shape& a, Vec2 pa, double angleA, const Shape& b, Vec2 pb, double angleB, Vec2& axis);

// Conservative advancement: step forward by the largest time that provably
// cannot cause contact, until the gap shrinks to `target`. Never skips past the
// first contact. A pair that starts closer than `target` is already touching: it
// reports a hit only if the sweep would drive the shapes deeper than a fraction of
// their thickness within the step (a fast spin about the touching point).
TimeOfImpact timeOfImpact(const Shape& a, const Sweep& sa, const Shape& b, const Sweep& sb, double target = kToiTarget);

}  // namespace orbit
