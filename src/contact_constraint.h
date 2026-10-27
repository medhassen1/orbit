#pragma once

#include <cstdint>

#include "body.h"

namespace orbit {

// Per-contact data computed once per step and reused by every solver pass.
struct ContactPoint {
  Vec2 worldPoint;
  std::uint32_t id = 0;
  Vec2 rA, rB;
  double normalMass = 0.0;
  double tangentMass = 0.0;
  double gap = 0.0;       // separation along the normal when the contact was created (negative when overlapping)
  double target = 0.0;    // desired normal velocity after impact (restitution)
  double normalImpulse = 0.0;
  double tangentImpulse = 0.0;
  bool bouncing = false;  // this point is an impact that returns speed through restitution
  double restTarget = 0.0;      // target velocity ignoring restitution: push-out, or closing a speculative gap
  double gravityShift = 0.0;    // add to the normal velocity to get its value at the moment of impact
  double approachSpeed = 0.0;   // closing speed along the normal at the moment of contact, before the solver acts
  double massScale = 1.0;       // soft contacts: fraction of the rigid impulse applied each pass
  double impulseScale = 0.0;    // soft contacts: how strongly the accumulated impulse is relaxed each pass
};

struct Constraint {
  Body* a;
  Body* b;
  int fixtureA = 0;  // which part of each body (see Manifold)
  int fixtureB = 0;
  Vec2 normal;
  Vec2 tangent;
  double friction;
  double restitution = 0.0;
  int count;
  ContactPoint points[2];
  // Two-point normal block: K is the effective mass matrix of both normal rows
  // and invK its inverse. Used only when K is well conditioned.
  bool block = false;
  double k11 = 0.0, k12 = 0.0, k22 = 0.0;
  double inv11 = 0.0, inv12 = 0.0, inv22 = 0.0;
};


}  // namespace orbit
