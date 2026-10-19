#include "world.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "broadphase.h"

namespace orbit {

int World::addBody(Body body) {
  body.id = static_cast<int>(bodies_.size());
  bodies_.push_back(std::move(body));
  return bodies_.back().id;
}

void World::step() {
  integrateForces();
  detectCollisions();
  solveVelocities();
  integratePositions();
  correctPositions();
  ++stepCount_;
}

void World::integrateForces() {
  const double dt = settings.dt;
  for (Body& b : bodies_) {
    if (!b.isDynamic()) continue;
    // Semi-implicit Euler: velocities first, using the new velocity for positions.
    b.velocity += (settings.gravity + b.force * b.invMass) * dt;
    b.angularVelocity += b.torque * b.invInertia * dt;
  }
}

void World::detectCollisions() {
  manifolds_.clear();
  const std::vector<BodyPair> pairs = findPairs(bodies_);
  stats_ = StepStats{};
  stats_.pairs = static_cast<int>(pairs.size());
  for (const BodyPair& p : pairs) {
    Manifold m;
    if (collide(body(p.first), body(p.second), m)) {
      manifolds_.push_back(m);
      stats_.contacts += m.count;
    }
  }
  stats_.manifolds = static_cast<int>(manifolds_.size());
}

namespace {

// Per-contact data computed once per step and reused by every solver pass.
struct ContactPoint {
  Vec2 rA, rB;
  double normalMass = 0.0;
  double tangentMass = 0.0;
  double target = 0.0;    // desired normal velocity after impact (restitution)
  double normalImpulse = 0.0;
  double tangentImpulse = 0.0;
};

struct Constraint {
  Body* a;
  Body* b;
  Vec2 normal;
  Vec2 tangent;
  double friction;
  int count;
  ContactPoint points[2];
};

double effectiveMass(const Body& a, const Body& b, Vec2 rA, Vec2 rB, Vec2 dir) {
  const double rnA = cross(rA, dir);
  const double rnB = cross(rB, dir);
  const double k = a.invMass + b.invMass + a.invInertia * rnA * rnA + b.invInertia * rnB * rnB;
  return k > 0.0 ? 1.0 / k : 0.0;
}

void applyImpulse(Constraint& c, const ContactPoint& p, Vec2 impulse) {
  c.a->velocity -= impulse * c.a->invMass;
  c.a->angularVelocity -= c.a->invInertia * cross(p.rA, impulse);
  c.b->velocity += impulse * c.b->invMass;
  c.b->angularVelocity += c.b->invInertia * cross(p.rB, impulse);
}

Vec2 relativeVelocity(const Constraint& c, const ContactPoint& p) {
  return c.b->velocity + cross(c.b->angularVelocity, p.rB) - c.a->velocity - cross(c.a->angularVelocity, p.rA);
}

}  // namespace

void World::solveVelocities() {
  std::vector<Constraint> constraints;
  constraints.reserve(manifolds_.size());
  for (const Manifold& m : manifolds_) {
    Constraint c;
    c.a = &body(m.a);
    c.b = &body(m.b);
    c.normal = m.normal;
    c.tangent = Vec2(m.normal.y, -m.normal.x);
    c.friction = std::sqrt(c.a->friction * c.b->friction);
    const double e = std::min(c.a->restitution, c.b->restitution);
    c.count = m.count;
    for (int i = 0; i < m.count; ++i) {
      ContactPoint& p = c.points[i];
      p.rA = m.contacts[i].point - c.a->position;
      p.rB = m.contacts[i].point - c.b->position;
      p.normalMass = effectiveMass(*c.a, *c.b, p.rA, p.rB, c.normal);
      p.tangentMass = effectiveMass(*c.a, *c.b, p.rA, p.rB, c.tangent);
      const double vn = dot(relativeVelocity(c, p), c.normal);
      p.target = vn < -settings.restitutionThreshold ? -e * vn : 0.0;
    }
    constraints.push_back(c);
  }

  for (int it = 0; it < settings.iterations; ++it) {
    for (Constraint& c : constraints) {
      for (int i = 0; i < c.count; ++i) {
        ContactPoint& p = c.points[i];

        // Friction first: the normal constraint matters more and runs last.
        const double vt = dot(relativeVelocity(c, p), c.tangent);
        double lambdaT = -p.tangentMass * vt;
        const double maxFriction = c.friction * p.normalImpulse;
        const double newT = clampValue(p.tangentImpulse + lambdaT, -maxFriction, maxFriction);
        lambdaT = newT - p.tangentImpulse;
        p.tangentImpulse = newT;
        applyImpulse(c, p, c.tangent * lambdaT);

        const double vn = dot(relativeVelocity(c, p), c.normal);
        double lambdaN = p.normalMass * (p.target - vn);
        const double newN = std::max(p.normalImpulse + lambdaN, 0.0);
        lambdaN = newN - p.normalImpulse;
        p.normalImpulse = newN;
        applyImpulse(c, p, c.normal * lambdaN);
      }
    }
  }
}

void World::integratePositions() {
  const double dt = settings.dt;
  for (Body& b : bodies_) {
    if (!b.isDynamic()) {
      b.force = {0, 0};
      b.torque = 0.0;
      continue;
    }
    b.position += b.velocity * dt;
    b.setAngle(b.angle + b.angularVelocity * dt);
    b.force = {0, 0};
    b.torque = 0.0;
  }
}

void World::correctPositions() {
  // Push overlapping bodies apart along the normal without adding velocity.
  for (const Manifold& m : manifolds_) {
    Body& a = body(m.a);
    Body& b = body(m.b);
    const double invSum = a.invMass + b.invMass;
    if (invSum <= 0.0) continue;
    double deepest = 0.0;
    for (int i = 0; i < m.count; ++i) deepest = std::max(deepest, m.contacts[i].penetration);
    const double amount = std::max(deepest - settings.slop, 0.0) / invSum * settings.correction;
    a.position -= m.normal * (amount * a.invMass);
    b.position += m.normal * (amount * b.invMass);
  }
}

double World::kineticEnergy() const {
  double e = 0.0;
  for (const Body& b : bodies_) e += b.kineticEnergy();
  return e;
}

double World::potentialEnergy() const {
  double e = 0.0;
  for (const Body& b : bodies_) {
    if (b.isDynamic()) e += b.potentialEnergy(settings.gravity);
  }
  return e;
}

Vec2 World::momentum() const {
  Vec2 p{0, 0};
  for (const Body& b : bodies_) p += b.momentum();
  return p;
}

std::uint64_t World::checksum() const {
  std::uint64_t h = 1469598103934665603ULL;  // FNV-1a
  auto mix = [&h](double v) {
    std::uint64_t bits;
    std::memcpy(&bits, &v, sizeof bits);
    for (int i = 0; i < 8; ++i) {
      h ^= (bits >> (8 * i)) & 0xFF;
      h *= 1099511628211ULL;
    }
  };
  for (const Body& b : bodies_) {
    mix(b.position.x);
    mix(b.position.y);
    mix(b.angle);
    mix(b.velocity.x);
    mix(b.velocity.y);
    mix(b.angularVelocity);
  }
  return h;
}

}  // namespace orbit
