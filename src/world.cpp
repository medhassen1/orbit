#include "world.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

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
  ++stepCount_;
}

void World::integrateForces() {
  const double dt = settings.dt;
  for (Body& b : bodies_) {
    if (!b.isDynamic()) continue;
    // Semi-implicit Euler: velocities first, using the new velocity for positions.
    b.velocity += (settings.gravity + b.force * b.invMass) * dt;
    b.angularVelocity += b.torque * b.invInertia * dt;
    // Implicit damping v / (1 + c dt) stays stable for any coefficient.
    b.velocity = b.velocity / (1.0 + b.linearDamping * dt);
    b.angularVelocity = b.angularVelocity / (1.0 + b.angularDamping * dt);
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
  Vec2 worldPoint;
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

void warmStartConstraint(Constraint& c, const Manifold& m, const std::map<std::pair<int, int>, CachedManifold>& cache,
                         double matchDistance) {
  const auto it = cache.find(std::make_pair(m.a, m.b));
  if (it == cache.end()) return;
  const CachedManifold& old = it->second;
  const double matchDistSq = matchDistance * matchDistance;
  bool used[2] = {false, false};
  for (int i = 0; i < c.count; ++i) {
    ContactPoint& p = c.points[i];
    int best = -1;
    double bestDist = matchDistSq;
    for (int j = 0; j < old.count; ++j) {
      if (used[j]) continue;
      const double d = distanceSq(p.worldPoint, old.points[j].point);
      if (d <= bestDist) {
        bestDist = d;
        best = j;
      }
    }
    if (best < 0) continue;
    used[best] = true;
    p.normalImpulse = old.points[best].normalImpulse;
    p.tangentImpulse = old.points[best].tangentImpulse;
    applyImpulse(c, p, c.normal * p.normalImpulse + c.tangent * p.tangentImpulse);
  }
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
    const double e = std::max(c.a->restitution, c.b->restitution);  // the bouncier surface wins
    c.count = m.count;
    for (int i = 0; i < m.count; ++i) {
      ContactPoint& p = c.points[i];
      p.worldPoint = m.contacts[i].point;
      p.rA = m.contacts[i].point - c.a->position;
      p.rB = m.contacts[i].point - c.b->position;
      p.normalMass = effectiveMass(*c.a, *c.b, p.rA, p.rB, c.normal);
      p.tangentMass = effectiveMass(*c.a, *c.b, p.rA, p.rB, c.tangent);
      const double vn = dot(relativeVelocity(c, p), c.normal);
      const double bounce = vn < -settings.restitutionThreshold ? -e * vn : 0.0;
      // Baumgarte: turn leftover overlap into a bounded separating velocity.
      const double push = std::min(settings.baumgarte / settings.dt * std::max(m.contacts[i].penetration - settings.slop, 0.0),
                                   settings.maxPushVelocity);
      const double pen = m.contacts[i].penetration;
      if (bounce > 0.0) p.target = std::max(bounce, push);
      else if (pen < 0.0) p.target = pen / settings.dt;  // speculative: may close the gap, not cross it
      else p.target = push;
    }
    if (settings.warmStarting) warmStartConstraint(c, m, cache_, settings.warmStartDistance);
    constraints.push_back(c);
  }

  // Solve the highest contacts first. Weight travels downwards through a
  // stack, so a top-down sweep converges in far fewer passes than bottom-up.
  const Vec2 up = normalized(-settings.gravity);
  if (up != Vec2(0, 0)) {
    std::vector<std::pair<double, std::size_t>> order;
    order.reserve(constraints.size());
    for (std::size_t i = 0; i < constraints.size(); ++i) {
      double height = -std::numeric_limits<double>::max();
      for (int k = 0; k < constraints[i].count; ++k) height = std::max(height, dot(constraints[i].points[k].worldPoint, up));
      order.emplace_back(-height, i);  // ascending on -height = descending height
    }
    std::sort(order.begin(), order.end());
    std::vector<Constraint> sorted;
    sorted.reserve(constraints.size());
    for (const auto& o : order) sorted.push_back(constraints[o.second]);
    constraints.swap(sorted);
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

  // Remember the accumulated impulses so the next step can start from them.
  cache_.clear();
  for (const Constraint& c : constraints) {
    CachedManifold cm;
    cm.count = c.count;
    for (int i = 0; i < c.count; ++i) {
      cm.points[i] = {c.points[i].worldPoint, c.points[i].normalImpulse, c.points[i].tangentImpulse};
    }
    cache_[std::make_pair(c.a->id, c.b->id)] = cm;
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
