#include "world.h"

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
