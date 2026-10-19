#pragma once

#include <cstdint>
#include <vector>

#include "body.h"
#include "collision.h"

namespace orbit {

struct WorldSettings {
  Vec2 gravity{0.0, -9.81};
  double dt = 1.0 / 60.0;
  int iterations = 20;           // sequential-impulse passes per step
  double slop = 0.005;           // penetration tolerated before correction
  double correction = 0.4;       // fraction of penetration removed per step
  double restitutionThreshold = 1.0;  // impacts slower than this do not bounce
};

struct StepStats {
  int pairs = 0;     // broadphase candidates
  int manifolds = 0; // overlapping pairs
  int contacts = 0;  // contact points
};

class World {
 public:
  WorldSettings settings;

  // Adds a body and returns its id (its index).
  int addBody(Body body);
  int addBody(const Shape& shape, const BodyDef& def) { return addBody(Body::create(shape, def)); }

  Body& body(int id) { return bodies_[static_cast<std::size_t>(id)]; }
  const Body& body(int id) const { return bodies_[static_cast<std::size_t>(id)]; }
  std::vector<Body>& bodies() { return bodies_; }
  const std::vector<Body>& bodies() const { return bodies_; }

  // Advances the simulation by settings.dt.
  void step();

  const std::vector<Manifold>& manifolds() const { return manifolds_; }
  const StepStats& stats() const { return stats_; }
  long stepCount() const { return stepCount_; }
  double time() const { return static_cast<double>(stepCount_) * settings.dt; }

  double kineticEnergy() const;
  double potentialEnergy() const;
  double totalEnergy() const { return kineticEnergy() + potentialEnergy(); }
  Vec2 momentum() const;

  // Hash of every body's position, angle and velocity bit pattern. Equal
  // checksums mean bit-identical states.
  std::uint64_t checksum() const;

 private:
  std::vector<Body> bodies_;
  std::vector<Manifold> manifolds_;
  StepStats stats_;
  long stepCount_ = 0;

  void integrateForces();
  void detectCollisions();
  void solveVelocities();
  void integratePositions();
  void correctPositions();
};

}  // namespace orbit
