#pragma once

#include <cstdint>
#include <map>
#include <utility>
#include <vector>

#include "body.h"
#include "collision.h"

namespace orbit {

struct WorldSettings {
  Vec2 gravity{0.0, -9.81};
  double dt = 1.0 / 60.0;
  int iterations = 20;           // sequential-impulse passes per step
  double slop = 0.005;           // penetration tolerated before correction
  double baumgarte = 0.2;        // fraction of overlap removed per step via velocity
  double maxPushVelocity = 3.0;  // cap on the separating velocity from that correction
  double restitutionThreshold = 1.0;  // impacts slower than this do not bounce
  bool warmStarting = true;           // reuse last step's contact impulses
  double warmStartDistance = 0.05;    // max drift for matching a contact to last step's
};

// Impulses solved for one contact point last step, kept for warm starting.
struct CachedContact {
  Vec2 point;
  double normalImpulse = 0.0;
  double tangentImpulse = 0.0;
};

struct CachedManifold {
  int count = 0;
  CachedContact points[2];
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

  std::map<std::pair<int, int>, CachedManifold> cache_;  // ordered map keeps runs deterministic

  void integrateForces();
  void detectCollisions();
  void solveVelocities();
  void integratePositions();
};

}  // namespace orbit
