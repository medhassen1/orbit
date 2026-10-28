#include "world.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <optional>
#include <stdexcept>

#include "broadphase.h"
#include "toi.h"

namespace orbit {

int World::addBody(Body body) {
  body.id = static_cast<int>(bodies_.size());
  bodies_.push_back(std::move(body));
  return bodies_.back().id;
}

int World::addJoint(JointDef def) {
  const int n = static_cast<int>(bodies_.size());
  if (def.a < 0 || def.a >= n || def.b < 0 || def.b >= n) throw std::invalid_argument("joint refers to an unknown body");
  if (def.a == def.b) throw std::invalid_argument("a joint needs two different bodies");
  const Vec2 axis = normalized(def.localAxisA);
  def.localAxisA = axis == Vec2(0, 0) ? Vec2(1, 0) : axis;
  const int id = static_cast<int>(joints_.size());
  joints_.emplace_back(id, def);
  if (!def.collideConnected) jointPairs_.insert(std::make_pair(std::min(def.a, def.b), std::max(def.a, def.b)));
  return id;
}

void World::step() {
  timings_ = StepTimings{};
  events_.clear();
  contactEvents_.clear();
  reportAccum_.clear();
  const int n = std::max(1, settings.substeps);
  if (n == 1) {
    stepOnce();
  } else {
    // Every internal quantity reads settings.dt, so shrink it for the substeps and restore it after.
    struct Restore {
      double& dt;
      double saved;
      ~Restore() { dt = saved; }
    } restore{settings.dt, settings.dt};
    settings.dt = restore.saved / n;
    int ccdBodies = 0, ccdHits = 0;
    for (int i = 0; i < n; ++i) {
      stepOnce();
      ccdBodies += stats_.ccdBodies;
      ccdHits += stats_.ccdHits;
    }
    stats_.ccdBodies = ccdBodies;
    stats_.ccdHits = ccdHits;
  }
  contactReports_.clear();
  for (const auto& entry : reportAccum_) contactReports_.push_back(entry.second);
  ++stepCount_;
}

namespace {

double ringArea(const std::vector<Body>& bodies, const std::vector<int>& ring) {
  double twice = 0.0;
  for (std::size_t i = 0; i < ring.size(); ++i) {
    const Vec2 p = bodies[static_cast<std::size_t>(ring[i])].position;
    const Vec2 q = bodies[static_cast<std::size_t>(ring[(i + 1) % ring.size()])].position;
    twice += cross(p, q);
  }
  return 0.5 * twice;
}

}  // namespace

int World::addPressureBody(std::vector<int> ring, double pressure) {
  if (ring.size() < 3) throw std::invalid_argument("a pressure body needs at least three particles");
  for (int id : ring) {
    if (id < 0 || id >= static_cast<int>(bodies_.size())) throw std::invalid_argument("pressure body refers to an unknown body");
  }
  if (!(pressure >= 0.0)) throw std::invalid_argument("pressure must not be negative");
  double area = ringArea(bodies_, ring);
  if (area < 0.0) {
    std::reverse(ring.begin(), ring.end());
    area = -area;
  }
  if (!(area > 0.0)) throw std::invalid_argument("a pressure body's particles enclose no area");
  PressureBody pb;
  pb.ring = std::move(ring);
  pb.pressure = pressure;
  pb.restArea = area;
  pressureBodies_.push_back(std::move(pb));
  return static_cast<int>(pressureBodies_.size()) - 1;
}

double World::pressureArea(int id) const { return ringArea(bodies_, pressureBodies_[static_cast<std::size_t>(id)].ring); }

void World::applyPressure() {
  for (const PressureBody& pb : pressureBodies_) {
    // A ring that is entirely asleep stays asleep.
    bool anyAwake = false;
    for (int id : pb.ring) anyAwake = anyAwake || body(id).awake;
    if (!anyAwake) continue;
    // Ideal gas: pressure scales with rest area over current area (clamped so a collapsed ring cannot blow up).
    const double area = std::max(ringArea(bodies_, pb.ring), 0.1 * pb.restArea);
    const double p = pb.pressure * pb.restArea / area;
    const std::size_t n = pb.ring.size();
    for (std::size_t i = 0; i < n; ++i) {
      Body& a = body(pb.ring[i]);
      Body& b = body(pb.ring[(i + 1) % n]);
      const Vec2 edge = b.position - a.position;
      // The edge's outward normal scaled by its length is (edge.y, -edge.x) for a counter-clockwise ring.
      const Vec2 push = Vec2(edge.y, -edge.x) * (0.5 * p);
      a.force += push;
      b.force += push;
    }
  }
}

void World::applyForce(int id, Vec2 force) {
  Body& b = body(id);
  if (!b.isDynamic()) return;
  wake(id);
  b.applyForce(force);
}

void World::applyForceAt(int id, Vec2 force, Vec2 worldPoint) {
  Body& b = body(id);
  if (!b.isDynamic()) return;
  wake(id);
  b.applyForceAt(force, worldPoint);
}

void World::applyTorque(int id, double torque) {
  Body& b = body(id);
  if (!b.isDynamic()) return;
  wake(id);
  b.applyTorque(torque);
}

void World::applyImpulse(int id, Vec2 impulse) { applyImpulseAt(id, impulse, body(id).position); }

void World::applyImpulseAt(int id, Vec2 impulse, Vec2 worldPoint) {
  Body& b = body(id);
  if (!b.isDynamic()) return;
  wake(id);
  b.applyImpulseAt(impulse, worldPoint);
}

void World::applyAngularImpulse(int id, double impulse) {
  Body& b = body(id);
  if (!b.isDynamic()) return;
  wake(id);
  b.angularVelocity += b.invInertia * impulse;
}

void World::setVelocity(int id, Vec2 velocity, double angularVelocity) {
  Body& b = body(id);
  if (b.isStatic) return;
  if (b.isDynamic()) wake(id);
  b.velocity = velocity;
  b.angularVelocity = b.fixedRotation ? 0.0 : angularVelocity;
}

namespace {

// Adds the time between construction and destruction to a counter, but only when profiling is on.
class PhaseTimer {
 public:
  PhaseTimer(bool enabled, double& sink) : enabled_(enabled), sink_(sink) {
    if (enabled_) start_ = std::chrono::steady_clock::now();
  }
  ~PhaseTimer() {
    if (enabled_) sink_ += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start_).count();
  }
  PhaseTimer(const PhaseTimer&) = delete;
  PhaseTimer& operator=(const PhaseTimer&) = delete;

 private:
  bool enabled_;
  double& sink_;
  std::chrono::steady_clock::time_point start_;
};

}  // namespace

void World::stepOnce() {
  const bool prof = settings.profile;
  { PhaseTimer t(prof, timings_.pressure); applyPressure(); }
  { PhaseTimer t(prof, timings_.forces); integrateForces(); }
  { PhaseTimer t(prof, timings_.collide); detectCollisions(); }
  solveVelocities();  // times its own preparation and passes
  std::vector<double> fraction(bodies_.size(), 1.0);
  if (settings.continuous) { PhaseTimer t(prof, timings_.sweep); findTimesOfImpact(fraction); }
  { PhaseTimer t(prof, timings_.integrate); integratePositions(fraction); }
  if (settings.relaxIterations > 0) { PhaseTimer t(prof, timings_.relax); relaxContacts(); }
  if (settings.recordContactEvents) { PhaseTimer t(prof, timings_.events); emitContactEvents(); }
  { PhaseTimer t(prof, timings_.cache); storeContactCache(); }
  { PhaseTimer t(prof, timings_.joints); correctJointPositions(); }
  { PhaseTimer t(prof, timings_.sleeping); updateSleeping(); }
  constraints_.clear();  // the rows hold pointers into bodies_, so never leave them behind
  simTime_ += settings.dt;
}

void World::integrateForces() {
  const double dt = settings.dt;
  for (Body& b : bodies_) {
    if (b.kinematic && b.hasDrive) {
      // Aim the velocity so that the body lands exactly on its scripted path at the end of the step.
      b.velocity = (b.drive.positionAt(simTime_ + dt) - b.position) / dt;
      b.angularVelocity = (b.drive.angleAt(simTime_ + dt) - b.angle) / dt;
    }
    if (!b.isDynamic()) continue;
    if (!b.awake) {
      // A push on a sleeping body wakes it; otherwise it stays frozen.
      if (b.force == Vec2(0, 0) && b.torque == 0.0) continue;
      wake(b.id);
    }
    // Semi-implicit Euler: velocities first, using the new velocity for positions.
    b.velocity += (settings.gravity * b.gravityScale + b.force * b.invMass) * dt;
    b.angularVelocity += b.torque * b.invInertia * dt;
    if (b.walks) {
      const double most = b.walkAccel * dt;
      b.velocity.x += clampValue(b.walkSpeed - b.velocity.x, -most, most);
    }
    // Implicit damping v / (1 + c dt) stays stable for any coefficient.
    b.velocity = b.velocity / (1.0 + b.linearDamping * dt);
    b.angularVelocity = b.angularVelocity / (1.0 + b.angularDamping * dt);
  }
}

void World::detectCollisions() {
  manifolds_.clear();
  const std::vector<BodyPair> pairs = findPairs(bodies_, broadphase_);
  stats_ = StepStats{};
  stats_.pairs = static_cast<int>(pairs.size());
  std::set<std::pair<int, int>> overlaps;
  std::vector<Manifold> found;
  for (const BodyPair& p : pairs) {
    if (jointPairs_.count(p) != 0) continue;  // jointed bodies ignore each other
    Body& a = body(p.first);
    Body& b = body(p.second);
    collideBodies(a, b, found);
    if (found.empty()) continue;
    if (a.sensor || b.sensor) {
      // Sensors only report true overlap, not the speculative margin.
      bool inside = false;
      for (const Manifold& m : found) {
        for (int i = 0; i < m.count; ++i) inside = inside || m.contacts[i].penetration > 0.0;
      }
      if (inside) overlaps.insert(a.sensor ? std::make_pair(a.id, b.id) : std::make_pair(b.id, a.id));
      continue;
    }
    // Something awake touching a sleeper wakes the sleeper's whole island.
    if (!a.awake) wake(a.id);
    if (!b.awake) wake(b.id);
    for (const Manifold& m : found) {
      manifolds_.push_back(m);
      stats_.contacts += m.count;
    }
  }
  stats_.manifolds = static_cast<int>(manifolds_.size());
  emitSensorEvents(overlaps);
}

std::vector<int> World::sensorOverlaps(int sensor) const {
  std::vector<int> out;
  for (const auto& pr : sensorOverlaps_) {
    if (pr.first == sensor) out.push_back(pr.second);
  }
  return out;
}

namespace {

bool takesPart(const Body& b) { return (b.isDynamic() && b.awake) || b.isMovingKinematic(); }

}  // namespace

// Compares this substep's solid contacts with the pairs that were touching before.
// A pair touches once the solver pushes on it or a point overlaps (a speculative
// contact stops a fast body exactly at the surface, so overlap alone would miss
// the impact), and keeps touching until the solver lets go and the gap has opened
// by a quarter of the speculative margin, so a pair resting at the edge of
// contact does not flicker. A pair that vanishes because its bodies fell asleep
// is still touching; only a pair that is simulated and apart has ended.
void World::emitContactEvents() {
  auto emit = [this](ContactEvent::Kind kind, std::pair<int, int> key, Vec2 point, Vec2 normal, double speed, double impulse) {
    ContactEvent e;
    e.kind = kind;
    e.step = stepCount_;
    e.a = key.first;
    e.b = key.second;
    e.point = point;
    e.normal = normal;
    e.impactSpeed = speed;
    e.normalImpulse = impulse;
    contactEvents_.push_back(e);
    contactEventLog_.push_back(e);
    if (onContactEvent) onContactEvent(e);
  };
  // A compound pair has one constraint per touching pair of parts; judge the bodies as a whole.
  struct PairState {
    double deepest = -std::numeric_limits<double>::max();
    double normalImpulse = 0.0, tangentImpulse = 0.0, speed = 0.0;
    Vec2 pointSum{0, 0};
    int pointCount = 0;
    Vec2 normal{0, 0};
    int points = 0;
  };
  std::map<std::pair<int, int>, PairState> pairs;
  for (const Constraint& c : constraints_) {
    const std::pair<int, int> key(std::min(c.a->id, c.b->id), std::max(c.a->id, c.b->id));
    PairState& st = pairs[key];
    for (int i = 0; i < c.count; ++i) {
      const ContactPoint& p = c.points[i];
      st.deepest = std::max(st.deepest, -p.gap);
      st.normalImpulse += p.normalImpulse;
      st.tangentImpulse += std::fabs(p.tangentImpulse);
      st.speed = std::max(st.speed, p.approachSpeed);
      st.pointSum += p.worldPoint;
      ++st.pointCount;
    }
    st.normal = c.normal;
    st.points += c.count;
  }
  std::set<std::pair<int, int>> present;
  for (const auto& entry : pairs) {
    const std::pair<int, int>& key = entry.first;
    const PairState& st = entry.second;
    present.insert(key);
    const Vec2 point = st.pointSum / static_cast<double>(std::max(1, st.pointCount));

    ContactReport& r = reportAccum_[key];
    r.a = key.first;
    r.b = key.second;
    r.point = point;
    r.normal = st.normal;
    r.normalImpulse += st.normalImpulse;
    r.tangentImpulse += st.tangentImpulse;
    r.points = st.points;

    const bool was = touching_.count(key) != 0;
    const bool pushing = st.normalImpulse > 1e-9 || st.deepest > 0.0;
    if (!was && pushing) {
      touching_.insert(key);
      emit(ContactEvent::Kind::Begin, key, point, st.normal, st.speed, st.normalImpulse);
    } else if (was && !pushing && st.deepest <= -0.25 * kContactMargin) {
      touching_.erase(key);
      emit(ContactEvent::Kind::End, key, point, st.normal, 0.0, 0.0);
    } else if (was && settings.reportContactStay) {
      emit(ContactEvent::Kind::Stay, key, point, st.normal, 0.0, st.normalImpulse);
    }
  }
  for (auto it = touching_.begin(); it != touching_.end();) {
    if (present.count(*it) == 0 && (takesPart(body(it->first)) || takesPart(body(it->second)))) {
      emit(ContactEvent::Kind::End, *it, Vec2(0, 0), Vec2(0, 0), 0.0, 0.0);
      it = touching_.erase(it);
    } else {
      ++it;
    }
  }
}

void World::emitSensorEvents(const std::set<std::pair<int, int>>& current) {
  auto emit = [this](SensorEvent::Kind kind, const std::pair<int, int>& pr) {
    SensorEvent e;
    e.kind = kind;
    e.step = stepCount_;
    e.sensor = pr.first;
    e.other = pr.second;
    events_.push_back(e);
    eventLog_.push_back(e);
    if (onSensorEvent) onSensorEvent(e);
  };
  for (const auto& pr : current) {
    if (sensorOverlaps_.count(pr) == 0) emit(SensorEvent::Kind::Begin, pr);
  }
  for (const auto& pr : sensorOverlaps_) {
    if (current.count(pr) == 0) emit(SensorEvent::Kind::End, pr);
  }
  sensorOverlaps_ = current;
}

namespace {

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

void warmStartConstraint(Constraint& c, const Manifold& m, const std::vector<std::pair<ManifoldKey, CachedManifold>>& cache,
                         double matchDistance, double scale) {
  const ManifoldKey key{m.a, m.b, m.fixtureA, m.fixtureB};
  const auto it = std::lower_bound(cache.begin(), cache.end(), key,
                                   [](const std::pair<ManifoldKey, CachedManifold>& entry, const ManifoldKey& k) { return entry.first < k; });
  if (it == cache.end() || it->first != key) return;
  const CachedManifold& old = it->second;
  const double matchDistSq = matchDistance * matchDistance;
  bool used[2] = {false, false};
  int match[2] = {-1, -1};
  // Same feature id first: a box that slid a little still has the same corner touching.
  for (int i = 0; i < c.count; ++i) {
    for (int j = 0; j < old.count; ++j) {
      if (used[j] || old.points[j].id != c.points[i].id) continue;
      if (c.points[i].id == 0) continue;  // circles and old-style contacts carry no feature id
      match[i] = j;
      used[j] = true;
      break;
    }
  }
  // Then nearest point for anything left over.
  for (int i = 0; i < c.count; ++i) {
    if (match[i] >= 0) continue;
    int best = -1;
    double bestDist = matchDistSq;
    for (int j = 0; j < old.count; ++j) {
      if (used[j]) continue;
      const double d = distanceSq(c.points[i].worldPoint, old.points[j].point);
      if (d <= bestDist) {
        bestDist = d;
        best = j;
      }
    }
    if (best >= 0) {
      match[i] = best;
      used[best] = true;
    }
  }
  for (int i = 0; i < c.count; ++i) {
    if (match[i] < 0) continue;
    ContactPoint& p = c.points[i];
    p.normalImpulse = old.points[match[i]].normalImpulse * scale;
    p.tangentImpulse = old.points[match[i]].tangentImpulse * scale;
    applyImpulse(c, p, c.normal * p.normalImpulse + c.tangent * p.tangentImpulse);
  }
}

// Builds the 2x2 effective mass matrix of a two-point contact. When the two rows
// are nearly parallel (K close to singular) the block is skipped and the points
// are solved one at a time, which is stable in that case.
void prepareBlock(Constraint& c) {
  const Body& A = *c.a;
  const Body& B = *c.b;
  const ContactPoint& p0 = c.points[0];
  const ContactPoint& p1 = c.points[1];
  const double rn1A = cross(p0.rA, c.normal), rn1B = cross(p0.rB, c.normal);
  const double rn2A = cross(p1.rA, c.normal), rn2B = cross(p1.rB, c.normal);
  const double mass = A.invMass + B.invMass;
  c.k11 = mass + A.invInertia * rn1A * rn1A + B.invInertia * rn1B * rn1B;
  c.k22 = mass + A.invInertia * rn2A * rn2A + B.invInertia * rn2B * rn2B;
  c.k12 = mass + A.invInertia * rn1A * rn2A + B.invInertia * rn1B * rn2B;
  const double det = c.k11 * c.k22 - c.k12 * c.k12;
  constexpr double kMaxConditionNumber = 1000.0;
  if (c.k11 * c.k11 < kMaxConditionNumber * det) {
    const double invDet = 1.0 / det;
    c.inv11 = c.k22 * invDet;
    c.inv22 = c.k11 * invDet;
    c.inv12 = -c.k12 * invDet;
    c.block = true;
  }
}

// Solves both normal rows of a face contact at once. Each row needs a
// non-negative impulse that leaves its normal velocity at or above its target,
// with complementarity (an impulse is only applied while the row is active).
// With two rows there are four cases: both active, either one alone, or neither.
double solveNormalBlock(Constraint& c) {
  ContactPoint& p0 = c.points[0];
  ContactPoint& p1 = c.points[1];
  const double a0 = p0.normalImpulse, a1 = p1.normalImpulse;
  // Excess velocity over the target, with the effect of the impulses already applied removed.
  const double b0 = dot(relativeVelocity(c, p0), c.normal) - p0.target - (c.k11 * a0 + c.k12 * a1);
  const double b1 = dot(relativeVelocity(c, p1), c.normal) - p1.target - (c.k12 * a0 + c.k22 * a1);

  double x0 = -(c.inv11 * b0 + c.inv12 * b1);
  double x1 = -(c.inv12 * b0 + c.inv22 * b1);
  if (!(x0 >= 0.0 && x1 >= 0.0)) {
    x0 = -b0 / c.k11;  // only row 0 active
    x1 = 0.0;
    if (!(x0 >= 0.0 && c.k12 * x0 + b1 >= 0.0)) {
      x0 = 0.0;  // only row 1 active
      x1 = -b1 / c.k22;
      if (!(x1 >= 0.0 && c.k12 * x1 + b0 >= 0.0)) {
        x0 = 0.0;  // neither active
        x1 = 0.0;
        if (!(b0 >= 0.0 && b1 >= 0.0)) return 0.0;  // no consistent case: leave the impulses alone
      }
    }
  }
  applyImpulse(c, p0, c.normal * (x0 - a0));
  applyImpulse(c, p1, c.normal * (x1 - a1));
  p0.normalImpulse = x0;
  p1.normalImpulse = x1;
  return std::max(std::fabs(x0 - a0), std::fabs(x1 - a1));
}

// Resolves single-point impacts one at a time, strongest first. Each impact swaps
// momentum with the bodies it touches, so the next contact in a row of touching
// bodies starts approaching and is handled in turn: the impact travels down the
// row instead of being shared out between every body at once.
void resolveSequentialImpacts(std::vector<Constraint>& constraints, double threshold) {
  std::size_t points = 0;
  for (const Constraint& c : constraints) points += static_cast<std::size_t>(c.count);
  const std::size_t maxRounds = 8 * points + 16;
  for (std::size_t round = 0; round < maxRounds; ++round) {
    Constraint* best = nullptr;
    double bestApproach = -threshold;
    for (Constraint& c : constraints) {
      if (c.count != 1 || c.restitution <= 0.0) continue;
      const ContactPoint& p = c.points[0];
      const double approach = dot(relativeVelocity(c, p), c.normal) + p.gravityShift;
      if (approach < bestApproach) {
        bestApproach = approach;
        best = &c;
      }
    }
    if (best == nullptr) return;
    ContactPoint& p = best->points[0];
    const double vn = dot(relativeVelocity(*best, p), best->normal);
    const double j = p.normalMass * (-best->restitution * bestApproach - vn);
    if (j <= 0.0) return;
    applyImpulse(*best, p, best->normal * j);
    p.bouncing = true;  // so its impulse is not replayed next step
  }
}

// One Gauss-Seidel pass over every contact: friction first, then the normal
// rows. Returns the largest impulse change, which is near zero once converged.
double solveContactPass(std::vector<Constraint>& constraints) {
  double residual = 0.0;
  for (Constraint& c : constraints) {
    // Friction first: the normal constraint matters more and runs last.
    for (int i = 0; i < c.count; ++i) {
      ContactPoint& p = c.points[i];
      const double vt = dot(relativeVelocity(c, p), c.tangent);
      double lambdaT = -p.tangentMass * vt;
      const double maxFriction = c.friction * p.normalImpulse;
      const double newT = clampValue(p.tangentImpulse + lambdaT, -maxFriction, maxFriction);
      lambdaT = newT - p.tangentImpulse;
      p.tangentImpulse = newT;
      applyImpulse(c, p, c.tangent * lambdaT);
      residual = std::max(residual, std::fabs(lambdaT));
    }
    if (c.block) {
      residual = std::max(residual, solveNormalBlock(c));
      continue;
    }
    for (int i = 0; i < c.count; ++i) {
      ContactPoint& p = c.points[i];
      const double vn = dot(relativeVelocity(c, p), c.normal);
      double lambdaN = p.massScale * p.normalMass * (p.target - vn) - p.impulseScale * p.normalImpulse;
      const double newN = std::max(p.normalImpulse + lambdaN, 0.0);
      lambdaN = newN - p.normalImpulse;
      p.normalImpulse = newN;
      applyImpulse(c, p, c.normal * lambdaN);
      residual = std::max(residual, std::fabs(lambdaN));
    }
  }
  return residual;
}

}  // namespace

void World::solveVelocities() {
  std::optional<PhaseTimer> prepareTimer;
  prepareTimer.emplace(settings.profile, timings_.prepare);
  std::vector<Constraint>& constraints = constraints_;
  constraints.clear();
  constraints.reserve(manifolds_.size());

  for (const Manifold& m : manifolds_) {
    Constraint c;
    c.a = &body(m.a);
    c.b = &body(m.b);
    c.fixtureA = m.fixtureA;
    c.fixtureB = m.fixtureB;
    c.normal = m.normal;
    c.tangent = Vec2(m.normal.y, -m.normal.x);
    c.friction = m.friction;
    const double e = m.restitution;  // the bouncier surface wins
    c.restitution = e;
    c.count = m.count;
    for (int i = 0; i < m.count; ++i) {
      ContactPoint& p = c.points[i];
      p.worldPoint = m.contacts[i].point;
      p.id = m.contacts[i].id;
      p.rA = m.contacts[i].point - c.a->position;
      p.rB = m.contacts[i].point - c.b->position;
      p.normalMass = effectiveMass(*c.a, *c.b, p.rA, p.rB, c.normal);
      p.tangentMass = effectiveMass(*c.a, *c.b, p.rA, p.rB, c.tangent);
      const double vn = dot(relativeVelocity(c, p), c.normal);
      // Gravity was already added to the velocities this step, but a body that
      // reaches the surface part way through the step only fell for part of it.
      // Judge the impact by the velocity at the moment of contact, or restitution
      // 1 returns more speed than the body arrived with.
      const Vec2 gravityA = c.a->isDynamic() ? settings.gravity * c.a->gravityScale : Vec2(0, 0);
      const Vec2 gravityB = c.b->isDynamic() ? settings.gravity * c.b->gravityScale : Vec2(0, 0);
      const double gravityDv = settings.dt * dot(gravityB - gravityA, c.normal);
      const double vnBefore = vn - gravityDv;
      double impactFraction = 0.0;  // how far into the step the impact happens
      if (m.contacts[i].penetration < 0.0 && vnBefore < -kEpsilon) {
        impactFraction = std::min(1.0, -m.contacts[i].penetration / (-vnBefore * settings.dt));
      }
      const double vnImpact = vnBefore + gravityDv * impactFraction;
      p.gravityShift = vnImpact - vn;
      p.approachSpeed = std::max(0.0, -vnImpact);
      p.gap = -m.contacts[i].penetration;
      const double bounce = vnImpact < -settings.restitutionThreshold ? -e * vnImpact : 0.0;
      // Baumgarte: turn leftover overlap into a bounded separating velocity.
      const double push = std::min(settings.baumgarte / settings.dt * std::max(m.contacts[i].penetration - settings.slop, 0.0),
                                   settings.maxPushVelocity);
      const double pen = m.contacts[i].penetration;
      p.restTarget = pen < 0.0 ? pen / settings.dt : push;  // speculative: may close the gap, not cross it
      if (settings.contactHertz > 0.0 && pen > 0.0) {
        // Soft contact: treat the overlap as a damped spring instead of a hard
        // constraint. Gentler on tall stacks and big mass ratios, at the cost of some sag.
        const double h = settings.dt;
        const double omega = 2.0 * kPi * settings.contactHertz;
        const double a1 = 2.0 * settings.contactDamping + h * omega;
        const double a2 = h * omega * a1;
        const double a3 = 1.0 / (1.0 + a2);
        p.massScale = a2 * a3;
        p.impulseScale = a3;
        p.restTarget = std::min(omega / a1 * std::max(pen - settings.slop, 0.0), settings.maxPushVelocity);
      }
      const bool sequential = settings.sequentialImpacts && m.count == 1;
      p.bouncing = bounce > 0.0 && !sequential;
      if (p.bouncing) {
        p.target = std::max(bounce, push);
        p.massScale = 1.0;  // an impact is always solved rigidly
        p.impulseScale = 0.0;
      } else {
        p.target = p.restTarget;
      }
    }
    if (settings.blockSolver && settings.contactHertz <= 0.0 && c.count == 2) prepareBlock(c);
    if (settings.warmStarting) warmStartConstraint(c, m, cache_, settings.warmStartDistance, settings.warmStartScale);
    constraints.push_back(c);
  }

  // Solve the highest contacts first. Weight travels downwards through a
  // stack, so a top-down sweep converges in far fewer passes than bottom-up.
  // (Rows must be built, and warm started, in manifold order: warm starting changes the
  // velocities the later rows are prepared from. They are reordered only afterwards.)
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
    // Fill a vector kept from the last step instead of allocating a fresh one: the rows are large.
    std::vector<Constraint>& sorted = constraintScratch_;
    sorted.clear();
    sorted.reserve(constraints.size());
    for (const auto& o : order) sorted.push_back(constraints[o.second]);
    constraints.swap(sorted);
  }

  // With position passes the velocity rows aim for zero relative velocity and the
  // position passes fix the error; without them a velocity bias does both.
  const double velocityBias = settings.jointPositionIterations > 0 ? 0.0 : settings.jointBaumgarte;
  const JointSolverParams jointParams{settings.dt, velocityBias, settings.jointMaxPush, settings.warmStarting};
  for (Joint& j : joints_) j.prepare(bodies_, jointParams);

  if (settings.sequentialImpacts) resolveSequentialImpacts(constraints, settings.restitutionThreshold);

  prepareTimer.reset();
  PhaseTimer solveTimer(settings.profile, timings_.solve);
  int passes = 0;
  double residual = 0.0;
  const bool anythingToSolve = !constraints.empty() || !joints_.empty();
  for (int it = 0; anythingToSolve && it < settings.iterations; ++it) {
    ++passes;
    residual = 0.0;
    for (Joint& j : joints_) j.solve();  // joints first: contacts are the softer requirement
    residual = solveContactPass(constraints);
    // Joint passes do not report a residual, so a world with joints always runs every pass.
    if (settings.solverTolerance > 0.0 && joints_.empty() && residual <= settings.solverTolerance) break;
  }
  stats_.solverIterations = passes;
  stats_.solverResidual = residual;
}

namespace {

Sweep sweepOf(const Body& b, double dt) {
  Sweep s;
  s.position = b.position;
  s.angle = b.angle;
  const bool moving = (b.isDynamic() && b.awake) || b.kinematic;
  s.velocity = moving ? b.velocity : Vec2(0, 0);
  s.angularVelocity = moving ? b.angularVelocity : 0.0;
  s.dt = dt;
  return s;
}

// Box around the whole path of a body during one step.
AABB sweptBounds(const Body& b, const Sweep& s) {
  const AABB now = b.aabb();
  const Vec2 d = s.velocity * s.dt;
  const double spin = std::fabs(s.angularVelocity) * s.dt * b.boundingRadius();
  AABB box(minVec(now.lo, now.lo + d), maxVec(now.hi, now.hi + d));
  return box.expanded(spin);
}

}  // namespace

// Finds, for every body fast enough to skip past thin obstacles, the fraction of
// the step it can travel before touching something. Bullets are swept against
// every body, other fast bodies only against static ones.
void World::findTimesOfImpact(std::vector<double>& fraction) {
  const double dt = settings.dt;
  // The path box of every body, built the first time a fast body needs them and then shared: building
  // them per fast body made a world full of falling bodies quadratic with a large constant.
  std::vector<AABB> pathBoxes;
  auto pathBox = [&](const Body& b) -> const AABB& {
    if (pathBoxes.empty()) {
      pathBoxes.reserve(bodies_.size());
      for (const Body& other : bodies_) pathBoxes.push_back(sweptBounds(other, sweepOf(other, dt)));
    }
    return pathBoxes[static_cast<std::size_t>(b.id)];
  };
  for (Body& a : bodies_) {
    if (!a.isDynamic() || !a.awake || a.sensor) continue;
    if (a.isCompound()) continue;  // a compound is not swept: its parts do not share one rotation centre
    const Sweep sa = sweepOf(a, dt);
    const double travel = length(sa.velocity) * dt + std::fabs(sa.angularVelocity) * dt * a.boundingRadius();
    if (!a.bullet && travel <= settings.ccdThreshold * a.coreRadius()) continue;
    ++stats_.ccdBodies;
    const AABB path = pathBox(a);
    double earliest = 1.0;
    for (const Body& b : bodies_) {
      if (b.id == a.id || b.sensor) continue;
      if (!a.bullet && b.isDynamic()) continue;
      if (!path.overlaps(pathBox(b))) continue;
      if (!shouldCollide(a.filter, b.filter)) continue;
      if (jointPairs_.count(std::make_pair(std::min(a.id, b.id), std::max(a.id, b.id))) != 0) continue;
      const Sweep sb = sweepOf(b, dt);
      if (b.isCompound()) {
        // Only a compound at rest can be swept against, part by part.
        if (sb.velocity != Vec2(0, 0) || sb.angularVelocity != 0.0) continue;
        for (int k = 0; k < b.fixtureCount(); ++k) {
          const Transform xf = b.fixtureTransform(k);
          Sweep part;
          part.position = xf.p;
          part.angle = xf.q.angle();
          part.dt = dt;
          const TimeOfImpact hit = timeOfImpact(a.shape, sa, b.fixtureShape(k), part);
          if (hit.hit) earliest = std::min(earliest, hit.t);
        }
        continue;
      }
      const TimeOfImpact toi = timeOfImpact(a.shape, sa, b.shape, sb);
      if (!toi.hit) continue;
      earliest = std::min(earliest, toi.t);
      // The sweep assumed both bodies keep moving until the moment of impact. If only
      // the bullet stopped there, the other body would carry on through it, so a dynamic
      // partner stops at that moment too.
      if (b.isDynamic()) {
        double& partner = fraction[static_cast<std::size_t>(b.id)];
        partner = std::min(partner, toi.t);
      }
    }
    if (earliest < 1.0) {
      double& mine = fraction[static_cast<std::size_t>(a.id)];
      mine = std::min(mine, earliest);
      ++stats_.ccdHits;
    }
  }
}

// After the positions have moved, the velocities that were chosen to push
// overlapping bodies apart are no longer wanted: left in place they add energy
// and make resting piles jitter. A few more passes aimed at plain "do not
// approach" targets take that velocity back out, using the impulses already
// accumulated so they can be reduced as well as increased.
void World::relaxContacts() {
  const double dt = settings.dt;
  for (Constraint& c : constraints_) {
    for (int i = 0; i < c.count; ++i) {
      ContactPoint& p = c.points[i];
      if (p.bouncing) continue;  // an impact keeps the speed it was given
      const double gapNow = p.gap + dot(relativeVelocity(c, p), c.normal) * dt;
      p.target = gapNow > 0.0 ? -gapNow / dt : 0.0;
      p.massScale = 1.0;
      p.impulseScale = 0.0;
    }
  }
  for (int it = 0; it < settings.relaxIterations; ++it) solveContactPass(constraints_);
}

void World::storeContactCache() {
  // Remember the accumulated impulses so the next step can start from them,
  // except where an impact happened. Those impulses are not a steady support
  // force: replaying them next step would kick the bodies a second time, which
  // makes a row of touching balls gain energy with every step.
  const std::vector<Constraint>& constraints = constraints_;
  std::vector<char> disturbed(bodies_.size(), 0);
  bool anyImpact = false;
  for (const Constraint& c : constraints) {
    for (int i = 0; i < c.count; ++i) {
      if (!c.points[i].bouncing) continue;
      if (c.a->isDynamic()) disturbed[static_cast<std::size_t>(c.a->id)] = 1;
      if (c.b->isDynamic()) disturbed[static_cast<std::size_t>(c.b->id)] = 1;
      anyImpact = true;
    }
  }
  for (bool changed = anyImpact; changed;) {  // the disturbance travels through everything in contact
    changed = false;
    for (const Constraint& c : constraints) {
      const bool ma = c.a->isDynamic() && disturbed[static_cast<std::size_t>(c.a->id)] != 0;
      const bool mb = c.b->isDynamic() && disturbed[static_cast<std::size_t>(c.b->id)] != 0;
      if (ma == mb) continue;
      if (ma && c.b->isDynamic()) {
        disturbed[static_cast<std::size_t>(c.b->id)] = 1;
        changed = true;
      }
      if (mb && c.a->isDynamic()) {
        disturbed[static_cast<std::size_t>(c.a->id)] = 1;
        changed = true;
      }
    }
  }
  cache_.clear();
  cache_.reserve(constraints.size());
  for (const Constraint& c : constraints) {
    const bool impact = (c.a->isDynamic() && disturbed[static_cast<std::size_t>(c.a->id)] != 0) ||
                        (c.b->isDynamic() && disturbed[static_cast<std::size_t>(c.b->id)] != 0);
    CachedManifold cm;
    cm.count = c.count;
    for (int i = 0; i < c.count; ++i) {
      cm.points[i] = {c.points[i].worldPoint, c.points[i].id, impact ? 0.0 : c.points[i].normalImpulse,
                      impact ? 0.0 : c.points[i].tangentImpulse};
    }
    cache_.emplace_back(ManifoldKey{c.a->id, c.b->id, c.fixtureA, c.fixtureB}, cm);
  }
  std::sort(cache_.begin(), cache_.end(),
            [](const std::pair<ManifoldKey, CachedManifold>& x, const std::pair<ManifoldKey, CachedManifold>& y) { return x.first < y.first; });
}

void World::integratePositions(const std::vector<double>& fraction) {
  const double dt = settings.dt;
  for (Body& b : bodies_) {
    if (!b.isMovable() || !b.awake) {
      b.force = {0, 0};
      b.torque = 0.0;
      continue;
    }
    const double f = fraction[static_cast<std::size_t>(b.id)];
    b.position += b.velocity * (dt * f);
    b.setAngle(b.angle + b.angularVelocity * dt * f);
    b.force = {0, 0};
    b.torque = 0.0;
  }
}

void World::correctJointPositions() {
  if (joints_.empty()) return;
  for (int it = 0; it < settings.jointPositionIterations; ++it) {
    double worst = 0.0;
    for (Joint& j : joints_) worst = std::max(worst, j.solvePosition(bodies_));
    if (worst <= settings.jointLinearSlop) break;
  }
}

int World::sleepingCount() const {
  int n = 0;
  for (const Body& b : bodies_) n += (b.isDynamic() && !b.awake) ? 1 : 0;
  return n;
}

void World::wake(int id) {
  const int group = body(id).sleepGroup;
  if (body(id).awake) return;
  for (Body& b : bodies_) {
    if (!b.awake && (b.id == id || (group >= 0 && b.sleepGroup == group))) {
      b.awake = true;
      b.sleepTime = 0.0;
      b.sleepGroup = -1;
    }
  }
}

namespace {

int findRoot(std::vector<int>& parent, int i) {
  while (parent[static_cast<std::size_t>(i)] != i) {
    parent[static_cast<std::size_t>(i)] = parent[static_cast<std::size_t>(parent[static_cast<std::size_t>(i)])];
    i = parent[static_cast<std::size_t>(i)];
  }
  return i;
}

}  // namespace

// Groups touching or jointed awake bodies into islands (union-find), and
// puts an island to sleep once every body in it has been resting long enough.
// Static bodies never join islands: they would glue the whole world together.
void World::updateSleeping() {
  const std::size_t n = bodies_.size();
  std::vector<int> parent(n);
  for (std::size_t i = 0; i < n; ++i) parent[i] = static_cast<int>(i);
  auto unite = [&](int a, int b) {
    if (!body(a).isDynamic() || !body(b).isDynamic()) return;
    parent[static_cast<std::size_t>(findRoot(parent, a))] = findRoot(parent, b);
  };
  for (const Manifold& m : manifolds_) unite(m.a, m.b);
  for (const Joint& j : joints_) unite(j.def().a, j.def().b);

  stats_.awake = 0;
  stats_.islands = 0;
  {
    std::set<int> roots;
    for (const Body& b : bodies_) {
      if (!b.isDynamic() || !b.awake) continue;
      ++stats_.awake;
      roots.insert(findRoot(parent, b.id));
    }
    stats_.islands = static_cast<int>(roots.size());
  }
  if (!settings.allowSleeping) return;

  const double linSq = settings.sleepLinearTolerance * settings.sleepLinearTolerance;
  // A body jointed to a moving kinematic body is being dragged around and must stay awake.
  std::vector<char> driven(n, 0);
  for (const Joint& j : joints_) {
    if (body(j.def().a).isMovingKinematic()) driven[static_cast<std::size_t>(j.def().b)] = 1;
    if (body(j.def().b).isMovingKinematic()) driven[static_cast<std::size_t>(j.def().a)] = 1;
  }
  std::vector<double> islandRest(n, std::numeric_limits<double>::max());
  for (Body& b : bodies_) {
    if (!b.isDynamic() || !b.awake) continue;
    const bool resting = b.allowSleep && driven[static_cast<std::size_t>(b.id)] == 0 && lengthSq(b.velocity) <= linSq &&
                         std::fabs(b.angularVelocity) <= settings.sleepAngularTolerance;
    b.sleepTime = resting ? b.sleepTime + settings.dt : 0.0;
    double& rest = islandRest[static_cast<std::size_t>(findRoot(parent, b.id))];
    rest = std::min(rest, b.sleepTime);
  }
  std::map<int, int> groupOfRoot;
  for (Body& b : bodies_) {
    if (!b.isDynamic() || !b.awake) continue;
    const int root = findRoot(parent, b.id);
    if (islandRest[static_cast<std::size_t>(root)] < settings.timeToSleep) continue;
    auto it = groupOfRoot.find(root);
    if (it == groupOfRoot.end()) it = groupOfRoot.emplace(root, nextSleepGroup_++).first;
    b.awake = false;
    b.sleepGroup = it->second;
    b.velocity = {0, 0};
    b.angularVelocity = 0.0;
  }
}

void World::sleep(int id) {
  if (!body(id).isDynamic()) return;
  std::vector<int> parent(bodies_.size());
  for (std::size_t i = 0; i < parent.size(); ++i) parent[i] = static_cast<int>(i);
  auto unite = [&](int a, int b) {
    if (!body(a).isDynamic() || !body(b).isDynamic()) return;
    parent[static_cast<std::size_t>(findRoot(parent, a))] = findRoot(parent, b);
  };
  for (const Manifold& m : manifolds_) unite(m.a, m.b);
  for (const Joint& j : joints_) unite(j.def().a, j.def().b);
  const int root = findRoot(parent, id);
  const int group = nextSleepGroup_++;
  for (Body& b : bodies_) {
    if (!b.isDynamic() || findRoot(parent, b.id) != root) continue;
    b.awake = false;
    b.sleepGroup = group;
    b.velocity = {0, 0};
    b.angularVelocity = 0.0;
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
    if (b.isDynamic()) e += b.potentialEnergy(settings.gravity * b.gravityScale);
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
    mix(b.awake ? 1.0 : 0.0);
  }
  return h;
}

}  // namespace orbit
