#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <map>
#include <set>
#include <utility>
#include <vector>

#include "body.h"
#include "broadphase.h"
#include "collision.h"
#include "contact_constraint.h"
#include "joint.h"
#include "query.h"

namespace orbit {

struct WorldSettings {
  Vec2 gravity{0.0, -9.81};
  double dt = 1.0 / 60.0;
  int iterations = 20;           // sequential-impulse passes per step (per substep)
  double solverTolerance = 0.0;  // stop iterating once no contact impulse changes by more than this (0: always run every pass)
  int substeps = 1;              // each step is split into this many smaller ones; stiffer stacks and joints, costs proportionally more
  double slop = 0.005;           // penetration tolerated before correction
  double baumgarte = 0.2;        // fraction of overlap removed per step via velocity
  double contactHertz = 0.0;     // soft contacts: natural frequency of the contact spring in Hz (0: rigid contacts using baumgarte)
  double contactDamping = 1.0;   // damping ratio of soft contacts; 1 is critical
  double maxPushVelocity = 3.0;  // cap on the separating velocity from that correction
  double restitutionThreshold = 1.0;  // impacts slower than this do not bounce
  // false: all impacts of a step are resolved together, which is stable and keeps
  // momentum, but a row of touching balls then behaves as one clump.
  // true: single-point impacts are resolved one at a time, strongest first, so an
  // impact can travel down a row of touching bodies (Newton's cradle).
  bool sequentialImpacts = false;
  bool warmStarting = true;           // reuse last step's contact impulses
  double warmStartScale = 1.0;        // fraction of last step's impulse replayed; below 1 tames heavy-on-light stacks, at some cost in sag
  int relaxIterations = 0;            // extra contact passes after positions move, with the push-out velocity removed (0 turns relaxation off)
  bool blockSolver = true;            // solve the two points of a face contact together (a 2x2 LCP) instead of one after the other
  double warmStartDistance = 0.05;    // contacts without a matching feature id are paired with last step's if closer than this
  int jointPositionIterations = 8;    // position-correction passes over the joints per step; 0 uses a velocity bias instead
  double jointLinearSlop = 0.001;     // position correction stops early once every joint is this close
  double jointBaumgarte = 0.2;        // with no position passes: fraction of joint error removed per step via velocity
  double jointMaxPush = 5.0;          // cap on that corrective velocity
  bool continuous = true;         // sweep fast bodies so they cannot tunnel through thin geometry
  double ccdThreshold = 1.0;      // a body is swept once one step moves it further than this fraction of its core radius
  bool allowSleeping = true;
  double sleepLinearTolerance = 0.05;   // m/s below which a body counts as resting
  double sleepAngularTolerance = 0.05;  // rad/s
  double timeToSleep = 0.5;             // seconds an island must rest before it sleeps
  bool profile = false;                 // time each phase of the step (see World::timings); a little overhead, off by default
  bool recordContactEvents = false;     // log when solid bodies start and stop touching, and report contact impulses
  bool reportContactStay = false;       // with the above: also report every step a pair stays in contact
};

// A sensor started or stopped overlapping another body.
struct SensorEvent {
  enum class Kind { Begin, End };
  Kind kind = Kind::Begin;
  long step = 0;
  int sensor = -1;
  int other = -1;
};

// Two solid bodies started touching, kept touching, or separated. Recorded only
// when WorldSettings::recordContactEvents is set.
struct ContactEvent {
  enum class Kind { Begin, Stay, End };
  Kind kind = Kind::Begin;
  long step = 0;
  int a = -1;  // lower body index
  int b = -1;
  Vec2 point;                   // average contact point (Begin and Stay)
  Vec2 normal;                  // from a to b (Begin and Stay)
  double impactSpeed = 0.0;     // Begin: how fast the bodies were closing along the normal
  double normalImpulse = 0.0;   // total normal impulse this step, in N s (Begin and Stay)
};

// What the solver did for one touching pair during the last step.
struct ContactReport {
  int a = -1;
  int b = -1;
  Vec2 point;
  Vec2 normal;               // from a to b
  double normalImpulse = 0.0;   // sum over the step and over the contact points
  double tangentImpulse = 0.0;  // friction impulse magnitude, same totals
  int points = 0;
};

// A closed ring of bodies pushed outward by gas pressure, like an inflated balloon. The
// pressure follows the ideal-gas law, falling as the ring's area grows, so squashing the
// ring pushes back and stretching it pulls in. Pair it with springs between the
// particles (see softbody.h) to hold the outline together.
struct PressureBody {
  std::vector<int> ring;     // body ids, counter-clockwise around the outline
  double pressure = 0.0;     // force per unit of edge length when the ring has its rest area
  double restArea = 0.0;
};

// Impulses solved for one contact point last step, kept for warm starting.
struct CachedContact {
  Vec2 point;
  std::uint32_t id = 0;
  double normalImpulse = 0.0;
  double tangentImpulse = 0.0;
};

// Identifies one touching pair of shapes: the two bodies and the part of each.
using ManifoldKey = std::array<int, 4>;

struct CachedManifold {
  int count = 0;
  CachedContact points[2];
};

struct StepStats {
  int pairs = 0;     // broadphase candidates
  int manifolds = 0; // overlapping pairs
  int contacts = 0;  // contact points
  int awake = 0;     // dynamic bodies simulated this step
  int islands = 0;   // groups of awake bodies connected by contacts or joints
  int ccdBodies = 0; // bodies fast enough to be swept this step
  int ccdHits = 0;   // swept bodies stopped short of an obstacle
  int solverIterations = 0;     // contact passes the velocity solver ran in the last (sub)step
  double solverResidual = 0.0;  // largest contact impulse change in its final pass; near zero means it converged
};

// Wall-clock time spent in each phase of the last World::step(), in milliseconds, summed over
// substeps. Measured only when WorldSettings::profile is set.
struct StepTimings {
  double pressure = 0.0;   // soft body pressure forces
  double forces = 0.0;     // drives, walkers, gravity and applied forces
  double collide = 0.0;    // broadphase and narrowphase
  double prepare = 0.0;    // building contact rows, warm starting, ordering, preparing joints
  double solve = 0.0;      // the velocity solver passes
  double sweep = 0.0;      // continuous collision detection
  double integrate = 0.0;  // moving the bodies
  double relax = 0.0;      // relaxation passes
  double events = 0.0;     // contact event bookkeeping
  double cache = 0.0;      // storing impulses for warm starting
  double joints = 0.0;     // joint position correction
  double sleeping = 0.0;   // islands and sleep timers

  double total() const { return pressure + forces + collide + prepare + solve + sweep + integrate + relax + events + cache + joints + sleeping; }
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

  // Joints. Anchors are given in each body's own frame (see Body::toLocal).
  // Throws std::invalid_argument for unknown bodies or a joint from a body to itself.
  int addJoint(JointDef def);
  Joint& joint(int id) { return joints_[static_cast<std::size_t>(id)]; }
  const Joint& joint(int id) const { return joints_[static_cast<std::size_t>(id)]; }
  const std::vector<Joint>& joints() const { return joints_; }

  // Sleeping. A sleeping body is frozen until something touches it, a force
  // is applied to it, or wake() is called; its whole island wakes with it.
  bool isAsleep(int id) const { return !body(id).awake; }
  int sleepingCount() const;
  void wake(int id);
  void sleep(int id);  // puts the body and everything it is connected to to sleep now

  // Pressure bodies. The ring's rest area is its area now. A clockwise ring is reversed.
  // Throws std::invalid_argument for fewer than three bodies or unknown ids.
  int addPressureBody(std::vector<int> ring, double pressure);
  const std::vector<PressureBody>& pressureBodies() const { return pressureBodies_; }
  // Area enclosed by the ring of pressure body `id` right now.
  double pressureArea(int id) const;

  // Pushes on bodies. Unlike the Body methods these wake a sleeping body first, and
  // they ignore static and kinematic bodies (which have infinite mass).
  void applyForce(int id, Vec2 force);
  void applyForceAt(int id, Vec2 force, Vec2 worldPoint);
  void applyTorque(int id, double torque);
  void applyImpulse(int id, Vec2 impulse);                       // at the centre of mass
  void applyImpulseAt(int id, Vec2 impulse, Vec2 worldPoint);
  void applyAngularImpulse(int id, double impulse);
  void setVelocity(int id, Vec2 velocity, double angularVelocity);

  // Advances the simulation by settings.dt, as `settings.substeps` smaller steps.
  void step();

  // Sensor overlaps that began or ended during the last step, and every event so far.
  const std::vector<SensorEvent>& events() const { return events_; }
  const std::vector<SensorEvent>& eventLog() const { return eventLog_; }
  // Called for each event as it happens, in addition to recording it.
  std::function<void(const SensorEvent&)> onSensorEvent;

  // The bodies a sensor overlaps right now, in id order.
  std::vector<int> sensorOverlaps(int sensor) const;
  bool isOverlapping(int sensor, int other) const { return sensorOverlaps_.count(std::make_pair(sensor, other)) != 0; }

  // Solid contact events (see WorldSettings::recordContactEvents): those of the last
  // step, every one so far, and a callback. Pairs are always reported with a < b.
  const std::vector<ContactEvent>& contactEvents() const { return contactEvents_; }
  const std::vector<ContactEvent>& contactEventLog() const { return contactEventLog_; }
  std::function<void(const ContactEvent&)> onContactEvent;
  // Solver impulses for every pair that was in contact during the last step.
  const std::vector<ContactReport>& contactReports() const { return contactReports_; }

  // ---- queries (see query.h) ----
  // Casts a ray from `from` to `to`; the hits' fractions run from 0 to 1 along it.
  std::vector<RayHit> rayCast(Vec2 from, Vec2 to, RayMode mode = RayMode::Closest, const QueryFilter& filter = {}) const;
  bool rayCastClosest(Vec2 from, Vec2 to, RayHit& hit, const QueryFilter& filter = {}) const;
  // Bodies whose bounding box overlaps `box`, in id order (cheap, may include near misses).
  std::vector<int> queryAABB(const AABB& box, const QueryFilter& filter = {}) const;
  // Bodies whose shape contains the point.
  std::vector<int> queryPoint(Vec2 p, const QueryFilter& filter = {}) const;
  // Bodies whose shape truly overlaps a circle.
  std::vector<int> queryCircle(Vec2 center, double radius, const QueryFilter& filter = {}) const;

  const std::vector<Manifold>& manifolds() const { return manifolds_; }
  const StepStats& stats() const { return stats_; }
  const StepTimings& timings() const { return timings_; }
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
  std::vector<Joint> joints_;
  BroadphaseScratch broadphase_;  // reused between steps
  std::vector<PressureBody> pressureBodies_;
  std::set<std::pair<int, int>> jointPairs_;  // bodies joined without collideConnected
  std::vector<Manifold> manifolds_;
  std::vector<Constraint> constraintScratch_;  // spare capacity for ordering the rows without allocating
  std::vector<Constraint> constraints_;  // this step's prepared contact rows; only valid inside step()
  std::set<std::pair<int, int>> sensorOverlaps_;  // (sensor, other) pairs overlapping now
  std::vector<SensorEvent> events_;
  std::vector<SensorEvent> eventLog_;
  std::vector<ContactEvent> contactEvents_;
  std::vector<ContactEvent> contactEventLog_;
  std::vector<ContactReport> contactReports_;
  std::set<std::pair<int, int>> touching_;  // solid pairs currently in contact, for begin/end detection
  std::map<std::pair<int, int>, ContactReport> reportAccum_;  // this step's impulses, summed over substeps
  int nextSleepGroup_ = 0;
  StepStats stats_;
  StepTimings timings_;
  long stepCount_ = 0;
  double simTime_ = 0.0;  // advanced by every (sub)step; drives kinematic motion

  // Last step's impulses, sorted by key so a lookup is a binary search over contiguous memory.
  std::vector<std::pair<ManifoldKey, CachedManifold>> cache_;

  void stepOnce();
  void applyPressure();
  void integrateForces();
  void detectCollisions();
  void solveVelocities();
  void findTimesOfImpact(std::vector<double>& fraction);
  void integratePositions(const std::vector<double>& fraction);
  void storeContactCache();
  void relaxContacts();
  void correctJointPositions();
  void updateSleeping();
  void emitSensorEvents(const std::set<std::pair<int, int>>& current);
  void emitContactEvents();
};

}  // namespace orbit
