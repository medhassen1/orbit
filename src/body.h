#pragma once

#include <string>
#include <vector>

#include "aabb.h"
#include "filter.h"
#include "rot.h"
#include "shape.h"
#include "transform.h"
#include "vec2.h"

namespace orbit {

// Everything needed to describe a body before mass properties are derived.
struct BodyDef {
  Vec2 position{0, 0};
  double angle = 0.0;
  Vec2 velocity{0, 0};
  double angularVelocity = 0.0;
  double density = 1.0;
  double friction = 0.4;
  double restitution = 0.2;
  double linearDamping = 0.0;   // 1/s, fraction of velocity lost per second
  double angularDamping = 0.0;  // 1/s
  bool isStatic = false;
  // A kinematic body is moved by its velocity (or a drive) and is never pushed back:
  // it has infinite mass, feels no gravity, and carries whatever rests on it.
  bool kinematic = false;
  bool fixedRotation = false;   // a dynamic body that never turns (a character, a piston head)
  double gravityScale = 1.0;    // multiplies world gravity for this body; 0 floats, negative rises
  // A walker steers its horizontal velocity toward `walkSpeed` (m/s along x), changing it by at
  // most `walkAccel` m/s per second, like the sideways control of a game character. Friction
  // against the ground does the rest. A walker never falls asleep.
  bool walks = false;
  double walkSpeed = 0.0;
  double walkAccel = 30.0;
  CollisionFilter filter;
  bool sensor = false;      // reports overlaps but never pushes anything
  bool allowSleep = true;
  bool bullet = false;      // swept against every other body so it cannot tunnel
  std::string name;
};

// A scripted motion for a kinematic body: it swings along `amplitude` as a sine
// wave and spins at a constant rate. The world turns this into a velocity each
// step, so contacts see the platform's real speed and carry riders with it.
struct KinematicDrive {
  Vec2 origin;              // centre of the swing, in world space
  Vec2 amplitude;           // peak displacement from the origin
  double period = 0.0;      // seconds per swing; 0 means no translation
  double phase = 0.0;       // radians
  double angularSpeed = 0.0;  // rad/s, constant spin
  double angle0 = 0.0;        // angle at time zero

  Vec2 positionAt(double t) const;
  double angleAt(double t) const { return angle0 + angularSpeed * t; }
};

// One part of a compound body, as the user describes it. The shape is placed
// the way it was drawn: `offset` and `angle` give where its drawn origin sits in
// the frame the compound is defined in.
struct FixtureDef {
  Shape shape = Shape::circle(1.0);
  Vec2 offset{0, 0};
  double angle = 0.0;
  double density = 1.0;
  double friction = 0.4;
  double restitution = 0.2;
};

// A part of a compound body, placed relative to the body's centre of mass.
struct Fixture {
  Shape shape = Shape::circle(1.0);
  Vec2 localPos{0, 0};   // centre of this part's shape, in the body frame
  double localAngle = 0.0;
  Rot localRot;
  double density = 1.0;
  double friction = 0.4;
  double restitution = 0.2;
};

struct Body {
  int id = -1;
  std::string name;
  // The collision shape of an ordinary body. A compound body (see `fixtures`) keeps
  // a circle around all its parts here; collision and drawing use the parts.
  Shape shape = Shape::circle(1.0);
  std::vector<Fixture> fixtures;  // empty for ordinary bodies

  Vec2 position{0, 0};
  double angle = 0.0;
  Rot rot;
  Vec2 velocity{0, 0};
  double angularVelocity = 0.0;
  Vec2 force{0, 0};
  double torque = 0.0;

  double mass = 0.0;
  double invMass = 0.0;
  double inertia = 0.0;
  double invInertia = 0.0;

  double density = 1.0;
  double friction = 0.4;
  double restitution = 0.2;
  double linearDamping = 0.0;
  double angularDamping = 0.0;
  bool isStatic = false;
  bool kinematic = false;
  bool fixedRotation = false;
  double gravityScale = 1.0;
  bool walks = false;
  double walkSpeed = 0.0;
  double walkAccel = 30.0;
  bool hasDrive = false;
  KinematicDrive drive;

  CollisionFilter filter;
  // A sensor detects overlaps (see World::events) without colliding.
  bool sensor = false;

  // A bullet is swept against all bodies, static or not, so a fast bullet cannot
  // tunnel through a thin dynamic body. Other bodies are swept only against static ones.
  bool bullet = false;

  // Sleeping: an awake body that stays slow long enough is put to sleep with
  // its whole island, and skipped by the simulation until something touches it.
  bool allowSleep = true;
  bool awake = true;
  double sleepTime = 0.0;  // seconds spent below the sleep tolerances
  int sleepGroup = -1;     // bodies that fell asleep together share a group id

  static Body create(const Shape& shape, const BodyDef& def);
  // A body made of several shapes rigidly joined. Mass, centre of mass and inertia
  // follow from the parts' densities; the body origin is the centre of mass.
  // Throws std::invalid_argument for an empty list.
  static Body createCompound(const std::vector<FixtureDef>& parts, const BodyDef& def);

  bool isCompound() const { return !fixtures.empty(); }
  int fixtureCount() const { return fixtures.empty() ? 1 : static_cast<int>(fixtures.size()); }
  // Shape, placement and material of part `i` (an ordinary body has just part 0).
  const Shape& fixtureShape(int i) const { return fixtures.empty() ? shape : fixtures[static_cast<std::size_t>(i)].shape; }
  Transform fixtureTransform(int i) const;
  double fixtureFriction(int i) const { return fixtures.empty() ? friction : fixtures[static_cast<std::size_t>(i)].friction; }
  double fixtureRestitution(int i) const { return fixtures.empty() ? restitution : fixtures[static_cast<std::size_t>(i)].restitution; }
  // Radius of the smallest circle about the origin containing every part.
  double boundingRadius() const;
  // Radius of the largest circle about the origin that fits inside the thinnest part
  // (a body moving further than this in one step can skip over thin obstacles).
  double coreRadius() const;

  Transform transform() const;
  AABB aabb() const;
  void setAngle(double a);

  bool isDynamic() const { return invMass > 0.0; }
  bool isKinematic() const { return kinematic; }
  // True for a body that changes position by itself: dynamic or kinematic (but not static).
  bool isMovable() const { return isDynamic() || kinematic; }
  // A kinematic body that is currently going somewhere.
  bool isMovingKinematic() const { return kinematic && (velocity != Vec2(0, 0) || angularVelocity != 0.0 || hasDrive); }

  // Velocity of the material point at the given world position.
  Vec2 velocityAt(Vec2 worldPoint) const { return velocity + cross(angularVelocity, worldPoint - position); }

  void applyForce(Vec2 f) { force += f; }
  void applyForceAt(Vec2 f, Vec2 worldPoint);
  void applyTorque(double t) { torque += t; }
  // Instant change of momentum applied at a world point.
  void applyImpulseAt(Vec2 impulse, Vec2 worldPoint);

  bool contains(Vec2 worldPoint) const;

  // Converts between world space and this body's frame (origin at its centre of mass).
  Vec2 toLocal(Vec2 worldPoint) const { return rot.applyInv(worldPoint - position); }
  Vec2 toWorld(Vec2 localPoint) const { return position + rot.apply(localPoint); }

  double kineticEnergy() const;
  // Potential energy in a uniform gravity field: -m g . p
  double potentialEnergy(Vec2 gravity) const;
  Vec2 momentum() const { return velocity * mass; }
  double angularMomentum() const;  // about the world origin

 private:
  void computeMass();
};

}  // namespace orbit
