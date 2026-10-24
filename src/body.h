#pragma once

#include <string>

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
  CollisionFilter filter;
  bool sensor = false;      // reports overlaps but never pushes anything
  bool allowSleep = true;
  bool bullet = false;      // swept against every other body so it cannot tunnel
  std::string name;
};

struct Body {
  int id = -1;
  std::string name;
  Shape shape = Shape::circle(1.0);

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

  Transform transform() const;
  AABB aabb() const { return shape.computeAABB(transform()); }
  void setAngle(double a);

  bool isDynamic() const { return invMass > 0.0; }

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
