#pragma once

#include <string>

#include "aabb.h"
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

  double kineticEnergy() const;
  // Potential energy in a uniform gravity field: -m g . p
  double potentialEnergy(Vec2 gravity) const;
  Vec2 momentum() const { return velocity * mass; }
  double angularMomentum() const;  // about the world origin

 private:
  void computeMass();
};

}  // namespace orbit
