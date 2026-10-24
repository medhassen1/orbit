#include "body.h"

namespace orbit {

Body Body::create(const Shape& shape, const BodyDef& def) {
  Body b;
  b.shape = shape;
  b.name = def.name;
  b.angle = def.angle;
  b.rot = Rot(def.angle);
  // Polygons are recentred on their centroid; keep the drawn geometry in place.
  b.position = def.position + b.rot.apply(shape.centroidOffset());
  b.velocity = def.velocity;
  b.angularVelocity = def.angularVelocity;
  b.density = def.density;
  b.friction = def.friction;
  b.restitution = def.restitution;
  b.linearDamping = def.linearDamping;
  b.angularDamping = def.angularDamping;
  b.isStatic = def.isStatic;
  b.filter = def.filter;
  b.sensor = def.sensor;
  b.allowSleep = def.allowSleep;
  b.bullet = def.bullet;
  b.computeMass();
  if (b.isStatic) {
    b.velocity = {0, 0};
    b.angularVelocity = 0.0;
  }
  return b;
}

void Body::computeMass() {
  if (isStatic || density <= 0.0) {
    isStatic = true;
    mass = inertia = invMass = invInertia = 0.0;
    return;
  }
  mass = density * shape.area();
  inertia = density * shape.inertiaPerDensity();
  invMass = 1.0 / mass;
  invInertia = 1.0 / inertia;
}

Transform Body::transform() const {
  Transform xf;
  xf.p = position;
  xf.q = rot;
  return xf;
}

void Body::setAngle(double a) {
  angle = a;
  rot = Rot(a);
}

void Body::applyForceAt(Vec2 f, Vec2 worldPoint) {
  force += f;
  torque += cross(worldPoint - position, f);
}

void Body::applyImpulseAt(Vec2 impulse, Vec2 worldPoint) {
  velocity += impulse * invMass;
  angularVelocity += invInertia * cross(worldPoint - position, impulse);
}

bool Body::contains(Vec2 worldPoint) const { return shape.containsLocal(rot.applyInv(worldPoint - position)); }

double Body::kineticEnergy() const {
  return 0.5 * mass * lengthSq(velocity) + 0.5 * inertia * angularVelocity * angularVelocity;
}

double Body::potentialEnergy(Vec2 gravity) const { return -mass * dot(gravity, position); }

double Body::angularMomentum() const { return cross(position, velocity) * mass + inertia * angularVelocity; }

}  // namespace orbit
