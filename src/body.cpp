#include "body.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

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
  b.isStatic = def.isStatic && !def.kinematic;
  b.kinematic = def.kinematic;
  b.fixedRotation = def.fixedRotation;
  b.gravityScale = def.gravityScale;
  b.walks = def.walks;
  b.walkSpeed = def.walkSpeed;
  b.walkAccel = def.walkAccel;
  b.filter = def.filter;
  b.sensor = def.sensor;
  b.allowSleep = def.allowSleep && !def.walks;
  b.bullet = def.bullet;
  b.computeMass();
  if (b.isStatic) {
    b.velocity = {0, 0};
    b.angularVelocity = 0.0;
  }
  if (b.fixedRotation) b.angularVelocity = 0.0;
  return b;
}

void Body::computeMass() {
  if (kinematic) {
    // Infinite mass, but not static: it still moves.
    mass = inertia = invMass = invInertia = 0.0;
    isStatic = false;
    return;
  }
  if (isStatic || density <= 0.0) {
    isStatic = true;
    mass = inertia = invMass = invInertia = 0.0;
    return;
  }
  mass = density * shape.area();
  inertia = density * shape.inertiaPerDensity();
  invMass = 1.0 / mass;
  invInertia = fixedRotation ? 0.0 : 1.0 / inertia;
}

Body Body::createCompound(const std::vector<FixtureDef>& parts, const BodyDef& def) {
  if (parts.empty()) throw std::invalid_argument("a compound body needs at least one part");
  Body b;
  b.name = def.name;
  b.angle = def.angle;
  b.rot = Rot(def.angle);
  b.velocity = def.velocity;
  b.angularVelocity = def.angularVelocity;
  b.linearDamping = def.linearDamping;
  b.angularDamping = def.angularDamping;
  b.kinematic = def.kinematic;
  b.fixedRotation = def.fixedRotation;
  b.gravityScale = def.gravityScale;
  b.walks = def.walks;
  b.walkSpeed = def.walkSpeed;
  b.walkAccel = def.walkAccel;
  b.filter = def.filter;
  b.sensor = def.sensor;
  b.allowSleep = def.allowSleep && !def.walks;
  b.bullet = def.bullet;

  // A body is dynamic only if some part has density; otherwise it is static (or kinematic).
  double dynamicMass = 0.0;
  for (const FixtureDef& p : parts) dynamicMass += std::max(0.0, p.density) * p.shape.area();
  const bool dynamic = !def.isStatic && !def.kinematic && dynamicMass > 0.0;

  // Where each part's centre of mass is, and how much it weighs. Static and kinematic
  // bodies have no mass, so their origin goes at the area-weighted centre instead.
  std::vector<Vec2> centres;
  std::vector<double> weights;
  double totalWeight = 0.0, totalArea = 0.0;
  Vec2 weighted{0, 0};
  for (const FixtureDef& p : parts) {
    const Vec2 c = p.offset + Rot(p.angle).apply(p.shape.centroidOffset());
    const double w = dynamic ? std::max(0.0, p.density) * p.shape.area() : p.shape.area();
    centres.push_back(c);
    weights.push_back(w);
    totalWeight += w;
    totalArea += p.shape.area();
    weighted += c * w;
  }
  const Vec2 centre = weighted / totalWeight;

  double inertia = 0.0;
  double friction = 0.0, restitution = 0.0;
  for (std::size_t i = 0; i < parts.size(); ++i) {
    const FixtureDef& p = parts[i];
    Fixture f;
    f.shape = p.shape;
    f.localPos = centres[i] - centre;
    f.localAngle = p.angle;
    f.localRot = Rot(p.angle);
    f.density = p.density;
    f.friction = p.friction;
    f.restitution = p.restitution;
    b.fixtures.push_back(f);
    if (dynamic && p.density > 0.0) inertia += p.density * p.shape.inertiaPerDensity() + weights[i] * lengthSq(f.localPos);
    friction += p.friction * p.shape.area();
    restitution += p.restitution * p.shape.area();
  }
  b.friction = friction / totalArea;
  b.restitution = restitution / totalArea;
  b.position = def.position + b.rot.apply(centre);

  if (dynamic) {
    b.isStatic = false;
    b.density = dynamicMass / totalArea;
    b.mass = dynamicMass;
    b.inertia = inertia;
    b.invMass = 1.0 / b.mass;
    b.invInertia = def.fixedRotation ? 0.0 : 1.0 / b.inertia;
  } else {
    b.isStatic = !def.kinematic;
    b.density = 0.0;
    b.mass = b.inertia = b.invMass = b.invInertia = 0.0;
    if (b.isStatic) b.velocity = {0, 0};
  }
  if (b.isStatic) b.angularVelocity = 0.0;
  if (b.fixedRotation) b.angularVelocity = 0.0;
  // A placeholder circle so code that only wants a rough size has something to read.
  b.shape = Shape::circle(std::max(1e-6, b.boundingRadius()));
  return b;
}

Transform Body::fixtureTransform(int i) const {
  if (fixtures.empty()) return transform();
  const Fixture& f = fixtures[static_cast<std::size_t>(i)];
  Transform xf;
  xf.p = position + rot.apply(f.localPos);
  xf.q = rot.compose(f.localRot);
  return xf;
}

AABB Body::aabb() const {
  if (fixtures.empty()) return shape.computeAABB(transform());
  AABB box = fixtures[0].shape.computeAABB(fixtureTransform(0));
  for (int i = 1; i < fixtureCount(); ++i) box = box.merged(fixtures[static_cast<std::size_t>(i)].shape.computeAABB(fixtureTransform(i)));
  return box;
}

double Body::boundingRadius() const {
  if (fixtures.empty()) return shape.boundingRadius();
  double r = 0.0;
  for (const Fixture& f : fixtures) r = std::max(r, length(f.localPos) + f.shape.boundingRadius());
  return r;
}

double Body::coreRadius() const {
  if (fixtures.empty()) return shape.coreRadius();
  double r = std::numeric_limits<double>::max();
  for (const Fixture& f : fixtures) r = std::min(r, f.shape.coreRadius());
  return r;
}

Vec2 KinematicDrive::positionAt(double t) const {
  if (period <= 0.0) return origin;
  return origin + amplitude * std::sin(2.0 * kPi * t / period + phase);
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

bool Body::contains(Vec2 worldPoint) const {
  if (fixtures.empty()) return shape.containsLocal(rot.applyInv(worldPoint - position));
  for (int i = 0; i < fixtureCount(); ++i) {
    const Transform xf = fixtureTransform(i);
    if (fixtures[static_cast<std::size_t>(i)].shape.containsLocal(xf.q.applyInv(worldPoint - xf.p))) return true;
  }
  return false;
}

double Body::kineticEnergy() const {
  return 0.5 * mass * lengthSq(velocity) + 0.5 * inertia * angularVelocity * angularVelocity;
}

double Body::potentialEnergy(Vec2 gravity) const { return -mass * dot(gravity, position); }

double Body::angularMomentum() const { return cross(position, velocity) * mass + inertia * angularVelocity; }

}  // namespace orbit
