#include "joint.h"

#include <algorithm>
#include <cmath>

namespace orbit {

const char* jointTypeName(JointType t) {
  switch (t) {
    case JointType::Distance: return "distance";
    case JointType::Revolute: return "revolute";
    case JointType::Prismatic: return "prismatic";
    case JointType::Weld: return "weld";
  }
  return "unknown";
}

double Joint::cap(double v) const { return clampValue(v, -params_.maxPush, params_.maxPush); }

Vec2 Joint::cap(Vec2 v) const {
  const double len = length(v);
  return len > params_.maxPush ? v * (params_.maxPush / len) : v;
}

Vec2 Joint::anchorA(const std::vector<Body>& bodies) const {
  const Body& a = bodies[static_cast<std::size_t>(def_.a)];
  return a.position + a.rot.apply(def_.localAnchorA);
}

Vec2 Joint::anchorB(const std::vector<Body>& bodies) const {
  const Body& b = bodies[static_cast<std::size_t>(def_.b)];
  return b.position + b.rot.apply(def_.localAnchorB);
}

Vec2 Joint::axis(const std::vector<Body>& bodies) const {
  if (def_.type == JointType::Distance) {
    const Vec2 d = anchorB(bodies) - anchorA(bodies);
    const Vec2 n = normalized(d);
    return n == Vec2(0, 0) ? Vec2(1, 0) : n;
  }
  return bodies[static_cast<std::size_t>(def_.a)].rot.apply(def_.localAxisA);
}

double Joint::angle(const std::vector<Body>& bodies) const {
  return bodies[static_cast<std::size_t>(def_.b)].angle - bodies[static_cast<std::size_t>(def_.a)].angle - def_.referenceAngle;
}

double Joint::translation(const std::vector<Body>& bodies) const {
  return dot(axis(bodies), anchorB(bodies) - anchorA(bodies));
}

double Joint::positionError(const std::vector<Body>& bodies) const {
  const Vec2 d = anchorB(bodies) - anchorA(bodies);
  switch (def_.type) {
    case JointType::Distance: {
      const double stretch = length(d) - def_.length;
      return def_.rope ? std::max(stretch, 0.0) : std::fabs(stretch);
    }
    case JointType::Revolute: return length(d);
    case JointType::Prismatic: return std::fabs(dot(perp(axis(bodies)), d)) + std::fabs(angle(bodies));
    case JointType::Weld: return length(d) + std::fabs(angle(bodies));
  }
  return 0.0;
}

double Joint::reactionImpulse() const {
  switch (def_.type) {
    case JointType::Distance: return std::fabs(axisImpulse_);
    case JointType::Revolute:
    case JointType::Weld: return length(pointImpulse_);
    case JointType::Prismatic: return length(blockImpulse_);
  }
  return 0.0;
}

void Joint::applyLinear(Vec2 impulse, Vec2 rA, Vec2 rB) {
  a_->velocity -= impulse * mA_;
  a_->angularVelocity -= iA_ * cross(rA, impulse);
  b_->velocity += impulse * mB_;
  b_->angularVelocity += iB_ * cross(rB, impulse);
}

void Joint::applyAngular(double impulse) {
  a_->angularVelocity -= iA_ * impulse;
  b_->angularVelocity += iB_ * impulse;
}

// ---- preparation -------------------------------------------------------

void Joint::prepare(std::vector<Body>& bodies, const JointSolverParams& params) {
  a_ = &bodies[static_cast<std::size_t>(def_.a)];
  b_ = &bodies[static_cast<std::size_t>(def_.b)];
  params_ = params;
  active_ = (a_->isDynamic() && a_->awake) || (b_->isDynamic() && b_->awake);
  if (!active_) return;

  mA_ = a_->invMass;
  mB_ = b_->invMass;
  iA_ = a_->invInertia;
  iB_ = b_->invInertia;
  rA_ = a_->rot.apply(def_.localAnchorA);
  rB_ = b_->rot.apply(def_.localAnchorB);

  if (!params.warmStart) {
    pointImpulse_ = {0, 0};
    blockImpulse_ = {0, 0};
    angleImpulse_ = axisImpulse_ = motorImpulse_ = lowerImpulse_ = upperImpulse_ = 0.0;
  }
  if (!def_.enableMotor) motorImpulse_ = 0.0;
  if (!def_.enableLimit) lowerImpulse_ = upperImpulse_ = 0.0;

  switch (def_.type) {
    case JointType::Distance: prepareDistance(); break;
    case JointType::Revolute:
      preparePoint();
      prepareRevoluteAxis();
      break;
    case JointType::Weld:
      preparePoint();
      prepareAngle();
      break;
    case JointType::Prismatic:
      preparePrismatic();
      preparePrismaticAxis();
      break;
  }
  warmStart();
}

void Joint::prepareDistance() {
  const Vec2 d = (b_->position + rB_) - (a_->position + rA_);
  const double len = length(d);
  axis_ = len > kEpsilon ? d / len : Vec2(1, 0);
  sA_ = cross(rA_, axis_);
  sB_ = cross(rB_, axis_);
  double invK = mA_ + mB_ + iA_ * sA_ * sA_ + iB_ * sB_ * sB_;
  const double c = len - def_.length;
  gamma_ = 0.0;
  bias_ = 0.0;
  if (def_.frequency > 0.0 && !def_.rope) {
    // Soft constraint: a spring with the requested frequency and damping,
    // expressed as extra compliance in the effective mass.
    const double m = invK > 0.0 ? 1.0 / invK : 0.0;
    const double omega = 2.0 * kPi * def_.frequency;
    const double damp = 2.0 * m * def_.dampingRatio * omega;
    const double stiff = m * omega * omega;
    const double h = params_.dt;
    const double g = h * (damp + h * stiff);
    gamma_ = g > 0.0 ? 1.0 / g : 0.0;
    bias_ = c * h * stiff * gamma_;
    invK += gamma_;
  } else if (def_.rope && c < 0.0) {
    bias_ = c / params_.dt;  // slack: allowed to stretch up to the limit, not past it
  } else {
    bias_ = cap(params_.baumgarte / params_.dt * c);
  }
  mass_ = invK > 0.0 ? 1.0 / invK : 0.0;
}

void Joint::preparePoint() {
  const double k11 = mA_ + mB_ + iA_ * rA_.y * rA_.y + iB_ * rB_.y * rB_.y;
  const double k12 = -iA_ * rA_.x * rA_.y - iB_ * rB_.x * rB_.y;
  const double k22 = mA_ + mB_ + iA_ * rA_.x * rA_.x + iB_ * rB_.x * rB_.x;
  pointMass_ = Mat2(k11, k12, k12, k22).inverse();
  const Vec2 c = (b_->position + rB_) - (a_->position + rA_);
  pointBias_ = cap(c * (params_.baumgarte / params_.dt));
}

void Joint::prepareAngle() {
  const double k = iA_ + iB_;
  angleMass_ = k > 0.0 ? 1.0 / k : 0.0;
  angleBias_ = cap(params_.baumgarte / params_.dt * (b_->angle - a_->angle - def_.referenceAngle));
}

void Joint::preparePrismatic() {
  axis_ = normalized(a_->rot.apply(def_.localAxisA));
  const Vec2 n = perp(axis_);
  const Vec2 d = (b_->position + rB_) - (a_->position + rA_);
  perpS1_ = cross(d + rA_, n);
  perpS2_ = cross(rB_, n);
  const double k11 = mA_ + mB_ + iA_ * perpS1_ * perpS1_ + iB_ * perpS2_ * perpS2_;
  const double k12 = iA_ * perpS1_ + iB_ * perpS2_;
  const double k22 = iA_ + iB_ == 0.0 ? 1.0 : iA_ + iB_;  // keep the block invertible for two rotation-locked bodies
  blockMass_ = Mat2(k11, k12, k12, k22).inverse();
  const double theta = b_->angle - a_->angle - def_.referenceAngle;
  blockBias_ = cap(Vec2(dot(n, d), theta) * (params_.baumgarte / params_.dt));
}

void Joint::prepareRevoluteAxis() {
  const double k = iA_ + iB_;
  axisMass_ = k > 0.0 ? 1.0 / k : 0.0;
  const double theta = b_->angle - a_->angle - def_.referenceAngle;
  atLower_ = atUpper_ = false;
  if (!def_.enableLimit) return;
  // Speculative bias: while inside the range the limit may only close the gap, not cross it.
  const double cl = theta - def_.lower;
  const double cu = def_.upper - theta;
  atLower_ = true;
  atUpper_ = true;
  limitBiasLower_ = cl > 0.0 ? cl / params_.dt : cap(params_.baumgarte / params_.dt * cl);
  limitBiasUpper_ = cu > 0.0 ? cu / params_.dt : cap(params_.baumgarte / params_.dt * cu);
}

void Joint::preparePrismaticAxis() {
  const Vec2 d = (b_->position + rB_) - (a_->position + rA_);
  axisA1_ = cross(d + rA_, axis_);
  axisA2_ = cross(rB_, axis_);
  const double k = mA_ + mB_ + iA_ * axisA1_ * axisA1_ + iB_ * axisA2_ * axisA2_;
  axisMass_ = k > 0.0 ? 1.0 / k : 0.0;
  atLower_ = atUpper_ = false;
  if (!def_.enableLimit) return;
  const double t = dot(axis_, d);
  const double cl = t - def_.lower;
  const double cu = def_.upper - t;
  atLower_ = true;
  atUpper_ = true;
  limitBiasLower_ = cl > 0.0 ? cl / params_.dt : cap(params_.baumgarte / params_.dt * cl);
  limitBiasUpper_ = cu > 0.0 ? cu / params_.dt : cap(params_.baumgarte / params_.dt * cu);
}

void Joint::warmStart() {
  switch (def_.type) {
    case JointType::Distance: applyLinear(axis_ * axisImpulse_, rA_, rB_); break;
    case JointType::Revolute: {
      applyLinear(pointImpulse_, rA_, rB_);
      applyAngular(motorImpulse_ + lowerImpulse_ - upperImpulse_);
      break;
    }
    case JointType::Weld: {
      applyLinear(pointImpulse_, rA_, rB_);
      applyAngular(angleImpulse_);
      break;
    }
    case JointType::Prismatic: {
      const Vec2 n = perp(axis_);
      const double axial = motorImpulse_ + lowerImpulse_ - upperImpulse_;
      const Vec2 p = axis_ * axial + n * blockImpulse_.x;
      const double la = axisA1_ * axial + perpS1_ * blockImpulse_.x + blockImpulse_.y;
      const double lb = axisA2_ * axial + perpS2_ * blockImpulse_.x + blockImpulse_.y;
      a_->velocity -= p * mA_;
      a_->angularVelocity -= iA_ * la;
      b_->velocity += p * mB_;
      b_->angularVelocity += iB_ * lb;
      break;
    }
  }
}
