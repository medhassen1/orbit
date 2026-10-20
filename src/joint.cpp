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
      if (def_.frequency > 0.0 && !def_.rope) return 0.0;  // a spring is meant to stretch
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
  if (!def_.enableLimit) return;
  // Speculative bias: while inside the range the limit may only close the gap, not cross it.
  const double cl = theta - def_.lower;
  const double cu = def_.upper - theta;
  limitBiasLower_ = cl > 0.0 ? cl / params_.dt : cap(params_.baumgarte / params_.dt * cl);
  limitBiasUpper_ = cu > 0.0 ? cu / params_.dt : cap(params_.baumgarte / params_.dt * cu);
}

void Joint::preparePrismaticAxis() {
  const Vec2 d = (b_->position + rB_) - (a_->position + rA_);
  axisA1_ = cross(d + rA_, axis_);
  axisA2_ = cross(rB_, axis_);
  const double k = mA_ + mB_ + iA_ * axisA1_ * axisA1_ + iB_ * axisA2_ * axisA2_;
  axisMass_ = k > 0.0 ? 1.0 / k : 0.0;
  if (!def_.enableLimit) return;
  const double t = dot(axis_, d);
  const double cl = t - def_.lower;
  const double cu = def_.upper - t;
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

// ---- solving -----------------------------------------------------------

void Joint::solve() {
  if (!active_) return;
  switch (def_.type) {
    case JointType::Distance: solveDistance(); break;
    case JointType::Revolute: solveRevolute(); break;
    case JointType::Weld: solveWeld(); break;
    case JointType::Prismatic: solvePrismatic(); break;
  }
}

void Joint::solveDistance() {
  const Vec2 vrel = b_->velocity + cross(b_->angularVelocity, rB_) - a_->velocity - cross(a_->angularVelocity, rA_);
  const double cdot = dot(axis_, vrel);
  double lambda = -mass_ * (cdot + bias_ + gamma_ * axisImpulse_);
  if (def_.rope) {
    // A rope can only pull the anchors together.
    const double next = std::min(axisImpulse_ + lambda, 0.0);
    lambda = next - axisImpulse_;
    axisImpulse_ = next;
  } else {
    axisImpulse_ += lambda;
  }
  applyLinear(axis_ * lambda, rA_, rB_);
}

void Joint::solvePoint() {
  const Vec2 cdot = b_->velocity + cross(b_->angularVelocity, rB_) - a_->velocity - cross(a_->angularVelocity, rA_);
  const Vec2 impulse = pointMass_ * (-(cdot + pointBias_));
  pointImpulse_ += impulse;
  applyLinear(impulse, rA_, rB_);
}

void Joint::solveAngleRow() {
  const double cdot = b_->angularVelocity - a_->angularVelocity;
  const double lambda = -angleMass_ * (cdot + angleBias_);
  angleImpulse_ += lambda;
  applyAngular(lambda);
}

void Joint::solveWeld() {
  solveAngleRow();
  solvePoint();
}

// Revolute: motor, then the angle limits, then the pin. Limits are one-sided
// rows (impulse never negative), so each only pushes back.
void Joint::solveRevolute() {
  if (def_.enableMotor) {
    const double cdot = b_->angularVelocity - a_->angularVelocity - def_.motorSpeed;
    const double maxImpulse = def_.maxMotor * params_.dt;
    const double next = clampValue(motorImpulse_ - axisMass_ * cdot, -maxImpulse, maxImpulse);
    applyAngular(next - motorImpulse_);
    motorImpulse_ = next;
  }
  if (def_.enableLimit) {
    {
      const double cdot = b_->angularVelocity - a_->angularVelocity;
      const double next = std::max(lowerImpulse_ - axisMass_ * (cdot + limitBiasLower_), 0.0);
      applyAngular(next - lowerImpulse_);
      lowerImpulse_ = next;
    }
    {
      const double cdot = a_->angularVelocity - b_->angularVelocity;
      const double next = std::max(upperImpulse_ - axisMass_ * (cdot + limitBiasUpper_), 0.0);
      applyAngular(-(next - upperImpulse_));
      upperImpulse_ = next;
    }
  }
  solvePoint();
}

// Prismatic: motor and limits act along the slide axis; the perpendicular and
// relative-angle rows hold the bodies on the rail.
void Joint::solvePrismatic() {
  auto axialSpeed = [&]() {
    return dot(axis_, b_->velocity - a_->velocity) + axisA2_ * b_->angularVelocity - axisA1_ * a_->angularVelocity;
  };
  auto applyAxial = [&](double impulse) {
    const Vec2 p = axis_ * impulse;
    a_->velocity -= p * mA_;
    a_->angularVelocity -= iA_ * axisA1_ * impulse;
    b_->velocity += p * mB_;
    b_->angularVelocity += iB_ * axisA2_ * impulse;
  };
  if (def_.enableMotor) {
    const double maxImpulse = def_.maxMotor * params_.dt;
    const double next = clampValue(motorImpulse_ - axisMass_ * (axialSpeed() - def_.motorSpeed), -maxImpulse, maxImpulse);
    applyAxial(next - motorImpulse_);
    motorImpulse_ = next;
  }
  if (def_.enableLimit) {
    {
      const double next = std::max(lowerImpulse_ - axisMass_ * (axialSpeed() + limitBiasLower_), 0.0);
      applyAxial(next - lowerImpulse_);
      lowerImpulse_ = next;
    }
    {
      const double next = std::max(upperImpulse_ - axisMass_ * (-axialSpeed() + limitBiasUpper_), 0.0);
      applyAxial(-(next - upperImpulse_));
      upperImpulse_ = next;
    }
  }

  // Perpendicular and relative-angle rows solved together as a 2x2 block.
  const Vec2 n = perp(axis_);
  const Vec2 cdot(dot(n, b_->velocity - a_->velocity) + perpS2_ * b_->angularVelocity - perpS1_ * a_->angularVelocity,
                  b_->angularVelocity - a_->angularVelocity);
  const Vec2 impulse = blockMass_ * (-(cdot + blockBias_));
  blockImpulse_ += impulse;
  const Vec2 p = n * impulse.x;
  a_->velocity -= p * mA_;
  a_->angularVelocity -= iA_ * (perpS1_ * impulse.x + impulse.y);
  b_->velocity += p * mB_;
  b_->angularVelocity += iB_ * (perpS2_ * impulse.x + impulse.y);
}

// ---- position correction -------------------------------------------------

namespace {

constexpr double kMaxLinearCorrection = 0.2;    // metres moved per iteration at most
constexpr double kMaxAngularCorrection = 0.1;   // radians turned per iteration at most
constexpr double kLimitSlop = 0.002;            // limits are aimed slightly inside their range

void shift(Body& a, Body& b, Vec2 impulse, double angularA, double angularB) {
  a.position -= impulse * a.invMass;
  a.setAngle(a.angle - a.invInertia * angularA);
  b.position += impulse * b.invMass;
  b.setAngle(b.angle + b.invInertia * angularB);
}

Vec2 clampLength(Vec2 v, double maxLen) {
  const double len = length(v);
  return len > maxLen ? v * (maxLen / len) : v;
}

// Closes the gap between the two anchors; returns the gap that was there.
double correctPoint(Body& a, Body& b, Vec2 localA, Vec2 localB) {
  const Vec2 rA = a.rot.apply(localA);
  const Vec2 rB = b.rot.apply(localB);
  const Vec2 c = (b.position + rB) - (a.position + rA);
  const double k11 = a.invMass + b.invMass + a.invInertia * rA.y * rA.y + b.invInertia * rB.y * rB.y;
  const double k12 = -a.invInertia * rA.x * rA.y - b.invInertia * rB.x * rB.y;
  const double k22 = a.invMass + b.invMass + a.invInertia * rA.x * rA.x + b.invInertia * rB.x * rB.x;
  const Vec2 impulse = Mat2(k11, k12, k12, k22).inverse() * (-clampLength(c, kMaxLinearCorrection));
  shift(a, b, impulse, cross(rA, impulse), cross(rB, impulse));
  return length(c);
}

// Removes relative rotation beyond `target`; returns the angle error.
double correctAngle(Body& a, Body& b, double theta) {
  const double k = a.invInertia + b.invInertia;
  if (k <= 0.0) return std::fabs(theta);
  const double lambda = -clampValue(theta, -kMaxAngularCorrection, kMaxAngularCorrection) / k;
  shift(a, b, Vec2(0, 0), lambda, lambda);
  return std::fabs(theta);
}

}  // namespace

double Joint::solvePosition(std::vector<Body>& bodies) {
  Body& a = bodies[static_cast<std::size_t>(def_.a)];
  Body& b = bodies[static_cast<std::size_t>(def_.b)];
  if (!((a.isDynamic() && a.awake) || (b.isDynamic() && b.awake))) return 0.0;

  switch (def_.type) {
    case JointType::Distance: {
      if (def_.frequency > 0.0 && !def_.rope) return 0.0;  // a spring is allowed to stretch
      const Vec2 rA = a.rot.apply(def_.localAnchorA);
      const Vec2 rB = b.rot.apply(def_.localAnchorB);
      const Vec2 d = (b.position + rB) - (a.position + rA);
      const double len = length(d);
      if (len < kEpsilon) return 0.0;
      const double c = len - def_.length;
      if (def_.rope && c <= 0.0) return 0.0;
      const Vec2 u = d / len;
      const double sA = cross(rA, u), sB = cross(rB, u);
      const double k = a.invMass + b.invMass + a.invInertia * sA * sA + b.invInertia * sB * sB;
      if (k <= 0.0) return std::fabs(c);
      const double lambda = -clampValue(c, -kMaxLinearCorrection, kMaxLinearCorrection) / k;
      shift(a, b, u * lambda, sA * lambda, sB * lambda);
      return std::fabs(c);
    }
    case JointType::Revolute: {
      double error = 0.0;
      if (def_.enableLimit) {
        const double theta = b.angle - a.angle - def_.referenceAngle;
        if (theta < def_.lower) {
          const double c = clampValue(theta - def_.lower + kLimitSlop, -kMaxAngularCorrection, 0.0);
          const double k = a.invInertia + b.invInertia;
          if (k > 0.0) shift(a, b, Vec2(0, 0), -c / k, -c / k);
          error = std::max(error, def_.lower - theta);
        } else if (theta > def_.upper) {
          const double c = clampValue(theta - def_.upper - kLimitSlop, 0.0, kMaxAngularCorrection);
          const double k = a.invInertia + b.invInertia;
          if (k > 0.0) shift(a, b, Vec2(0, 0), -c / k, -c / k);
          error = std::max(error, theta - def_.upper);
        }
      }
      return std::max(error, correctPoint(a, b, def_.localAnchorA, def_.localAnchorB));
    }
    case JointType::Weld: {
      const double angleError = correctAngle(a, b, b.angle - a.angle - def_.referenceAngle);
      return std::max(angleError, correctPoint(a, b, def_.localAnchorA, def_.localAnchorB));
    }
    case JointType::Prismatic: {
      const Vec2 axis = normalized(a.rot.apply(def_.localAxisA));
      double error = 0.0;
      if (def_.enableLimit) {
        const Vec2 rA = a.rot.apply(def_.localAnchorA);
        const Vec2 rB = b.rot.apply(def_.localAnchorB);
        const Vec2 d = (b.position + rB) - (a.position + rA);
        const double t = dot(axis, d);
        double c = 0.0;
        if (t < def_.lower) c = clampValue(t - def_.lower + kLimitSlop, -kMaxLinearCorrection, 0.0);
        else if (t > def_.upper) c = clampValue(t - def_.upper - kLimitSlop, 0.0, kMaxLinearCorrection);
        if (c != 0.0) {
          const double a1 = cross(d + rA, axis), a2 = cross(rB, axis);
          const double k = a.invMass + b.invMass + a.invInertia * a1 * a1 + b.invInertia * a2 * a2;
          if (k > 0.0) shift(a, b, axis * (-c / k), a1 * (-c / k), a2 * (-c / k));
          error = std::fabs(t < def_.lower ? def_.lower - t : t - def_.upper);
        }
      }
      // Re-read the pose: the limit step above may have moved it.
      const Vec2 ax = normalized(a.rot.apply(def_.localAxisA));
      const Vec2 n = perp(ax);
      const Vec2 rA = a.rot.apply(def_.localAnchorA);
      const Vec2 rB = b.rot.apply(def_.localAnchorB);
      const Vec2 d = (b.position + rB) - (a.position + rA);
      const double s1 = cross(d + rA, n), s2 = cross(rB, n);
      const Vec2 c(clampValue(dot(n, d), -kMaxLinearCorrection, kMaxLinearCorrection),
                   clampValue(b.angle - a.angle - def_.referenceAngle, -kMaxAngularCorrection, kMaxAngularCorrection));
      const double k11 = a.invMass + b.invMass + a.invInertia * s1 * s1 + b.invInertia * s2 * s2;
      const double k12 = a.invInertia * s1 + b.invInertia * s2;
      const double k22 = a.invInertia + b.invInertia == 0.0 ? 1.0 : a.invInertia + b.invInertia;
      const Vec2 impulse = Mat2(k11, k12, k12, k22).inverse() * (-c);
      shift(a, b, n * impulse.x, s1 * impulse.x + impulse.y, s2 * impulse.x + impulse.y);
      return std::max(error, std::max(std::fabs(dot(n, d)), std::fabs(b.angle - a.angle - def_.referenceAngle)));
    }
  }
  return 0.0;
}

}  // namespace orbit
