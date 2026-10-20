#pragma once

#include <string>
#include <vector>

#include "body.h"
#include "mat2.h"

namespace orbit {

enum class JointType {
  Distance,   // keeps two anchor points a fixed distance apart (rigid, soft spring, or one-sided rope)
  Revolute,   // pins two anchor points together; the bodies may rotate freely about it
  Prismatic,  // lets the bodies slide along one axis and forbids relative rotation
  Weld,       // glues the bodies together
};

const char* jointTypeName(JointType t);

struct JointDef {
  JointType type = JointType::Revolute;
  int a = -1;  // body ids
  int b = -1;
  Vec2 localAnchorA{0, 0};  // anchor points in each body's frame
  Vec2 localAnchorB{0, 0};
  bool collideConnected = false;  // when false the two bodies ignore each other's collisions
  std::string name;

  // Distance joints.
  double length = 1.0;
  double frequency = 0.0;     // Hz; zero means rigid, positive makes a spring
  double dampingRatio = 0.7;  // 1 is critical damping
  bool rope = false;          // only resists stretching, goes slack when closer than `length`

  // Prismatic joints: slide axis in body A's frame.
  Vec2 localAxisA{1, 0};

  // Angle at which the joint is relaxed: angleB - angleA - referenceAngle.
  double referenceAngle = 0.0;

  // Limits: relative angle (revolute) or translation along the axis (prismatic).
  bool enableLimit = false;
  double lower = 0.0;
  double upper = 0.0;

  // Motors: target speed, and the largest torque (revolute) or force (prismatic) it may apply.
  bool enableMotor = false;
  double motorSpeed = 0.0;
  double maxMotor = 0.0;
};

// Per-step constants the world hands to every joint.
struct JointSolverParams {
  double dt = 1.0 / 60.0;
  double baumgarte = 0.2;  // fraction of position error removed per step
  double maxPush = 5.0;    // cap on the corrective velocity
  bool warmStart = true;
};

// A joint is solved with sequential impulses: prepare() once per step, then
// solve() once per iteration. Accumulated impulses persist across steps so the
// next step can warm start from them.
class Joint {
 public:
  Joint(int id, const JointDef& def) : id_(id), def_(def) {}

  int id() const { return id_; }
  const JointDef& def() const { return def_; }
  JointType type() const { return def_.type; }

  void prepare(std::vector<Body>& bodies, const JointSolverParams& params);
  void solve();
  // Moves the bodies directly to reduce the joint's position error (a
  // non-linear Gauss-Seidel step) and returns the error before the move.
  // Call after positions are integrated; velocities are left alone.
  double solvePosition(std::vector<Body>& bodies);
  // True when at least one side was awake and dynamic at the last prepare().
  bool active() const { return active_; }

  // World-space anchors computed from the bodies' current poses.
  Vec2 anchorA(const std::vector<Body>& bodies) const;
  Vec2 anchorB(const std::vector<Body>& bodies) const;
  // World-space slide axis (prismatic) or unit direction between anchors (distance).
  Vec2 axis(const std::vector<Body>& bodies) const;

  // Relative angle of body B to body A (minus the reference angle).
  double angle(const std::vector<Body>& bodies) const;
  // Signed distance of anchor B from anchor A along the slide axis.
  double translation(const std::vector<Body>& bodies) const;
  // Remaining violation of the joint's equality constraints, in metres (angles count as radians).
  // Springs have none: stretching is what they are for.
  double positionError(const std::vector<Body>& bodies) const;
  // Impulse the motor applied during the last step.
  double motorImpulse() const { return motorImpulse_; }
  // Magnitude of the linear impulse that held the anchors together last step.
  double reactionImpulse() const;

 private:
  int id_;
  JointDef def_;

  // Refreshed by prepare().
  Body* a_ = nullptr;
  Body* b_ = nullptr;
  bool active_ = false;
  JointSolverParams params_;
  Vec2 rA_, rB_;
  double mA_ = 0, mB_ = 0, iA_ = 0, iB_ = 0;

  // Distance joints and the prismatic perpendicular row.
  Vec2 axis_{1, 0};
  double sA_ = 0, sB_ = 0;  // angular Jacobian terms of the main row
  double mass_ = 0;         // effective mass of the main row
  double bias_ = 0;
  double gamma_ = 0;  // softness of a spring

  // Point constraint (revolute, weld) as a 2x2 block.
  Mat2 pointMass_;
  Vec2 pointBias_{0, 0};

  // Prismatic: perpendicular row, relative-angle row.
  double perpS1_ = 0, perpS2_ = 0;
  Mat2 blockMass_;
  Vec2 blockBias_{0, 0};

  // Weld/revolute relative-angle row.
  double angleMass_ = 0;
  double angleBias_ = 0;

  // Axis rows: motor and limits (angular for revolute, linear for prismatic).
  double axisA1_ = 0, axisA2_ = 0;
  double axisMass_ = 0;
  double limitBiasLower_ = 0, limitBiasUpper_ = 0;

  // Accumulated impulses.
  Vec2 pointImpulse_{0, 0};
  double angleImpulse_ = 0;
  double axisImpulse_ = 0;  // distance row; prismatic perpendicular row uses blockImpulse_
  Vec2 blockImpulse_{0, 0};
  double motorImpulse_ = 0;
  double lowerImpulse_ = 0;
  double upperImpulse_ = 0;

  void applyLinear(Vec2 impulse, Vec2 rA, Vec2 rB);
  void applyAngular(double impulse);

  void prepareDistance();
  void preparePoint();
  void prepareAngle();
  void preparePrismatic();
  void prepareRevoluteAxis();
  void preparePrismaticAxis();
  void solveDistance();
  void solvePoint();
  void solveAngleRow();
  void solveRevolute();
  void solvePrismatic();
  void solveWeld();
  void warmStart();
  double cap(double v) const;
  Vec2 cap(Vec2 v) const;
};

}  // namespace orbit
