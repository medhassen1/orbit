#pragma once

#include <cmath>

namespace orbit {

constexpr double kPi = 3.14159265358979323846;
constexpr double kEpsilon = 1e-9;

// Two-component vector of doubles. Doubles keep the simulation deterministic
// and stable enough that stacks do not need special handling.
struct Vec2 {
  double x = 0.0;
  double y = 0.0;

  constexpr Vec2() = default;
  constexpr Vec2(double x_, double y_) : x(x_), y(y_) {}

  constexpr Vec2 operator-() const { return {-x, -y}; }
  constexpr Vec2& operator+=(Vec2 o) {
    x += o.x;
    y += o.y;
    return *this;
  }
  constexpr Vec2& operator-=(Vec2 o) {
    x -= o.x;
    y -= o.y;
    return *this;
  }
  constexpr Vec2& operator*=(double s) {
    x *= s;
    y *= s;
    return *this;
  }
};

constexpr Vec2 operator+(Vec2 a, Vec2 b) { return {a.x + b.x, a.y + b.y}; }
constexpr Vec2 operator-(Vec2 a, Vec2 b) { return {a.x - b.x, a.y - b.y}; }
constexpr Vec2 operator*(Vec2 a, double s) { return {a.x * s, a.y * s}; }
constexpr Vec2 operator*(double s, Vec2 a) { return {a.x * s, a.y * s}; }
constexpr Vec2 operator/(Vec2 a, double s) { return {a.x / s, a.y / s}; }
constexpr bool operator==(Vec2 a, Vec2 b) { return a.x == b.x && a.y == b.y; }
constexpr bool operator!=(Vec2 a, Vec2 b) { return !(a == b); }

constexpr double dot(Vec2 a, Vec2 b) { return a.x * b.x + a.y * b.y; }

// z component of the 3D cross product of two planar vectors.
constexpr double cross(Vec2 a, Vec2 b) { return a.x * b.y - a.y * b.x; }

// Cross of a scalar (out-of-plane z) with a vector: rotates v by +90 degrees and scales.
constexpr Vec2 cross(double s, Vec2 v) { return {-s * v.y, s * v.x}; }

// Cross of a vector with a scalar (out-of-plane z).
constexpr Vec2 cross(Vec2 v, double s) { return {s * v.y, -s * v.x}; }

constexpr double lengthSq(Vec2 v) { return dot(v, v); }
inline double length(Vec2 v) { return std::sqrt(lengthSq(v)); }
constexpr double distanceSq(Vec2 a, Vec2 b) { return lengthSq(a - b); }
inline double distance(Vec2 a, Vec2 b) { return length(a - b); }

// Counter-clockwise perpendicular.
constexpr Vec2 perp(Vec2 v) { return {-v.y, v.x}; }

// Unit vector in the direction of v, or zero when v is (nearly) zero.
inline Vec2 normalized(Vec2 v) {
  double len = length(v);
  if (len < kEpsilon) return {0.0, 0.0};
  return v / len;
}

constexpr Vec2 lerp(Vec2 a, Vec2 b, double t) { return a + (b - a) * t; }
constexpr Vec2 minVec(Vec2 a, Vec2 b) { return {a.x < b.x ? a.x : b.x, a.y < b.y ? a.y : b.y}; }
constexpr Vec2 maxVec(Vec2 a, Vec2 b) { return {a.x > b.x ? a.x : b.x, a.y > b.y ? a.y : b.y}; }
constexpr double clampValue(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }

constexpr double degToRad(double deg) { return deg * kPi / 180.0; }
constexpr double radToDeg(double rad) { return rad * 180.0 / kPi; }

}  // namespace orbit
