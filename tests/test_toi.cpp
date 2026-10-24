#include "test.h"
#include "toi.h"

using namespace orbit;

namespace {

Sweep still(Vec2 p, double angle = 0.0) {
  Sweep s;
  s.position = p;
  s.angle = angle;
  return s;
}

Sweep moving(Vec2 p, Vec2 v, double w = 0.0) {
  Sweep s = still(p);
  s.velocity = v;
  s.angularVelocity = w;
  return s;
}

}  // namespace

TEST(separation_of_two_circles_is_the_gap) {
  Vec2 axis;
  const double gap = shapeSeparation(Shape::circle(1), {0, 0}, 0, Shape::circle(0.5), {3, 0}, 0, axis);
  CHECK_NEAR(gap, 1.5, 1e-12);
  CHECK_NEAR(axis.x, 1.0, 1e-12);
  const double overlap = shapeSeparation(Shape::circle(1), {0, 0}, 0, Shape::circle(1), {1, 0}, 0, axis);
  CHECK_NEAR(overlap, -1.0, 1e-12);
}

TEST(separation_of_polygon_and_circle_uses_the_nearest_feature) {
  const Shape box = Shape::box(2, 2);
  const Shape ball = Shape::circle(0.5);
  Vec2 axis;
  // Beside a face.
  CHECK_NEAR(shapeSeparation(box, {0, 0}, 0, ball, {3, 0}, 0, axis), 1.5, 1e-12);
  CHECK_NEAR(axis.x, 1.0, 1e-12);
  // Off a corner: distance from (1, 1) to (2, 2) is sqrt 2.
  CHECK_NEAR(shapeSeparation(box, {0, 0}, 0, ball, {2, 2}, 0, axis), std::sqrt(2.0) - 0.5, 1e-12);
  CHECK_NEAR(axis.x, axis.y, 1e-12);
  // The same pair with the roles swapped flips the axis.
  CHECK_NEAR(shapeSeparation(ball, {3, 0}, 0, box, {0, 0}, 0, axis), 1.5, 1e-12);
  CHECK_NEAR(axis.x, -1.0, 1e-12);
  // Rotated box: a diamond points a corner at the ball.
  CHECK_NEAR(shapeSeparation(box, {0, 0}, kPi / 4.0, ball, {3, 0}, 0, axis), 3.0 - std::sqrt(2.0) - 0.5, 1e-9);
}

TEST(separation_of_boxes_is_a_lower_bound) {
  const Shape box = Shape::box(2, 2);
  Vec2 axis;
  CHECK_NEAR(shapeSeparation(box, {0, 0}, 0, box, {5, 0}, 0, axis), 3.0, 1e-12);
  CHECK(shapeSeparation(box, {0, 0}, 0, box, {1, 0}, 0, axis) < 0.0);
  // Diagonal neighbours: the true gap is sqrt 2 (corner to corner) and the bound must not exceed it.
  const double gap = shapeSeparation(box, {0, 0}, 0, box, {3, 3}, 0, axis);
  CHECK(gap <= std::sqrt(2.0) + 1e-12);
  CHECK(gap > 0.9);
}

TEST(fast_circle_hits_a_thin_wall_at_the_right_time) {
  const Shape wall = Shape::box(0.05, 20);
  const Shape ball = Shape::circle(0.1);
  // 600 m/s covers 10 m in 1/60 s: the wall face is at x = 9.975.
  const TimeOfImpact toi = timeOfImpact(ball, moving({0, 0}, {600, 0}), wall, still({10, 0}));
  CHECK(toi.hit);
  const double expected = (9.975 - 0.1 - kToiTarget) / 10.0;
  CHECK_NEAR(toi.t, expected, 0.01);
  CHECK(toi.t < 1.0);
}

TEST(slow_circle_does_not_reach_the_wall_this_step) {
  const Shape wall = Shape::box(0.05, 20);
  const TimeOfImpact toi = timeOfImpact(Shape::circle(0.1), moving({0, 0}, {10, 0}), wall, still({10, 0}));
  CHECK(!toi.hit);
}

TEST(motion_parallel_to_a_surface_is_not_a_hit) {
  const Shape floor = Shape::box(100, 1);
  const Shape ball = Shape::circle(0.5);
  // Skimming 0.001 above the floor at 200 m/s.
  const TimeOfImpact toi = timeOfImpact(ball, moving({0, 1.001}, {200, 0}), floor, still({0, 0}));
  CHECK(!toi.hit);
}

TEST(a_touching_pair_moving_apart_or_sliding_is_not_a_sweep_event) {
  const Shape floor = Shape::box(100, 1);
  const Shape ball = Shape::circle(0.5);
  CHECK(!timeOfImpact(ball, moving({0, 1.0}, {0, 50}), floor, still({0, 0})).hit);
  CHECK(!timeOfImpact(ball, moving({0, 1.0}, {200, 0}), floor, still({0, 0})).hit);
  CHECK(!timeOfImpact(ball, moving({0, 1.0}, {0, 0}, 300.0), floor, still({0, 0})).hit);  // a wheel spinning in place
}

TEST(a_touching_pair_driven_into_each_other_stops_before_sinking_in) {
  const Shape floor = Shape::box(100, 1);
  const Shape ball = Shape::circle(0.5);
  const TimeOfImpact toi = timeOfImpact(ball, moving({0, 1.0}, {0, -50}), floor, still({0, 0}));
  CHECK(toi.hit);
  CHECK(toi.t < 0.1);  // it may sink no further than the allowance, which is tiny against 0.83 m of travel
}

TEST(a_bar_swinging_into_a_thin_wall_is_stopped_by_the_sweep) {
  const Shape wall = Shape::box(0.05, 40);
  const Shape bar = Shape::box(2, 0.1);
  // Starts upright and turns 2 rad in one step, so it lies flat across the wall at some point.
  Sweep spin = moving({9.0, 0}, {0, 0}, 120.0);
  spin.angle = kPi / 2.0;
  const TimeOfImpact toi = timeOfImpact(bar, spin, wall, still({10, 0}));
  CHECK(toi.hit);
  CHECK(toi.t > 0.0 && toi.t < 1.0);
  spin.position = {8.0, 0};  // too far away for the bar to reach
  CHECK(!timeOfImpact(bar, spin, wall, still({10, 0})).hit);
}

TEST(fast_box_hits_a_box) {
  const Shape box = Shape::box(1, 1);
  const TimeOfImpact toi = timeOfImpact(box, moving({0, 0}, {600, 40}), box, still({8, 0.5}));
  CHECK(toi.hit);
  CHECK(toi.t > 0.0 && toi.t < 1.0);
  // At the reported time the gap is about the target and never negative.
  Vec2 axis;
  const Sweep a = moving({0, 0}, {600, 40});
  const double gap = shapeSeparation(box, a.positionAt(toi.t), 0, box, {8, 0.5}, 0, axis);
  CHECK(gap >= 0.0);
  CHECK(gap < 0.1);
}

TEST(spinning_body_is_swept_too) {
  const Shape bar = Shape::box(4, 0.1);
  const Shape post = Shape::circle(0.1);
  // A bar spinning about its own centre sweeps a disk of radius 2; a post at distance 1.5 gets hit.
  const TimeOfImpact hit = timeOfImpact(bar, moving({0, 0}, {0, 0}, 120.0), post, still({0, 1.5}));
  CHECK(hit.hit);
  const TimeOfImpact miss = timeOfImpact(bar, moving({0, 0}, {0, 0}, 120.0), post, still({0, 2.5}));
  CHECK(!miss.hit);
}
