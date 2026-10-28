// Ray casts and overlap queries: a lookout shoots rays at a few targets.
#include <cmath>
#include <cstdio>

#include "orbit.h"

using namespace orbit;

int main() {
  World world;
  BodyDef wall;
  wall.isStatic = true;
  wall.position = {10, 0};
  const int wallId = world.addBody(Shape::box(1, 10), wall);

  BodyDef glass;                               // a sensor: rays pass through it
  glass.isStatic = true;
  glass.sensor = true;
  glass.position = {5, 0};
  world.addBody(Shape::box(0.2, 4), glass);

  BodyDef ball;
  ball.position = {7, 0};
  ball.gravityScale = 0.0;                     // hangs in the air
  const int ballId = world.addBody(Shape::circle(0.5), ball);

  RayHit hit;
  const Vec2 eye{0, 0};
  bool ok = world.rayCastClosest(eye, {20, 0}, hit);
  std::printf("straight ahead: hit body %d at x=%.2f (the ball is body %d)\n", hit.body, hit.point.x, ballId);
  ok = ok && hit.body == ballId && std::fabs(hit.point.x - 6.5) < 1e-9;

  QueryFilter ignoreBall;
  ignoreBall.ignoreBody = ballId;
  ok = ok && world.rayCastClosest(eye, {20, 0}, hit, ignoreBall) && hit.body == wallId;
  std::printf("without the ball: hit the wall at x=%.2f, normal (%.0f, %.0f)\n", hit.point.x, hit.normal.x + 0.0, hit.normal.y + 0.0);  // + 0.0 turns -0 into 0

  const auto everything = world.rayCast(eye, {20, 0}, RayMode::All);
  std::printf("every body along the ray: %zu\n", everything.size());
  ok = ok && everything.size() == 2;

  std::printf("bodies within 1 m of (7, 0.8): %zu\n", world.queryCircle({7, 0.8}, 1.0).size());
  ok = ok && world.queryCircle({7, 0.8}, 1.0).size() == 1;
  return ok ? 0 : 1;
}
