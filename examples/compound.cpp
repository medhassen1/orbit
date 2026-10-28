// A compound body: a T made of two boxes. Its centre of mass sits below the bar, so dropped
// tilted it tips over and comes to rest on its side.
#include <cmath>
#include <cstdio>

#include "orbit.h"

using namespace orbit;

int main() {
  World world;
  BodyDef floor;
  floor.isStatic = true;
  floor.position = {0, -0.5};
  floor.restitution = 0.0;
  world.addBody(Shape::box(20, 1), floor);

  FixtureDef bar;                               // a 3 x 0.5 bar ...
  bar.shape = Shape::box(3.0, 0.5);
  bar.restitution = 0.0;
  FixtureDef stem;                              // ... on a 0.5 x 2 stem hanging below it
  stem.shape = Shape::box(0.5, 2.0);
  stem.offset = {0, -1.25};
  stem.restitution = 0.0;

  BodyDef def;
  def.position = {0, 4.0};                      // the bar's centre
  def.angle = 0.2;                              // tilted, so it falls over rather than balancing on the stem
  const int id = world.addBody(Body::createCompound({bar, stem}, def));
  std::printf("mass %.2f kg, centre of mass %.3f m below the bar's centre\n", world.body(id).mass, 4.0 - world.body(id).position.y);

  for (int step = 0; step < 300; ++step) world.step();
  const Body& t = world.body(id);
  std::printf("settled at y=%.3f, angle %.1f degrees, %s\n", t.position.y, radToDeg(t.angle), world.isAsleep(id) ? "asleep" : "awake");
  return world.isAsleep(id) ? 0 : 1;
}
