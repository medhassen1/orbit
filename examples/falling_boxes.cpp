// The smallest useful program: a ground, a few boxes and a loop.
//   cmake --build build && ./build/example_falling_boxes
#include <cstdio>

#include "orbit.h"

using namespace orbit;

int main() {
  World world;                                   // gravity (0, -9.81), steps of 1/60 s

  BodyDef ground;
  ground.isStatic = true;
  ground.position = {0, -0.5};
  world.addBody(Shape::box(20, 1), ground);      // top surface at y = 0

  int boxes[3];
  for (int i = 0; i < 3; ++i) {
    BodyDef d;
    d.position = {0.1 * i, 2.0 + 1.5 * i};      // dropped from different heights
    d.restitution = 0.1;
    boxes[i] = world.addBody(Shape::box(1, 1), d);
  }

  for (int step = 0; step <= 240; ++step) {
    if (step % 60 == 0) {
      std::printf("t=%.1f s:", world.time());
      for (int id : boxes) std::printf("  y=%.3f", world.body(id).position.y);
      std::printf("\n");
    }
    world.step();
  }

  // They have stacked up: centres at 0.5, 1.5 and 2.5 metres.
  bool stacked = true;
  for (int i = 0; i < 3; ++i) stacked = stacked && std::fabs(world.body(boxes[i]).position.y - (0.5 + i)) < 0.05;
  std::printf("%s, %d of 3 asleep\n", stacked ? "stacked" : "NOT stacked", world.sleepingCount());
  return stacked ? 0 : 1;
}
