// A pressurised blob dropped on the floor: it squashes, keeps its area and goes to sleep.
#include <cmath>
#include <cstdio>

#include "orbit.h"

using namespace orbit;

int main() {
  World world;
  BodyDef floor;
  floor.isStatic = true;
  floor.position = {0, -0.5};
  floor.friction = 0.6;
  world.addBody(Shape::box(20, 1), floor);

  BlobDef def;                                  // defaults: 16 particles, radius 1, moderately inflated
  def.center = {0, 4};
  const SoftBody blob = makeBlob(world, def);
  const double rest = blobArea(world, blob);

  for (int step = 0; step <= 360; ++step) {
    if (step % 60 == 0) {
      double top = -1e9, bottom = 1e9;
      for (int id : blob.particles) {
        top = std::max(top, world.body(id).position.y);
        bottom = std::min(bottom, world.body(id).position.y);
      }
      std::printf("t=%.0f s: height %.2f m, area %.0f%% of rest\n", world.time(), top - bottom, 100.0 * blobArea(world, blob) / rest);
    }
    world.step();
  }
  const double ratio = blobArea(world, blob) / rest;
  const bool asleep = world.isAsleep(blob.particles[0]);
  std::printf("final area %.0f%%, %s\n", 100.0 * ratio, asleep ? "asleep" : "still moving");
  return ratio > 0.9 && ratio < 1.1 && asleep ? 0 : 1;
}
