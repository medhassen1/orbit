// A walking character: an upright capsule steering toward a target speed, stepping over a low
// ledge and stopping at a wall. Contact events report each landing.
#include <cmath>
#include <cstdio>

#include "orbit.h"

using namespace orbit;

int main() {
  World world;
  world.settings.recordContactEvents = true;

  BodyDef floor;
  floor.isStatic = true;
  floor.position = {5, -0.5};
  floor.restitution = 0.0;
  world.addBody(Shape::box(30, 1), floor);

  BodyDef ledge;                               // 12 cm high: within reach of a round bottom
  ledge.isStatic = true;
  ledge.position = {3, 0.06};
  world.addBody(Shape::box(1.5, 0.12), ledge);

  BodyDef wall;
  wall.isStatic = true;
  wall.position = {8.5, 2};
  const int wallId = world.addBody(Shape::box(1, 4), wall);

  BodyDef hero;
  hero.position = {0, 0.7};
  hero.angle = kPi / 2;                        // the capsule's axis is its local x, so stand it up
  hero.fixedRotation = true;                   // it cannot tip over
  hero.walks = true;
  hero.walkSpeed = 2.0;                        // metres per second toward +x
  hero.friction = 0.2;
  hero.restitution = 0.0;
  const int heroId = world.addBody(Shape::capsule(0.8, 0.3), hero);

  world.onContactEvent = [&](const ContactEvent& e) {
    if (e.kind == ContactEvent::Kind::Begin && e.a != 0)
      std::printf("t=%.2f s: touched body %d at %.2f m/s\n", world.time(), e.a == heroId ? e.b : e.a, e.impactSpeed);
  };

  for (int step = 0; step < 360; ++step) world.step();
  const Body& h = world.body(heroId);
  std::printf("hero at x=%.2f, y=%.2f, speed %.2f\n", h.position.x, h.position.y, length(h.velocity));
  const bool stopped = std::fabs(h.position.x - (8.0 - 0.3)) < 0.05 && length(h.velocity) < 0.1;
  std::printf("%s the wall (body %d)\n", stopped ? "stopped at" : "did NOT stop at", wallId);
  return stopped ? 0 : 1;
}
