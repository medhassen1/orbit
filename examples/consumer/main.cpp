#include <cstdio>

#include <orbit/orbit.h>

int main() {
  orbit::World world;
  orbit::BodyDef ground;
  ground.isStatic = true;
  ground.position = {0, -0.5};
  world.addBody(orbit::Shape::box(10, 1), ground);
  orbit::BodyDef ball;
  ball.position = {0, 3};
  const int id = world.addBody(orbit::Shape::circle(0.5), ball);
  for (int i = 0; i < 120; ++i) world.step();
  std::printf("orbit %s: ball rests at y=%.3f\n", orbit::version(), world.body(id).position.y);
  return world.body(id).position.y > 0.4 && world.body(id).position.y < 0.6 ? 0 : 1;
}
