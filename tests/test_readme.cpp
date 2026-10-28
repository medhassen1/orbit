// The code shown in README.md must compile and run; this is a copy of it with the missing pieces declared.
#include "orbit.h"
#include "test.h"

using namespace orbit;

TEST(readme_snippets_compile_and_run) {
  World world;
  BodyDef ground;
  ground.position = {0, -0.5};
  ground.isStatic = true;
  world.addBody(Shape::box(20, 1), ground);
  BodyDef ball;
  ball.position = {0, 5};
  ball.restitution = 0.7;
  int id = world.addBody(Shape::circle(0.5), ball);
  for (int i = 0; i < 120; ++i) world.step();
  CHECK(world.body(id).position.y > 0.0);

  BodyDef def;
  FixtureDef tShapeBar, tShapeStem;
  tShapeBar.shape = Shape::box(3, 0.5);
  tShapeStem.shape = Shape::box(0.5, 2);
  world.addBody(Shape::capsule(0.8, 0.3), BodyDef{});
  world.addBody(Shape::roundedBox(2.0, 1.0, 0.25), BodyDef{});
  world.addBody(Body::createCompound({tShapeBar, tShapeStem}, def));
  RayHit hit;
  bool hitSomething = world.rayCastClosest({0, 5}, {10, 5}, hit);
  std::vector<int> nearby = world.queryCircle({3, 1}, 0.5);
  world.settings.recordContactEvents = true;
  int events = 0;
  world.onContactEvent = [&events](const ContactEvent&) { ++events; };
  SoftBody jelly = makeBlob(world, BlobDef{});
  world.applyImpulse(id, {0, 20});
  for (int i = 0; i < 30; ++i) world.step();
  CHECK(!jelly.particles.empty());
  (void)hitSomething;
  (void)nearby;

  World w;
  BodyDef hook;
  hook.isStatic = true;
  hook.position = {0, 5};
  BodyDef bob;
  bob.position = {2, 5};
  int a = w.addBody(Shape::box(0.2, 0.2), hook);
  int b = w.addBody(Shape::circle(0.25), bob);
  JointDef pin;
  pin.type = JointType::Revolute;
  pin.a = a;
  pin.b = b;
  pin.localAnchorA = w.body(a).toLocal({0, 5});
  pin.localAnchorB = w.body(b).toLocal({0, 5});
  w.addJoint(pin);
  JointDef spring = pin;
  spring.type = JointType::Distance;
  spring.length = 1.5;
  spring.frequency = 2.0;
  spring.dampingRatio = 0.5;
  w.onSensorEvent = [](const SensorEvent&) {};
  w.sleepingCount();
  w.wake(b);
  w.stats().islands;
  w.step();
  CHECK(w.bodies().size() == 2);
}
