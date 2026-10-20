# Orbit

A dependency-free 2D rigid-body physics engine in C++17. It simulates circles
and convex polygons with friction, restitution, stacking and resting contact,
connects them with joints (pins, rods, springs, ropes, rails, welds, motors and
limits), puts resting piles to sleep, filters collisions and reports sensor
overlaps, and renders the result to SVG frames, an HTML player, CSV traces or
terminal art, all without a window system or any third-party library.

| Pyramid | Tumble | Ramp |
| --- | --- | --- |
| ![pyramid](docs/gallery/pyramid.svg) | ![tumble](docs/gallery/tumble.svg) | ![ramp](docs/gallery/ramp.svg) |

| Rope bridge | Car | Ragdoll |
| --- | --- | --- |
| ![rope](docs/gallery/rope.svg) | ![car](docs/gallery/car.svg) | ![ragdoll](docs/gallery/ragdoll.svg) |

| Pendulums | Gate (filters and a sensor) | Sleeping pile | Slider |
| --- | --- | --- | --- |
| ![pendulums](docs/gallery/pendulums.svg) | ![gate](docs/gallery/gate.svg) | ![pile](docs/gallery/pile.svg) | ![slider](docs/gallery/slider.svg) |

## Quick start

```bash
make test                                   # build with -Werror and run the unit tests
./build/orbit scenes/pyramid.txt --steps 240 --ascii --stats
./build/orbit scenes/tumble.txt --steps 600 --every 4 --html tumble.html   # open in a browser
./build/orbit scenes/billiards.txt --steps 300 --out frames --csv trace.csv
./build/orbit scenes/gate.txt --steps 360 --events --stats    # sensor events and sleeper counts
./build/orbit scenes/car.txt --steps 600 --html car.html      # a motorised car climbing a ramp
```

```
$ ./build/orbit scenes/pyramid.txt --steps 120 --ascii --cols 60 --rows 14
............................&&&&&...........................
.........................@@@@@%%%%%.........................
.......................OOOOO*****+++++......................
....................%%%%%&&&&&oooooxxxxx....................
..................xxxxxOOOOO*****+++++@@@@@.................
############################################################
```

## What is inside

* Vectors, rotations, transforms, AABBs and shapes (circle, box, convex polygon
  built from any point cloud via a convex hull).
* Semi-implicit Euler integration with optional damping.
* Sweep-and-prune broadphase, checked against a brute-force implementation.
* Narrowphase: circle/circle, polygon/circle, and polygon/polygon using the
  separating axis theorem with reference/incident face clipping for two-point
  manifolds.
* A sequential-impulse solver with accumulated impulses, Coulomb friction,
  restitution, warm starting, speculative contacts and a Baumgarte overlap
  bias.
* A deterministic step: the same scene gives the same state bit for bit, and
  `--checksum` prints a hash of it.
* A text scene format ([docs/SCENE_FORMAT.md](docs/SCENE_FORMAT.md)) with
  `repeat` for building stacks and walls.
* Output: SVG frames, a self-contained HTML player, ASCII art, CSV traces.

## The library

```cpp
#include "world.h"
using namespace orbit;

World world;
BodyDef ground;
ground.position = {0, -0.5};
ground.isStatic = true;
world.addBody(Shape::box(20, 1), ground);

BodyDef ball;
ball.position = {0, 5};
ball.restitution = 0.7;
int id = world.addBody(Shape::circle(0.5), ball);

for (int i = 0; i < 120; ++i) world.step();     // fixed 1/60 s steps
double y = world.body(id).position.y;
```

## Command line

```
orbit <scene.txt> [--steps N] [--dt S] [--out DIR] [--every N] [--width PX]
      [--html FILE] [--fps N] [--csv FILE] [--contacts] [--aabbs]
      [--ascii] [--cols N] [--rows N] [--checksum] [--stats]
      [--events] [--no-joints]
```

`--stats` also reports how many bodies are asleep, the joint count and the
worst joint error; `--events` lists sensor begin/end events by step. SVG frames
draw joints (`--no-joints` hides them), grey out sleeping bodies and outline
sensors with a dashed line; CSV traces gain an `awake` column.

## Joints, sleeping and sensors from code

```cpp
World w;
BodyDef hook;  hook.isStatic = true;  hook.position = {0, 5};
BodyDef bob;   bob.position = {2, 5};
int a = w.addBody(Shape::box(0.2, 0.2), hook);
int b = w.addBody(Shape::circle(0.25), bob);

JointDef pin;                          // a pendulum
pin.type = JointType::Revolute;
pin.a = a;  pin.b = b;
pin.localAnchorA = w.body(a).toLocal({0, 5});
pin.localAnchorB = w.body(b).toLocal({0, 5});
w.addJoint(pin);

JointDef spring = pin;                 // or a spring between two points
spring.type = JointType::Distance;
spring.length = 1.5;  spring.frequency = 2.0;  spring.dampingRatio = 0.5;

w.onSensorEvent = [](const SensorEvent& e) { /* e.kind, e.sensor, e.other */ };
w.sleepingCount();  w.wake(b);  w.stats().islands;
```

## Layout

```
src/        engine, scene parser, renderers and the CLI
scenes/     example scenes (stack, pyramid, billiards, ramp, bounce, dominoes, cradle, tumble, seesaw,
            pendulums, rope, car, ragdoll, gate, pile, slider)
scripts/    gallery and bridge-scene generators
tests/      unit and scene-level tests with a tiny built-in harness
docs/       architecture, scene format, roadmap, gallery
```

## Known limits

Stacks taller than about five boxes topple, fast bodies can overlap before
their first contact is detected, and heavily loaded joint chains drift a few
centimetres while they swing. See
[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) and the [roadmap](docs/ROADMAP.md).

## License

MIT, see [LICENSE](LICENSE).
