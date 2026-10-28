# Orbit

A dependency-free 2D rigid-body physics engine in C++17. It simulates circles,
rounded polygons, capsules and compound bodies with friction, restitution,
stacking and resting contact, connects them with joints (pins, rods, springs,
ropes, rails, welds, motors and limits), moves kinematic platforms and walking
characters, simulates soft bodies (pressurised blobs, ropes and cloth), puts
resting piles to sleep, filters collisions, answers ray casts and overlap
queries, reports sensor and contact events, and renders the result to SVG
frames, an HTML player, CSV traces or terminal art, all without a window
system or any third-party library.

| Pyramid | Tumble | Ramp |
| --- | --- | --- |
| ![pyramid](docs/gallery/pyramid.svg) | ![tumble](docs/gallery/tumble.svg) | ![ramp](docs/gallery/ramp.svg) |

| Rope bridge | Car | Ragdoll |
| --- | --- | --- |
| ![rope](docs/gallery/rope.svg) | ![car](docs/gallery/car.svg) | ![ragdoll](docs/gallery/ragdoll.svg) |

| Pendulums | Gate (filters and a sensor) | Sleeping pile | Slider |
| --- | --- | --- | --- |
| ![pendulums](docs/gallery/pendulums.svg) | ![gate](docs/gallery/gate.svg) | ![pile](docs/gallery/pile.svg) | ![slider](docs/gallery/slider.svg) |

| Tower of twelve | Brick wall | Cannonball |
| --- | --- | --- |
| ![tower](docs/gallery/tower.svg) | ![wall](docs/gallery/wall.svg) | ![wall_shot](docs/gallery/wall_shot.svg) |

| Newton's cradle (tight) | Bullets (paths drawn with `--motion`) | Two hundred balls |
| --- | --- | --- |
| ![cradle](docs/gallery/cradle_tight.svg) | ![bullet](docs/gallery/bullet.svg) | ![ballbox](docs/gallery/ballbox.svg) |

| Capsules | Jelly | Curtain |
| --- | --- | --- |
| ![capsules](docs/gallery/capsules.svg) | ![jelly](docs/gallery/jelly.svg) | ![curtain](docs/gallery/curtain.svg) |

| Hammock | Elevator | Compound bodies |
| --- | --- | --- |
| ![hammock](docs/gallery/hammock.svg) | ![elevator](docs/gallery/elevator.svg) | ![compound](docs/gallery/compound.svg) |

| Character | Laser (ray casts) |
| --- | --- |
| ![character](docs/gallery/character.svg) | ![laser](docs/gallery/laser.svg) |

## Install and build

Needs a C++17 compiler and CMake 3.14 or newer; nothing else.

```bash
make test                       # configure with -Werror, build, run the unit tests
make examples                   # run the programs in examples/ (each checks its own result)
make install-check              # install to a scratch prefix and build a separate project against it
cmake --install build --prefix ~/.local     # to keep it: library, headers, the orbit tool, CMake package
```

Then, in your project:

```cmake
find_package(orbit CONFIG REQUIRED)
target_link_libraries(game PRIVATE orbit::orbit)
```

```cpp
#include <orbit/orbit.h>
```

## Quick start

```bash
./build/orbit scenes/pyramid.txt --steps 240 --ascii --stats
./build/orbit scenes/tumble.txt --steps 600 --every 4 --html tumble.html   # open in a browser
./build/orbit scenes/billiards.txt --steps 300 --out frames --csv trace.csv
./build/orbit scenes/gate.txt --steps 360 --events --stats    # sensor events and sleeper counts
./build/orbit scenes/car.txt --steps 600 --html car.html      # a motorised car climbing a ramp
./build/orbit scenes/bullet.txt --steps 6 --motion --stats    # fast shots stopped by thin walls
./build/orbit scenes/jelly.txt --steps 600 --html jelly.html  # pressurised blobs and a weight
./build/orbit scenes/character.txt --steps 480 --contact-events   # a walker steps over a ledge; prints impacts
./build/orbit scenes/laser.txt --steps 200 --ray 0,7.5,0,0 --stats    # rays: drawn in frames and printed
make bench                                  # step time, broadphase, solver, features, queries
make claims                                 # the headline claims of docs/SOLVER.md as pass/fail checks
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

## The library

```cpp
#include <orbit/orbit.h>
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

Six small programs in [examples/](examples) show the rest: stacking, ray casts, a walking character with
contact events, a soft body, a compound body, and loading a scene; `examples/consumer` is a separate CMake project
using the installed package. The full reference is [docs/API.md](docs/API.md).

### Shapes, queries and events

```cpp
world.addBody(Shape::capsule(0.8, 0.3), BodyDef{});                  // a stadium
world.addBody(Shape::roundedBox(2.0, 1.0, 0.25), BodyDef{});         // outer size kept
world.addBody(Body::createCompound({tShapeBar, tShapeStem}, def));   // several shapes, one body

RayHit hit;
if (world.rayCastClosest({0, 5}, {10, 5}, hit)) { /* hit.body, hit.point, hit.normal */ }
std::vector<int> nearby = world.queryCircle({3, 1}, 0.5);

world.settings.recordContactEvents = true;
world.onContactEvent = [](const ContactEvent& e) { /* e.kind, e.a, e.b, e.impactSpeed */ };

SoftBody jelly = makeBlob(world, BlobDef{});                          // softbody.h
world.applyImpulse(id, {0, 20});                                      // wakes a sleeping body
```

### Joints, sleeping and sensors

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

## What is inside

* Vectors, rotations, transforms, AABBs and shapes: circles, boxes, convex polygons built from any point cloud,
  rounded polygons, capsules, and compound bodies made of several shapes with their own materials.
* Semi-implicit Euler integration with optional damping, gravity scale and fixed rotation.
* Sweep-and-prune broadphase (checked against a brute-force implementation), with the sort reused between steps.
* Narrowphase: circle/circle, polygon/circle, and polygon/polygon using the separating axis theorem with
  reference/incident face clipping for two-point manifolds, and corner-aware contacts for rounded shapes.
* A sequential-impulse solver with accumulated impulses, Coulomb friction, restitution, warm starting,
  speculative contacts and a Baumgarte overlap bias; a block solver for two-point contacts (stacks of forty boxes
  stand), restitution measured at the moment of contact, optional sequential impacts for a real Newton's cradle,
  substeps, relaxation and soft contacts. Details and measurements: [docs/SOLVER.md](docs/SOLVER.md).
* Continuous collision detection: bodies that would move further than their core radius per step, and any `bullet`,
  are swept by conservative advancement, so nothing tunnels through a 5 cm wall at 1000 m/s.
* Joints: distance (rigid, spring, rope), revolute, prismatic and weld, with limits, motors and position correction.
* Sleeping islands, collision filtering (categories, masks, groups) and sensors with overlap events.
* Kinematic platforms (velocity or sine-path drives) that carry what rests on them, walkers that steer toward a target
  speed, and a force/impulse API that wakes sleepers.
* Soft bodies built from particles and springs: pressurised blobs, ropes and cloth ([docs/BODIES.md](docs/BODIES.md)).
* Ray casts and point, box and circle overlap queries ([docs/QUERIES.md](docs/QUERIES.md)); solid contact events with
  impact speeds, and per-pair impulse reports.
* A deterministic step: the same scene gives the same state bit for bit, and `--checksum` prints a hash of it.
* A text scene format ([docs/SCENE_FORMAT.md](docs/SCENE_FORMAT.md)) and output as SVG frames, a self-contained HTML player,
  ASCII art and CSV traces.

## Performance

Single-threaded, on an Intel i5-13420H (full tables and method in [docs/BENCHMARKS.md](docs/BENCHMARKS.md)):

| scene | bodies | contacts | ms per step |
| --- | ---: | ---: | ---: |
| pyramid, 32 rows | 529 | 2934 | 2.2 |
| pyramid, 50 rows | 1276 | 6878 | 5.7 |
| crowd of boxes and balls | 1003 | 2216 | 2.2 |
| crowd of boxes and balls | 4003 | 9457 | 13.2 |

A 24x24 cloth and a blob (3233 springs) steps in about 1 ms and 200 joint links in 0.19 ms. The broadphase is
57x faster than comparing every pair at 6400 bodies. Timings are noisy on a shared machine; `make bench` reproduces them.

## Command line

```
orbit <scene.txt> [--steps N] [--dt S] [--out DIR] [--every N] [--width PX]
      [--html FILE] [--fps N] [--csv FILE] [--contacts] [--aabbs]
      [--ascii] [--cols N] [--rows N] [--checksum] [--stats]
      [--events] [--no-joints] [--motion] [--substeps N] [--no-sweep]
      [--contact-events] [--ray X0,Y0,X1,Y1]...
```

`--stats` also reports how many bodies are asleep, the joint count and the worst joint error, solver passes per step, the worst
residual, and how many body-steps were swept and stopped short; `--events` lists sensor begin/end events by step.
`--contact-events` prints when solid bodies start and stop touching, with the impact speed; `--ray` casts rays through the final
state and draws them on every frame (rays can also be written in the scene file). SVG frames draw joints (`--no-joints` hides them),
grey out sleeping bodies, outline sensors with a dashed line and give bullets an orange outline; `--motion` draws the path each body
covers in the next step. CSV traces gain an `awake` column.

## Documentation

| | |
| --- | --- |
| [docs/API.md](docs/API.md) | the library API |
| [docs/SCENE_FORMAT.md](docs/SCENE_FORMAT.md) | the text scene format |
| [docs/BODIES.md](docs/BODIES.md) | rounded shapes, kinematic bodies, compounds, soft bodies, events |
| [docs/QUERIES.md](docs/QUERIES.md) | ray casts and overlap queries |
| [docs/SOLVER.md](docs/SOLVER.md) | solver design, settings and measurements |
| [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) | how a step works |
| [docs/BENCHMARKS.md](docs/BENCHMARKS.md) | performance numbers and the optimisations behind them |
| [docs/ROADMAP.md](docs/ROADMAP.md), [CHANGELOG.md](CHANGELOG.md) | what was built when |

## Layout

```
src/        engine, scene parser, renderers and the CLI
scenes/     example scenes (stack, pyramid, billiards, ramp, bounce, dominoes, cradle, tumble, seesaw,
            pendulums, rope, car, ragdoll, gate, pile, slider, tower, wall, wall_shot, ballbox,
            cradle_tight, bullet, whip, capsules, jelly, curtain, hammock, elevator, compound,
            character, laser)
examples/   six API programs and a consumer project for the installed package
tools/      orbit_measure (solver experiments) and orbit_bench (performance)
scripts/    gallery, install check, bridge and chain generators
tests/      unit and scene-level tests with a tiny built-in harness
docs/       API, architecture, solver notes, scene format, bodies, queries, benchmarks, roadmap, gallery
```

## Known limits

Staggered stacks such as a brick wall creep at one step per frame (four substeps hold them still), soft contacts do not
hold tall stacks, compound bodies are never swept for continuous collision, queries scan every body, and very long heavy joint
chains stretch a little while they whip (3 cm for sixty links, 3 mm with four substeps). See [docs/SOLVER.md](docs/SOLVER.md),
[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) and the [roadmap](docs/ROADMAP.md).

## License

MIT, see [LICENSE](LICENSE).
