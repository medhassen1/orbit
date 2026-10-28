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

## Quick start

```bash
make test                                   # build with -Werror and run the unit tests
./build/orbit scenes/pyramid.txt --steps 240 --ascii --stats
./build/orbit scenes/tumble.txt --steps 600 --every 4 --html tumble.html   # open in a browser
./build/orbit scenes/billiards.txt --steps 300 --out frames --csv trace.csv
./build/orbit scenes/gate.txt --steps 360 --events --stats    # sensor events and sleeper counts
./build/orbit scenes/car.txt --steps 600 --html car.html      # a motorised car climbing a ramp
./build/orbit scenes/bullet.txt --steps 6 --motion --stats    # fast shots stopped by thin walls
./build/orbit scenes/cradle_tight.txt --steps 120 --stats     # a blow travelling down a row of balls
./build/orbit scenes/jelly.txt --steps 600 --html jelly.html  # pressurised blobs and a weight
./build/orbit scenes/character.txt --steps 480 --contact-events   # a walker steps over a ledge; prints impacts
./build/orbit scenes/laser.txt --steps 200 --ray 0,7.5,0,0 --stats    # rays: drawn in frames and printed
make measure                                # stacks, bounces, tunnelling, chains: the numbers in docs/SOLVER.md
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
* Continuous collision detection: bodies that would move further than their
  core radius per step, and any body marked `bullet`, are swept by conservative
  advancement, so nothing tunnels through a 5 cm wall at 1000 m/s.
* A block solver for two-point contacts (stacks of forty boxes stand), restitution
  measured at the moment of contact (a perfectly elastic ball returns to its drop
  height), optional sequential impacts for a real Newton's cradle, feature-id
  warm starting, substeps, relaxation and soft contacts, with
  solver statistics in `--stats`. Details and measurements:
  [docs/SOLVER.md](docs/SOLVER.md).
* Rounded polygons (a polygon `radius`), boxes with rounded corners and capsules, with
  exact mass properties; compound bodies made of several shapes with their own materials.
* Kinematic bodies moved by velocity or a sine path (platforms that carry what rests on
  them), walkers that steer toward a target speed, fixed rotation and a per-body gravity scale.
* Soft bodies built from particles and springs: pressurised blobs (ideal-gas pressure), ropes
  and cloth. See [docs/BODIES.md](docs/BODIES.md).
* Ray casts (closest, any, all) and point, box and circle overlap queries, with filters.
  See [docs/QUERIES.md](docs/QUERIES.md).
* Solid contact events (begin, stay, end, with impact speeds) and per-pair impulse
  reports, plus sensor overlap queries.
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
      [--events] [--no-joints] [--motion] [--substeps N] [--no-sweep]
      [--contact-events] [--ray X0,Y0,X1,Y1]...
```

`--stats` also reports how many bodies are asleep, the joint count and the
worst joint error; `--events` lists sensor begin/end events by step. SVG frames
draw joints (`--no-joints` hides them), grey out sleeping bodies, outline
sensors with a dashed line and give bullets an orange outline; `--motion` draws
the path each body covers in the next step. `--stats` also prints solver passes
per step, the worst residual, and how many body-steps were swept and stopped
short. CSV traces gain an `awake` column. `--contact-events` prints when solid bodies
start and stop touching, with the impact speed; `--ray` casts rays through the final
state and draws them on every frame (rays can also be written in the scene file).

## Shapes, queries and events from code

```cpp
world.addBody(Shape::capsule(0.8, 0.3), BodyDef{});                  // a stadium
world.addBody(Shape::roundedBox(2.0, 1.0, 0.25), BodyDef{});         // outer size kept
world.addBody(Body::createCompound({tShapeBar, tShapeStem}, def));   // several shapes, one body

RayHit hit;
if (world.rayCastClosest({0, 5}, {10, 5}, hit)) { /* hit.body, hit.point, hit.normal */ }
std::vector<int> nearby = world.queryCircle({3, 1}, 0.5);

world.settings.recordContactEvents = true;
world.onContactEvent = [](const ContactEvent& e) { /* e.kind, e.a, e.b, e.impactSpeed */ };

SoftBody jelly = makeBlob(world, BlobDef{});                          // #include "softbody.h"
world.applyImpulse(id, {0, 20});                                      // wakes a sleeping body
```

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
            pendulums, rope, car, ragdoll, gate, pile, slider, tower, wall, wall_shot, ballbox,
            cradle_tight, bullet, whip, capsules, jelly, curtain, hammock, elevator, compound,
            character, laser)
tools/      orbit_measure: the stack, bounce, tunnelling, impact, chain, wall and timing experiments
scripts/    gallery and bridge-scene generators
tests/      unit and scene-level tests with a tiny built-in harness
docs/       architecture, solver notes, scene format, bodies, queries, roadmap, gallery
```

## Known limits

Staggered stacks such as a brick wall creep at one step per frame (four
substeps hold them still), soft contacts do not hold tall stacks, compound
bodies are never swept for continuous collision, queries scan every body, and
very long heavy joint chains stretch a little while they whip (3 cm for sixty
links, 3 mm with four substeps). See
[docs/SOLVER.md](docs/SOLVER.md), [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)
and the [roadmap](docs/ROADMAP.md).

## License

MIT, see [LICENSE](LICENSE).
