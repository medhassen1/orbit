# Orbit

A dependency-free 2D rigid-body physics engine in C++17. It simulates circles
and convex polygons with friction, restitution, stacking and resting contact,
and renders the result to SVG frames, an HTML player, CSV traces or terminal
art, all without a window system or any third-party library.

| Pyramid | Tumble | Ramp |
| --- | --- | --- |
| ![pyramid](docs/gallery/pyramid.svg) | ![tumble](docs/gallery/tumble.svg) | ![ramp](docs/gallery/ramp.svg) |

## Quick start

```bash
make test                                   # build with -Werror and run the unit tests
./build/orbit scenes/pyramid.txt --steps 240 --ascii --stats
./build/orbit scenes/tumble.txt --steps 600 --every 4 --html tumble.html   # open in a browser
./build/orbit scenes/billiards.txt --steps 300 --out frames --csv trace.csv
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
```

## Layout

```
src/        engine, scene parser, renderers and the CLI
scenes/     example scenes (stack, pyramid, billiards, ramp, bounce, dominoes, cradle, tumble, seesaw)
tests/      unit and scene-level tests with a tiny built-in harness
docs/       architecture, scene format, roadmap, gallery
```

## Known limits

Stacks taller than about five boxes topple, fast bodies can overlap before
their first contact is detected, and no joints exist yet. See
[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) and the [roadmap](docs/ROADMAP.md).

## License

MIT, see [LICENSE](LICENSE).
