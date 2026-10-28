# API reference

Orbit is a C++17 library; everything is in `namespace orbit`. Include `orbit.h` (or the individual
headers) and link `orbit::orbit`:

```cmake
find_package(orbit CONFIG REQUIRED)
target_link_libraries(game PRIVATE orbit::orbit)
```

```cpp
#include <orbit/orbit.h>
```

Build, test and install: `make test`, then `cmake --install build --prefix /some/prefix`;
`scripts/check_install.sh` proves an installed copy works from outside the source tree. The runnable
programs in `examples/` use every part of this API and double as tests (`ctest`).

Conventions: lengths in metres, mass in kilograms, angles in radians (the scene format uses degrees),
y points up, bodies are addressed by integer ids (their index in `World::bodies()`), and every call is
deterministic. Errors in arguments throw `std::invalid_argument`; nothing in `World::step` throws or allocates unboundedly.

## Maths

| type | use |
| --- | --- |
| `Vec2` | `x`, `y` doubles; `+ - * /`, `dot`, `cross`, `length`, `normalized`, `distance`, `perp` |
| `Rot` | a rotation (`c`, `s`); `apply`, `applyInv`, `compose`, `angle()` |
| `Transform` | position `p` and rotation `q`; `apply(point)` |
| `AABB` | `lo`, `hi`; `overlaps`, `contains`, `merged`, `expanded` |

## Shapes

```cpp
Shape::circle(r)
Shape::box(w, h)
Shape::polygon(points, radius = 0)      // convex hull of the points, grown outward by radius
Shape::roundedBox(w, h, radius)         // outer size kept, corners rounded
Shape::capsule(length, radius)          // a stadium along the local x axis
```

`area()`, `inertiaPerDensity()`, `boundingRadius()`, `coreRadius()`, `computeAABB(xf)`, `containsLocal(p)`,
`outline(arcSegmentsPerQuarter)` (a polyline for drawing), `vertices()`, `normals()`, `radius()`, `isRounded()`,
`centroidOffset()`. Shapes are centred on their centre of mass; `Body::create` places the body so the drawn
geometry stays where you described it.

## Bodies

`BodyDef` describes a body before it exists:

| field | default | meaning |
| --- | --- | --- |
| `position`, `angle`, `velocity`, `angularVelocity` | zero | initial state |
| `density` | 1 | kg per square metre; 0 makes the body static |
| `friction`, `restitution` | 0.4, 0.2 | combined per contact: geometric mean, larger value |
| `linearDamping`, `angularDamping` | 0 | 1/s |
| `isStatic`, `kinematic` | false | immovable / moved by script (see below) |
| `fixedRotation` | false | never turns |
| `gravityScale` | 1 | multiplies gravity for this body |
| `walks`, `walkSpeed`, `walkAccel` | false, 0, 30 | steer horizontal speed toward a target |
| `filter` | all | `category`, `mask`, `group` |
| `sensor` | false | reports overlaps, never collides |
| `allowSleep`, `bullet` | true, false | sleeping opt-out; sweep against everything |
| `name` | empty | label for traces and scenes |

`Body::create(shape, def)` and `Body::createCompound({FixtureDef...}, def)` build a `Body`;
`World::addBody(body)` or `World::addBody(shape, def)` returns its id. A `FixtureDef` is a shape with an
`offset`, `angle`, `density`, `friction` and `restitution`.

A `Body` exposes `position`, `angle`, `rot`, `velocity`, `angularVelocity`, `mass`, `invMass`, `inertia`, `awake`,
`fixtures` and friends, plus `toWorld`, `toLocal`, `contains`, `aabb()`, `kineticEnergy()`, `isDynamic()`,
`isKinematic()`, `isCompound()`, `fixtureCount()`, `fixtureShape(i)`, `fixtureTransform(i)`. Kinematic bodies take a
`KinematicDrive` (`hasDrive`, `drive.origin`, `amplitude`, `period`, `phase`, `angularSpeed`) for a sine path.

## World

```cpp
World world;                      // settings: gravity, dt, iterations, substeps, slop, baumgarte, ...
int id = world.addBody(shape, def);
world.step();                     // advances settings.dt (split into settings.substeps)
```

| area | calls |
| --- | --- |
| bodies | `body(id)`, `bodies()`, `addBody`, `addJoint` / `joint(id)` / `joints()` |
| sleeping | `isAsleep`, `sleepingCount`, `wake`, `sleep` |
| forces | `applyForce`, `applyForceAt`, `applyTorque`, `applyImpulse`, `applyImpulseAt`, `applyAngularImpulse`, `setVelocity` (all wake the body) |
| queries | `rayCast`, `rayCastClosest`, `queryAABB`, `queryPoint`, `queryCircle` (see [QUERIES.md](QUERIES.md)) |
| sensor events | `events()`, `eventLog()`, `onSensorEvent`, `sensorOverlaps(id)`, `isOverlapping(sensor, other)` |
| contact events | `settings.recordContactEvents`, `contactEvents()`, `contactEventLog()`, `onContactEvent`, `contactReports()` |
| soft bodies | `addPressureBody(ring, pressure)`, `pressureBodies()`, `pressureArea(id)`; builders in `softbody.h` |
| inspection | `manifolds()`, `stats()`, `timings()`, `time()`, `stepCount()`, `kineticEnergy()`, `potentialEnergy()`, `totalEnergy()`, `momentum()`, `checksum()` |

`WorldSettings` is documented field by field in `world.h`; [SOLVER.md](SOLVER.md) explains what each solver setting does and
what it costs. `settings.profile = true` makes `timings()` report milliseconds spent in each phase of the last step.

## Joints

`JointDef` with `type` = `Distance` (rigid, spring via `frequency`, or one-sided `rope`), `Revolute`, `Prismatic` or `Weld`,
body ids `a` and `b`, anchors in each body's frame, optional limits and motors. See `joint.h` and
[ARCHITECTURE.md](ARCHITECTURE.md#joints).

## Soft bodies (`softbody.h`)

`makeBlob(world, BlobDef)`, `makeRope(world, RopeDef)`, `makeCloth(world, ClothDef)` create circle particles and spring joints and
return a `SoftBody` (`particles`, `joints`, `pressureBody`). `blobArea(world, blob)` is the area its ring encloses.
Tuning is explained in [BODIES.md](BODIES.md#soft-bodies).

## Scenes and output

| header | what |
| --- | --- |
| `scene.h` | `parseScene(text)`, `loadSceneFile(path)` return a `Scene` (`world`, `title`, `view`, `rays`); `SceneError` carries the line number. Format: [SCENE_FORMAT.md](SCENE_FORMAT.md) |
| `render.h` | `renderSvg(world, view, RenderOptions)`, `renderAscii(world, view, cols, rows)`, `fitView(world)` |
| `html.h`, `trace.h` | self-contained HTML player; CSV traces |
| `cli.h` | the `orbit` command as a library: `parseArgs`, `runCli` |

## Stability

The library is 0.1: the headers listed above are the API, everything else (`contact_constraint.h`, `toi.h`, `broadphase.h`) is
installed because the public headers include it, and may change.
