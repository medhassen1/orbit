# Body types and features

This page covers the day 4 additions to bodies: rounded shapes, kinematic and walking bodies,
compounds, soft bodies, contact events and the force API.

## Rounded polygons and capsules

`Shape::polygon(points, radius)` grows the hull outward by `radius`; `Shape::roundedBox(w, h, r)`
keeps an outer size; `Shape::capsule(length, radius)` is a stadium. Area, centroid and inertia
are exact: the shape is its core polygon plus a rectangle along every edge plus a circular
sector at every corner, accumulated about the core's centroid, then recentred. The tests
check them against a brute-force integration on a lopsided triangle, a pentagon, a capsule and a
rounded box (area to 0.4%, centroid to 1 cm, inertia to 0.6%).

## Kinematic bodies

Kinematic bodies move by script and cannot be pushed. See [SCENE_FORMAT.md](SCENE_FORMAT.md#kinematic-bodies).
Set `Body::velocity` and `angularVelocity` for constant motion, or `hasDrive` with a `KinematicDrive`
for a sine path. They keep sleeping bodies on them awake only through contact: a sleeping box on a
platform that starts moving is woken when the platform touches it.

## Force and impulse API

`World::applyForce`, `applyForceAt`, `applyTorque`, `applyImpulse`, `applyImpulseAt`,
`applyAngularImpulse` and `setVelocity` wake a sleeping body first and ignore static and
kinematic bodies (except `setVelocity`, which moves a kinematic one). The `Body` methods of the
same names do not wake anything.

## Gravity scale and fixed rotation

`gravityScale` multiplies gravity for one body (potential energy follows it). `fixedRotation` sets the
inverse inertia to zero: the body slides and bounces but never turns.

## Compound bodies

See [SCENE_FORMAT.md](SCENE_FORMAT.md#compound-bodies) and [ARCHITECTURE.md](ARCHITECTURE.md#compound-bodies).
From code: `Body::createCompound({FixtureDef...}, BodyDef)` then `World::addBody`.

## Contact events and impulse reports

Set `world.settings.recordContactEvents = true`. Then `contactEvents()` holds this step's
`Begin` / `End` events (and `Stay` too with `reportContactStay`), `contactEventLog()` every event so far,
and `onContactEvent` is called as they happen. A `Begin` carries the closing speed (`impactSpeed`), which is
what you want for sounds or damage. `contactReports()` lists, for every pair in contact during the
step, the normal and friction impulse the solver applied (summed over substeps and contact points); a
body resting on the floor reports `m g dt`. Sensor events (`eventLog()`) are separate; `sensorOverlaps(id)`
lists the bodies a sensor overlaps right now.

## Soft bodies

All soft bodies are circle particles joined by distance joints. The builders are in `softbody.h`:

* `makeBlob` - a ring of particles with springs between neighbours, skip-one braces and cross
  braces, plus a **pressure body**: the ring's outward force per unit edge length is
  `pressure * restArea / area` (ideal gas), so squashing it pushes back and stretching pulls in.
  `inflation` sets the pressure at rest as a multiple of the blob's weight per unit circumference; around 1 gives a soft jelly,
  2.5 a firm ball, 0 a limp ring.
* `makeRope` - a chain of particles; `frequency=0` makes the links rigid (a flexible rod), a positive
  frequency makes them springs.
* `makeCloth` - a grid with structural, shear and bend springs; pin the top row or just the corners.

Particles of one soft body share a negative collision group and never collide with each other. Particle discs
have spin damping so they can fall asleep; a settled blob sleeps like anything else.

**Tuning.** A spring's `frequency` is relative to the masses it joins (as in Box2D's soft joints), so
the same frequency is a much weaker spring between light particles than between heavy ones. A rope
carrying a load much heavier than itself should use rigid links. Higher `substeps` make soft bodies stiffer
and calmer; the blob test passes at 1, 2 and 4 substeps with areas within 5% of each other.

The pressure forces are internal, so they cannot move a blob's centre of mass: the tests check that a squeezed blob in zero gravity
keeps its centroid to 1 mm and the world's momentum to 1e-3.
