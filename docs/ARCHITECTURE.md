# Architecture

Orbit is a small stack of modules; each layer depends only on the ones above it
in this list.

| module | role |
| --- | --- |
| `vec2`, `rot`, `mat2`, `transform` | maths on doubles |
| `aabb` | axis-aligned bounding boxes |
| `shape` | circles, rounded polygons and capsules, hull building, exact mass properties |
| `filter` | collision categories, masks and groups |
| `body` | state, mass, impulses, energy, sleep state; kinematic and walking bodies; compound bodies (fixtures) |
| `broadphase` | sweep-and-prune pair finding (plus a brute-force reference) |
| `collision` | narrowphase: circle/circle, polygon/circle, SAT polygon/polygon with rounded corners; whole bodies part by part |
| `toi` | separation tests and conservative-advancement time of impact for swept bodies |
| `joint` | distance, revolute, prismatic and weld constraints with limits and motors |
| `contact_constraint` | the per-step contact rows the solver iterates over |
| `query` | ray casts and point, box and circle overlap queries |
| `world` | stepping, the contact and joint solver, sleeping islands, sensor and contact events, pressure bodies |
| `softbody` | builders for pressurised blobs, ropes and cloth out of particles and springs |
| `scene` | text format parser |
| `render`, `trace` | SVG, ASCII and CSV output |
| `cli` | argument parsing and the `orbit` command |

## One step

`World::step()` runs `substeps` times (default once); each pass runs, in order:

0. **pressure** - each pressure body (a blob's ring) pushes its edges outward by gas pressure.
1. **integrate forces** - kinematic drives set their velocity so the body lands on its path;
   walkers steer their speed; gravity (scaled per body) and applied forces change velocities
   (semi-implicit Euler: velocities first, positions use the new velocities).
   Sleeping bodies are skipped; a force applied to one wakes its island.
2. **broadphase** - bodies are sorted by AABB minimum x; a sweep emits
   overlapping pairs, sorted so runs are deterministic. AABBs are fattened by
   the contact margin so near-touching pairs are found. Pairs the collision
   filter forbids, pairs where neither body is awake and dynamic, and pairs of
   sensors are dropped here.
3. **narrowphase** - each pair produces a manifold: a normal pointing from body
   A to body B and up to two contact points (a compound body yields one manifold per
   touching pair of parts, each with its own friction and restitution). Pairs joined by a joint are
   skipped. Sensor pairs only produce overlap events. A contact between an
   awake body and a sleeper wakes the sleeper's island.
4. **velocity solve** - the manifolds become contact rows (`Constraint`); rows
   are warm started, optionally resolved as sequential impacts, then solved for
   `iterations` passes. Each pass solves every joint first, then every contact:
   friction first (clamped by `mu * normal impulse`), then the normal rows,
   which for a two-point manifold are solved together as a block. See
   [SOLVER.md](SOLVER.md).
5. **times of impact** - bodies that would move further than their core radius
   (and all bullets) are swept against obstacles; a hit shortens the distance
   the body moves this step.
6. **integrate positions**, scaled by each body's fraction of the step.
7. **relax** (optional) - extra contact passes with the push-out velocity
   removed.
7b. **contact events** (optional) - pairs that started or stopped touching are logged,
   with impact speeds and the impulses the solver applied.
8. **store the contact cache** - accumulated impulses for next step's warm
   start, except for anything touched by an impact.
9. **joint position correction**.
10. **sleeping** - touching and jointed awake bodies are grouped into islands;
    an island whose slowest-resting body has been resting long enough falls
    asleep.

## Contacts

* **Polygons** use the separating axis theorem. The face with the least
  penetration on either polygon is the reference face; the incident edge of the
  other polygon is clipped against the reference face's side planes, giving up
  to two contact points. A bias keeps the same reference polygon from frame to
  frame, which avoids contact flicker.
* **Rounded corners.** A polygon with a radius collides as its core grown by that radius.
  The separating-axis test treats the cores as separated by `skin = r_a + r_b` less than
  the usual distance; contacts sit halfway between the two surfaces, and the penetration is
  `skin` minus the core separation. When the incident edge lies wholly beyond an end of the
  reference edge the closest features are two corners, and the single contact's normal runs
  between the corner centres instead of along a face. A capsule is a two-vertex polygon
  (a segment) and goes through the same code.
* **Speculative margin.** Contacts are reported up to `kContactMargin` before
  shapes touch. For such contacts the solver sets the target normal velocity to
  `gap / dt`, letting the bodies close the gap but not cross it. Without this a
  stack of exactly touching boxes free-falls for several frames and then
  collides violently.
* **Warm starting.** Accumulated impulses are cached per body pair and matched
  to next step's contacts by feature id (the reference face plus the incident
  vertex or clip plane that produced the point), then by position (within
  `warmStartDistance`) for anything left. Starting from last step's answer is
  what lets a 20-pass solver hold a stack up. Contacts touching a body that took
  part in an impact are not cached: an impact impulse is a one-off kick, and
  replaying it adds energy.
* **Block solver.** The two normal rows of a face contact are solved together as
  a 2x2 LCP with the four active-set cases; ill-conditioned pairs fall back to
  one row at a time. This is what lets stacks of forty boxes stand.
* **Solve order.** Constraints are sorted so the highest contact (against
  gravity) is solved first. Weight travels down a stack, so a top-down sweep
  converges in far fewer passes than a bottom-up one.
* **Overlap correction** uses a Baumgarte velocity bias with a slop, capped by
  `maxPushVelocity`, rather than moving bodies directly.
* **Restitution** applies only to impacts faster than `restitutionThreshold`,
  and is computed from the closing speed at the moment of contact (the gravity
  added after the body reached the surface is removed first).
* **Continuous collision detection** (`toi`) sweeps fast bodies by conservative
  advancement against a lower bound on the gap between the shapes.

## Joints

A joint is a velocity constraint solved by the same sequential-impulse loop as
contacts. `Joint::prepare()` runs once per step: it rotates the local anchors
into the world, builds the effective-mass matrices, computes a position bias and
re-applies the previous step's accumulated impulses (warm starting).
`Joint::solve()` then runs once per iteration.

* **Distance.** One row along the line between the anchors. Rigid by default
  (Baumgarte bias), or a spring: given a frequency and damping ratio the row
  gets extra compliance `gamma = 1 / (h (d + h k))` and bias `C h k gamma`, so
  the spring is stable at any stiffness. A rope clamps the accumulated impulse
  to one sign, and while slack uses `C / h` as the bias so the anchors may
  approach the limit but not cross it.
* **Revolute.** A 2x2 block solves both components of the point constraint at
  once. An optional motor (impulse clamped to `maxTorque * h`) and a pair of
  one-sided limit rows are solved before the pin. Limit rows use the same
  speculative bias as contacts.
* **Weld.** The pin block plus a relative-angle row.
* **Prismatic.** A 2x2 block holds the body on the axis (perpendicular offset
  and relative angle); motor and limits act along the axis.

**Position correction.** The velocity rows aim for zero relative velocity and
nothing more. Afterwards, `World::correctJointPositions()` runs up to
`jointPositionIterations` (default 8) non-linear Gauss-Seidel passes: each joint
recomputes its error from the current poses and moves the bodies directly,
split by inverse mass and inertia, by at most 0.2 m or 0.1 rad per pass. The
passes stop early once every joint is within `jointLinearSlop`. Velocities are
untouched, so the correction injects no energy; the old behaviour (a Baumgarte
bias on the velocity rows, `jointBaumgarte`, capped by `jointMaxPush`) is used
when `jointPositionIterations` is 0. Springs are skipped, ropes only act when
stretched, and limits are aimed 2 mm inside their range.

Measured on the shipped scenes the peak joint error fell from 6.8 cm to 1.6 cm
(rope bridge), 1.2 cm to 1.1 mm (ragdoll) and 3.1 mm to 0.2 mm (car) against the
velocity bias alone; a twelve-link chain whipped down from horizontal stays
within 3 cm, and a sixty-link chain within 10 cm.

Bodies joined by a joint do not collide with each other unless the joint is
created with `collideConnected`.

## Sleeping

After the position update the world builds islands with union-find: every
contact between two dynamic bodies and every joint between two dynamic bodies
unites them. Static bodies never join an island (they would connect the whole
world). Each awake body whose speeds are below `sleepLinearTolerance` and
`sleepAngularTolerance` accumulates rest time, anything faster resets it, and an
island sleeps when its *minimum* rest time reaches `timeToSleep`. Putting a
whole island to sleep at once is what makes it safe: a stack never sleeps one
box at a time. Sleeping bodies have their velocities zeroed, keep a shared
`sleepGroup` id and are skipped by integration, broadphase and the solver.

Waking is just as collective: a contact from an awake body, a force, or
`World::wake()` wakes everything in the sleeper's group. Bodies with
`allowSleep = false` keep their island awake. Sensors still watch sleeping
bodies, so a body that falls asleep inside a sensor does not trigger an exit.

## Compound bodies

A body with `fixtures` is a rigid group of shapes. Its origin is the centre of mass of the
parts (weighted by density times area), its inertia adds each part's inertia and the
parallel-axis term, and `Body::shape` holds only a bounding circle for code that wants a
rough size. `collideBodies` builds a stand-in body for each part (the part's shape at the
part's pose and with the part's friction and restitution), collides every touching pair
and returns one manifold per pair, tagged with the part indices. The contact cache is
keyed by both bodies and both parts, so warm starting works per part pair. A compound is
never swept itself; fast bodies are swept against a compound only while it is at rest.

## Kinematic bodies and walkers

A kinematic body has zero inverse mass but still integrates its velocity. A `KinematicDrive`
turns a sine path into a velocity at the start of each step (`(target - position) / dt`), so
the body lands exactly on its path and contacts see its true speed. The broadphase treats a
moving kinematic body as active, which wakes sleepers it touches, and skips pairs where
neither body is dynamic. A walker adjusts `velocity.x` toward its target by at most
`walkAccel * dt` right after gravity is applied.

## Queries

`rayCast`, `queryPoint`, `queryAABB` and `queryCircle` (see [QUERIES.md](QUERIES.md)) read
the current state of the bodies; they never change the world and do not use the broadphase,
which is fine up to a few hundred bodies. A ray against a rounded polygon tests the
face planes pushed out by the radius within each face's span, and the circles around the
vertices within each corner's wedge.

## Soft bodies

[BODIES.md](BODIES.md) describes the soft-body builders. In the world a soft body is just
circle bodies and spring joints; the only addition is the pressure body, a ring of body ids
that receives outward forces from the ideal-gas law before the force integration step.

## Sensors and events

A sensor body goes through the broadphase but its manifolds are not solved.
After each narrowphase the set of `(sensor, other)` pairs with real
penetration is compared with the previous step's set; additions become `Begin`
events and removals `End` events, recorded in `World::eventLog()` and passed to
`World::onSensorEvent`. Events are ordered by body id, so runs are
deterministic.

Solid contact events (`WorldSettings::recordContactEvents`) are produced after the solver
has run. A pair *begins* when the solver pushes on it or a point overlaps (a speculative
contact stops a fast body exactly at the surface, so overlap alone would miss the impact; the
event carries the closing speed). It *ends* when the solver lets go and the gap has opened by a
quarter of the contact margin. A pair that vanishes because its bodies fell asleep is still
touching. A compound pair is one pair. `contactReports()` gives each pair's total normal and
friction impulse for the step, summed over substeps.

## Determinism

There is no randomness anywhere. Container iteration order is fixed (sorted
pairs, `std::map` for the impulse cache), so the same scene produces the same
bits on the same build. `World::checksum()` hashes every body's state and the
tests compare it between runs. Different compilers or optimisation flags may
change floating point results; do not compare checksums across builds.

## Known limits

* Compound bodies are not swept for continuous collision.
* Ray casts and overlap queries scan every body; there is no spatial index for them.
* Soft contacts and sequential impacts see compound parts as separate contacts.
* Soft contacts (`softcontacts`) use the one-point rows and do not hold tall
  stacks; sequential impacts handle single-point contacts only.
* A staggered stack (a brick wall) creeps at one step per frame; four substeps
  hold it still. See [SOLVER.md](SOLVER.md) for the measurements.
* A swept body loses the rest of its step after its time of impact.
* Very long, heavy chains still stretch a little while they whip (see Joints):
  eight position passes leave 3.3 cm of error on a sixty-link chain. Four
  substeps cut that to 2.8 mm; raising `joint_iterations` helps far less.
* Joint limits are measured in unwrapped body angles, so a revolute limit
  cannot span more than one turn.
* Island building treats every contact between dynamic bodies as a connection,
  including contacts that carry no load, so a body leaning on a moving one keeps
  the whole pile awake.
