# Architecture

Orbit is a small stack of modules; each layer depends only on the ones above it
in this list.

| module | role |
| --- | --- |
| `vec2`, `rot`, `mat2`, `transform` | maths on doubles |
| `aabb` | axis-aligned bounding boxes |
| `shape` | circles and convex polygons, hull building, mass properties |
| `body` | state, mass, impulses, energy |
| `broadphase` | sweep-and-prune pair finding (plus a brute-force reference) |
| `collision` | narrowphase: circle/circle, polygon/circle, SAT polygon/polygon |
| `world` | stepping and the contact solver |
| `scene` | text format parser |
| `render`, `trace` | SVG, ASCII and CSV output |
| `cli` | argument parsing and the `orbit` command |

## One step

`World::step()` runs, in order:

1. **integrate forces** - gravity and applied forces change velocities
   (semi-implicit Euler: velocities first, positions use the new velocities).
2. **broadphase** - bodies are sorted by AABB minimum x; a sweep emits
   overlapping pairs, sorted so runs are deterministic. AABBs are fattened by
   the contact margin so near-touching pairs are found.
3. **narrowphase** - each pair produces a manifold: a normal pointing from body
   A to body B and up to two contact points.
4. **velocity solve** - sequential impulses over all contacts for
   `iterations` passes: friction first (clamped by `mu * normal impulse`), then
   the non-penetration constraint (accumulated impulse clamped at zero).
5. **integrate positions**.

## Contacts

* **Polygons** use the separating axis theorem. The face with the least
  penetration on either polygon is the reference face; the incident edge of the
  other polygon is clipped against the reference face's side planes, giving up
  to two contact points. A bias keeps the same reference polygon from frame to
  frame, which avoids contact flicker.
* **Speculative margin.** Contacts are reported up to `kContactMargin` before
  shapes touch. For such contacts the solver sets the target normal velocity to
  `gap / dt`, letting the bodies close the gap but not cross it. Without this a
  stack of exactly touching boxes free-falls for several frames and then
  collides violently.
* **Warm starting.** Accumulated impulses are cached per body pair and matched
  to next step's contacts by position (within `warmStartDistance`). Starting
  from last step's answer is what lets a 20-pass solver hold a stack up.
* **Solve order.** Constraints are sorted so the highest contact (against
  gravity) is solved first. Weight travels down a stack, so a top-down sweep
  converges in far fewer passes than a bottom-up one.
* **Overlap correction** uses a Baumgarte velocity bias with a slop, capped by
  `maxPushVelocity`, rather than moving bodies directly.
* **Restitution** applies only to impacts faster than `restitutionThreshold`.

## Determinism

There is no randomness anywhere. Container iteration order is fixed (sorted
pairs, `std::map` for the impulse cache), so the same scene produces the same
bits on the same build. `World::checksum()` hashes every body's state and the
tests compare it between runs. Different compilers or optimisation flags may
change floating point results; do not compare checksums across builds.

## Known limits (day 1)

* Stacks of more than about five boxes topple: the solver treats the two
  points of a manifold one at a time. A block solver is planned (day 3).
* Fast bodies can overlap before the first contact is seen, so a restitution-1
  ball slightly gains energy on each bounce. Continuous collision detection is
  planned (day 3).
* Restitution is computed per contact from the velocities before the solve.
  When several balls touch at once (a tight Newton's cradle) the iterated
  answer is not energy conserving and can gain energy. Spaced balls, where
  each impact is a two-body collision, conserve energy exactly.
* No joints and no sleeping yet (day 2).
