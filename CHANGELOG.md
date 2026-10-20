# Changelog

## [Unreleased]

### Added
- Vector, rotation, matrix, transform and AABB maths.
- Circle and convex polygon shapes with hull building, mass and inertia.
- Rigid bodies with semi-implicit Euler integration and damping.
- Sweep-and-prune broadphase with a brute-force reference.
- Circle, polygon-circle and SAT polygon narrowphase with two-point manifolds and a speculative contact margin.
- Sequential-impulse solver with friction, restitution, warm starting and a Baumgarte overlap bias.
- Deterministic stepping with a state checksum, energy and momentum helpers.
- Text scene format and parser with line-numbered errors.
- SVG frames, a self-contained HTML player, ASCII art and CSV traces.
- `orbit` command line tool and nine example scenes.
- Unit and scene tests; CI with a compiler matrix and sanitizers.

### Added in day 2
- Joints solved with the contact loop: distance (rigid, spring, rope), revolute, prismatic and weld, with limits, motors, warm starting and soft-constraint springs.
- Sleeping: union-find islands over contacts and joints, rest timers, collective sleeping and waking, per-body opt-out, awake and island counts in `StepStats`.
- Collision filters (categories, masks, groups) and sensors with a begin/end event log and callback.
- Scene directives `joint`, `sleeping` and the `sensor`, `category`, `mask`, `group`, `nosleep` options, with line-numbered errors.
- Seven scenes (pendulums, rope bridge, car, ragdoll, gate, pile, slider), a bridge generator and a gallery script.
- Renderer: joint glyphs, grey sleeping bodies, dashed sensors; CLI `--events`, `--no-joints`, sleeper and joint statistics; `awake` CSV column.
- 92 new tests (108 to 200), including pendulum periods and spring frequency against theory, joint drift bounds and sleeping correctness.

### Known limitations
- Stacks taller than about five boxes topple (block solver planned).
- Fast bodies can overlap before first contact (continuous detection planned).
- Heavily loaded joint chains drift a few centimetres while swinging; the error is corrected through a velocity bias and closes once the motion settles.
- Revolute limits are measured in unwrapped angles and cannot span more than one turn.
