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
- A non-linear Gauss-Seidel position pass for joints (`joint_iterations`, default 8): peak joint error fell 4x to 10x on the shipped scenes and energy is no longer injected by the correction.
- Sleeping: union-find islands over contacts and joints, rest timers, collective sleeping and waking, per-body opt-out, awake and island counts in `StepStats`.
- Collision filters (categories, masks, groups) and sensors with a begin/end event log and callback.
- Scene directives `joint`, `sleeping` and the `sensor`, `category`, `mask`, `group`, `nosleep` options, with line-numbered errors.
- Seven scenes (pendulums, rope bridge, car, ragdoll, gate, pile, slider), a bridge generator and a gallery script.
- Renderer: joint glyphs, grey sleeping bodies, dashed sensors; CLI `--events`, `--no-joints`, sleeper and joint statistics; `awake` CSV column.
- 102 new tests (108 to 210), including pendulum periods and spring frequency against theory, joint drift bounds and sleeping correctness.

### Known limitations
- Stacks taller than about five boxes topple (block solver planned).
- Fast bodies can overlap before first contact (continuous detection planned).
- Very long heavy chains (sixty links) still stretch up to about 10 cm while whipping; more `joint_iterations` reduces it.
- Revolute limits are measured in unwrapped angles and cannot span more than one turn.
