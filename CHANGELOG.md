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

### Added in day 3
- Continuous collision detection: conservative-advancement time of impact, automatic for bodies that move further than their core radius per step, `bullet` bodies swept against everything, touching pairs swept so a fast spin cannot rotate through a wall. No shot tunnels through a 5 cm wall at up to 1000 m/s (it did above 10 m/s).
- Block solver for two-point contacts as a 2x2 complementarity problem: a tower of 40 boxes stands with no drift or tilt (it failed at 20 before).
- Restitution measured at the moment of contact: rebound height of an elastic ball went from 1.076 to 1.000 of the drop height at 1 m.
- Impact impulses are no longer replayed by warm starting; a tight row of balls conserves energy (was 1.7x to 33x).
- `impacts sequential`: single-point impacts resolved one at a time, so the blow travels down a row of touching bodies.
- Contact feature ids and warm starting by id; `substeps`; `relax`; soft contacts (`softcontacts`); `baumgarte`, `slop`, `pushlimit`, `tolerance`, `blocksolver`, `continuous` directives.
- `StepStats`: solver passes, residual, swept bodies and stops; `--stats` prints them. `--motion` draws paths, bullets get an orange outline.
- Scenes: tower, wall, wall_shot, ballbox, bullet, cradle_tight; `orbit_measure` (`make measure`); docs/SOLVER.md.
- 86 new tests (210 to 296), including rebound heights across speeds and step sizes, tunnelling at 4 speeds, stacks of 40, tight rows, and determinism for every stress scene.

### Changed in day 3
- Contact rows live in `contact_constraint.h` and on the world for the whole step; the impulse cache is stored after positions move.
- Gallery frames regenerated: physics differs by small amounts from day 2.

### Known limitations
- Staggered stacks (a brick wall) creep at one step per frame; `substeps 4` holds them still.
- Soft contacts use the one-point rows and do not hold tall stacks; sequential impacts handle single-point contacts only.
- Rounded polygon corners are not implemented.
- A swept body loses the remainder of its step after the time of impact.
- Very long heavy chains (sixty links) stretch up to 3 cm while whipping; four substeps reduce this to 3 mm.
- Revolute limits are measured in unwrapped angles and cannot span more than one turn.
