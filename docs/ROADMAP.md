# Roadmap

## Day 1 - Core engine
- [x] Vec2, rotation, 2x2 matrix, transform, AABB
- [x] Shapes: circle, convex polygon, box; mass and inertia
- [x] Rigid bodies with semi-implicit Euler integration
- [x] Broadphase (sweep and prune) with a brute-force reference
- [x] Narrowphase: circle-circle, polygon-circle, SAT polygon-polygon with clipping
- [x] Sequential-impulse solver with friction, restitution, warm starting, speculative contacts
- [x] World stepping, energy and momentum helpers, state checksum
- [x] Scene text format and parser
- [x] SVG frames, ASCII preview, CSV traces, `orbit` CLI
- [x] Example scenes and a unit test suite

- [x] Damping, HTML player, gallery, CI workflow

## Day 2 - Joints and sleeping
- [x] Distance, revolute and weld joints
- [x] Prismatic joints, springs (soft distance joints) and one-sided ropes
- [x] Island building and body sleeping, with wake on contact, force and `World::wake`
- [x] Joint limits and motors
- [x] Collision filtering (categories, masks, groups) and sensors with begin/end events
- [x] Scene format: `joint`, `sleeping`, `sensor`, `category`, `mask`, `group`, `nosleep`
- [x] SVG joints, grey sleepers and dashed sensors; `--events`, `--no-joints`, an `awake` CSV column
- [x] Scenes: pendulums, rope bridge, car, ragdoll, gate, pile, slider

## Day 3 - Solver quality
- [ ] Continuous collision detection for fast bodies
- [ ] Block solver for two-point manifolds (needed for stacks taller than five boxes)

## Day 4 - Extra features
- [ ] Springs and soft-body chains
- [ ] Ray casts and AABB queries
- [ ] Trigger (sensor) shapes and contact callbacks

## Day 5 - Release
- [ ] Benchmarks and scaling charts
- [ ] Documentation pass and API reference
- [ ] CI matrix and 0.1.0 release
