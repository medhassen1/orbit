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
- [ ] Distance, revolute and weld joints
- [ ] Island building and body sleeping
- [ ] Joint limits and motors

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
