# Roadmap

## Day 1 - Core engine
- [ ] Vec2, rotation, 2x2 matrix, transform, AABB
- [ ] Shapes: circle, convex polygon, box; mass and inertia
- [ ] Rigid bodies with semi-implicit Euler integration
- [ ] Broadphase (sweep and prune) with a brute-force reference
- [ ] Narrowphase: circle-circle, polygon-circle, SAT polygon-polygon with clipping
- [ ] Sequential-impulse solver with friction and restitution, positional correction
- [ ] World stepping, energy and momentum helpers, state checksum
- [ ] Scene text format and parser
- [ ] SVG frames, ASCII preview, CSV traces, `orbit` CLI
- [ ] Example scenes and a unit test suite

## Day 2 - Joints and sleeping
- [ ] Distance, revolute and weld joints
- [ ] Island building and body sleeping
- [ ] Joint limits and motors

## Day 3 - Solver quality
- [ ] Warm starting and cached contact impulses
- [ ] Continuous collision detection for fast bodies
- [ ] Block solver for two-point manifolds

## Day 4 - Extra features
- [ ] Springs and soft-body chains
- [ ] Ray casts and AABB queries
- [ ] Trigger (sensor) shapes and contact callbacks

## Day 5 - Release
- [ ] Benchmarks and scaling charts
- [ ] Documentation pass and API reference
- [ ] CI matrix and 0.1.0 release
