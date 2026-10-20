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

### Known limitations
- Stacks taller than about five boxes topple (block solver planned).
- Fast bodies can overlap before first contact (continuous detection planned).
